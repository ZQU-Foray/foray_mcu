#ifndef SIL_FORCE_CONTROL_HPP
#define SIL_FORCE_CONTROL_HPP

#include "chassis/chassis.hpp"
#include "lib/estimate/eso.hpp"
#include "sil/force_allocation.hpp"
#include "utils/math/basic_math.hpp"

#include <algorithm>
#include <cmath>

namespace chassis
{
enum class ForceGroup
{
    P,
    A0,
    A1,
    B0,
    B1,
    PL // 轮速用固件 PID，舵向用与力控组相同的二阶 LADRC：隔离舵向控制器的影响
};

// 每 1 ms 调用。只接受底盘关节报告与车体运动估计，不依赖 MuJoCo 或平台。
class ForceControl
{
  public:
    struct Output
    {
        Wrench request{}, allocated{};
        WheelValues force{}, reference{}, inertia{}, forward{}, correction{}, wheel{}, steer{}, wheel_disturbance{},
            steer_disturbance{};
        bool fallback{};
    };

    bool init(ForceGroup group, const SwerveDrive::Parameters &drive)
    {
        group_ = group;
        drive_ = drive;
        radius_ = std::hypot(drive.modules[0].x, drive.modules[0].y);
        if (!(radius_ > 0 && drive.wheel_radius_m > 0))
        {
            return false;
        }
        for (auto &o : wheel_eso_)
        {
            if (!o.init({100.0F, WHEEL_GAIN, DT}))
            {
                return false;
            }
        }
        for (auto &o : steer_eso_)
        {
            if (!o.init({200.0F, STEER_GAIN, DT}))
            {
                return false;
            }
        }
        reset();
        return true;
    }

    const Output &output() const
    {
        return out_;
    }

    bool step(const SwerveChassis::Report &report, kinematics::ChassisVelocity measured, float yaw)
    {
        if (report.phase != Phase::RUN && report.phase != Phase::ALIGN)
        {
            reset();
            return true;
        }
        const auto previous = out_;
        out_ = {};
        Columns columns{};
        for (std::size_t i = 0; i < 4; ++i)
        {
            const auto &axis = report.axes[i + 4];
            const auto &p = drive_.modules[i];
            const float c = std::cos(axis.position_rad), s = std::sin(axis.position_rad);
            columns[i] = {c, s, p.x * s - p.y * c};
            if (!steer_step(i, axis))
            {
                return false;
            }
        }
        steering_ = true;
        if (group_ == ForceGroup::PL)
        {
            return true; // 只换舵向，轮子仍走固件的速度环
        }
        // 对位通过当拍的 command 尚未走斜坡，与固件一致，从下一拍起推轮。
        if (!running_)
        {
            running_ = report.phase == Phase::RUN;
            return true;
        }
        if (report.phase != Phase::RUN)
        {
            return false;
        }
        const auto &v = report.vehicle.command;
        out_.request = body_command(v, measured, yaw);
        WheelValues lower{}, upper{};
        for (std::size_t i = 0; i < 4; ++i)
        {
            const auto &col = columns[i];
            const float r = drive_.wheel_radius_m;
            out_.reference[i] = std::clamp(col[0] * v.vx + col[1] * v.vy + col[2] * v.wz,
                                           -drive_.maximum_wheel_speed_mps,
                                           drive_.maximum_wheel_speed_mps) /
                                r;
            // 换向、量化和 500 Hz 指令边缘不能直接差分成力矩尖峰。
            const float alpha = std::clamp((out_.reference[i] - previous.reference[i]) / DT, -100.0F, 100.0F);
            out_.inertia[i] = previous.inertia[i] + 0.1F * (WHEEL_INERTIA[i] * alpha - previous.inertia[i]);
            lower[i] = (-WHEEL_LIMIT - out_.inertia[i]) / r;
            upper[i] = (WHEEL_LIMIT - out_.inertia[i]) / r;
        }
        const bool optimize = group_ == ForceGroup::B0 || group_ == ForceGroup::B1;
        if (!optimize ||
            !ForceAllocation::solve(columns, out_.request, radius_, previous.force, lower, upper, out_.force))
        {
            out_.fallback = optimize;
            for (std::size_t i = 0; i < 4; ++i)
            {
                const auto &a = columns[i];
                const auto &w = out_.request;
                out_.force[i] = std::clamp(
                    0.25F * (a[0] * w[0] + a[1] * w[1] + a[2] * w[2] / (radius_ * radius_)), lower[i], upper[i]);
            }
        }
        for (std::size_t i = 0; i < 4; ++i)
        {
            for (std::size_t k = 0; k < 3; ++k)
            {
                out_.allocated[k] += columns[i][k] * out_.force[i];
            }
            out_.forward[i] = limit(drive_.wheel_radius_m * out_.force[i] + out_.inertia[i], WHEEL_LIMIT);
            float delta = 0;
            if (group_ == ForceGroup::A1 || group_ == ForceGroup::B1)
            {
                auto &observer = wheel_eso_[i];
                const auto &axis = report.axes[i];
                // 误差系统：反馈电流按电机档案换算成上一拍执行力矩，扣除同拍前馈。
                if (!observer.update(axis.velocity_rad_per_second - out_.reference[i],
                                     axis.torque_newton_meter - previous.forward[i],
                                     DT))
                {
                    return false;
                }
                out_.wheel_disturbance[i] = observer.disturbance();
                const float bound = std::max(0.3F, 0.3F * std::fabs(out_.forward[i]));
                const float compensation = limit(-0.5F * observer.disturbance() / WHEEL_GAIN, bound);
                delta = limit(-20.0F * observer.state(0) / WHEEL_GAIN + compensation, bound);
            }
            out_.wheel[i] = limit(out_.forward[i] + delta, WHEEL_LIMIT);
            out_.correction[i] = out_.wheel[i] - out_.forward[i];
        }
        // 偏航未能分配或轮侧限幅时不继续积累同向误差，反向仍可卸载。
        const float error = v.wz - measured.wz;
        const bool saturated = std::any_of(out_.wheel.begin(),
                                           out_.wheel.end(),
                                           [](float torque) { return std::fabs(torque) >= WHEEL_LIMIT - 0.001F; });
        if (error * yaw_integral_ < 0 || (!saturated && std::fabs(out_.request[2] - out_.allocated[2]) < 0.5F))
        {
            yaw_integral_ = limit(yaw_integral_ + 30.0F * error * DT, 5.0F);
        }
        return true;
    }

  private:
    static constexpr float DT = 0.001F, WHEEL_GAIN = 51.0F, STEER_GAIN = 1000.0F, WHEEL_LIMIT = 2.46F;
    static constexpr WheelValues WHEEL_INERTIA{0.00329F, 0.00306F, 0.00320F, 0.00323F};
    static float limit(float x, float bound)
    {
        return std::clamp(x, -bound, bound);
    }

    void reset()
    {
        out_ = {};
        steering_ = running_ = false;
        history_ = false;
        acceleration_ = {};
        yaw_integral_ = 0;
        for (auto &o : wheel_eso_)
        {
            o.reset();
        }
        for (auto &o : steer_eso_)
        {
            o.reset();
        }
    }

    Wrench body_command(kinematics::ChassisVelocity v, kinematics::ChassisVelocity measured, float yaw)
    {
        const float c = std::cos(yaw), s = std::sin(yaw);
        const Wrench world{c * v.vx - s * v.vy, s * v.vx + c * v.vy, v.wz};
        if (history_)
        {
            for (std::size_t k = 0; k < 3; ++k)
            {
                const float max_accel = k == 2 ? drive_.angular_acceleration_rad_per_second2 : drive_.acceleration_mps2;
                const float derivative = limit((world[k] - last_world_[k]) / DT, 2.0F * max_accel);
                acceleration_[k] += 0.1F * (derivative - acceleration_[k]);
            }
        }
        last_world_ = world;
        history_ = true;
        // 标量平移增益与旋转可交换，速度误差直接在车体系相减。只对偏航稳态阻力开积分。
        constexpr float MASS = 21.76F, IZ = 1.075F, KP = 3.0F, YAW_KP = 15.0F;
        return {MASS * (c * acceleration_[0] + s * acceleration_[1] + KP * (v.vx - measured.vx)),
                MASS * (-s * acceleration_[0] + c * acceleration_[1] + KP * (v.vy - measured.vy)),
                IZ * (acceleration_[2] + YAW_KP * (v.wz - measured.wz) + yaw_integral_)};
    }

    bool steer_step(std::size_t i, const SwerveChassis::AxisReport &axis)
    {
        auto &observer = steer_eso_[i];
        const float angle = observer.state(0) + math::wrap_pi(axis.position_rad - observer.state(0));
        if (!observer.update(angle, axis.torque_newton_meter, DT))
        {
            return false;
        }
        const float rate = math::wrap_pi(axis.target - last_target_[i]) / DT;
        last_target_[i] = axis.target;
        const float feed = steering_ && std::fabs(rate) <= 30.0F ? rate : 0.0F;
        const float error = math::wrap_pi(axis.target - observer.state(0));
        constexpr float WC = 40.0F;
        const float u = WC * WC * error + 2.0F * WC * (feed - observer.state(1));
        out_.steer_disturbance[i] = observer.disturbance();
        out_.steer[i] = limit(u / STEER_GAIN - limit(0.9F * observer.disturbance() / STEER_GAIN, 0.8F), 1.0F);
        return true;
    }

    ForceGroup group_{};
    SwerveDrive::Parameters drive_{};
    float radius_{}, yaw_integral_{};
    Output out_{};
    std::array<estimate::Eso<1>, 4> wheel_eso_{};
    std::array<estimate::Eso<2>, 4> steer_eso_{};
    Wrench acceleration_{}, last_world_{};
    WheelValues last_target_{};
    bool history_{}, running_{}, steering_{};
};
} // namespace chassis
#endif
