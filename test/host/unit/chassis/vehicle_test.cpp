// 底盘的整车速度模式：8 个关节由测试经 JointLink 扮演驱动，车体、轮、舵是 vehicle_sim.hpp 的模型；
// command.chassis 由测试发布（云台的 yaw 在世界系里给定，θ = 云台 yaw − 车体 yaw）。
// 场景按参数分进程运行（每个 topic 只能有一个发布者）。
#include "chassis/chassis.hpp"
#include "driver/motor/joint.hpp"
#include "mock_hal.hpp"
#include "mock_os.hpp"
#include "topics/command.hpp"
#include "topics/safety.hpp"
#include "unit/chassis/vehicle_sim.hpp"
#include "utils/math/basic_math.hpp"

#include <array>
#include <cassert>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <string>

namespace
{

using Chassis = chassis::SwerveChassis;
using topics::command::ChassisMode;

constexpr std::size_t WHEEL_COUNT{Chassis::WHEEL_COUNT};
constexpr std::size_t STEER_COUNT{Chassis::STEER_COUNT};
constexpr std::size_t JOINT_COUNT{Chassis::JOINT_COUNT};
constexpr hal::os::Microseconds STEP_US{1000U};
constexpr double TWO_PI{6.28318530717958647692};

void require(bool condition, const char *message)
{
    if (!condition)
    {
        std::fprintf(stderr, "失败：%s\n", message);
        assert(false);
    }
}

bool near(double actual, double expected, double tolerance)
{
    return std::fabs(actual - expected) <= tolerance;
}

// 改一份可调参数并让能力处理；返回是否被接受（原来 request_tuning 的用法）
bool apply_tunable(Chassis &chassis, const Chassis::Tunable &tunable)
{
    const std::uint32_t rejected_before = chassis.parameters().rejected_count();
    chassis.parameters().request(tunable);
    chassis.step(hal::os::now_us());
    return chassis.parameters().rejected_count() == rejected_before;
}

constexpr hal::os::Microseconds us(double seconds)
{
    return static_cast<hal::os::Microseconds>(seconds * 1.0e6);
}

// 整车参数：模块 ±0.2 m、轮半径 0.06、单轮上限 1.75、平移上限 2、角速度上限 8
chassis::SwerveDrive::Parameters drive_parameters()
{
    return chassis::SwerveDrive::Parameters{
        {{{0.2F, 0.2F}, {-0.2F, 0.2F}, {-0.2F, -0.2F}, {0.2F, -0.2F}}},
        0.06F,
        1.75F,
        0.02F,
        2.0F,
        8.0F,
        3.0F,
        20.0F,
        6.0F,
        0.3F,
        10000U,
    };
}

// 关节增益：轮 0–3 速度环 0.5/2.5、舵 4–7 角度环 15、速度环 0.15/0.5
chassis::SwerveChassis::Parameters parameters(std::uint32_t vehicle_enabled)
{
    Chassis::Parameters value{};
    for (std::size_t index = 0U; index < WHEEL_COUNT; ++index)
    {
        value.tunable.speed[index] = {0.5F, 2.5F, 0.0F, 0.3F, 2.46F};
        value.tunable.position[index] = {8.0F, 0.0F, 0.0F, 0.0F, 10.0F};
        value.maximum_torque_newton_meter[index] = 3.69F;
        value.maximum_speed_rad_per_second[index] = 30.0F;
    }
    for (std::size_t index = WHEEL_COUNT; index < JOINT_COUNT; ++index)
    {
        value.tunable.speed[index] = {0.15F, 0.5F, 0.0F, 0.3F, 2.0F};
        value.tunable.position[index] = {15.0F, 0.0F, 0.0F, 0.0F, 20.0F};
        value.maximum_torque_newton_meter[index] = 2.0F;
        value.maximum_speed_rad_per_second[index] = 30.0F;
    }
    value.tunable.default_dt_seconds = 0.001F;
    value.tunable.drive = drive_parameters();
    value.tunable.vehicle = {vehicle_enabled, 0.1F, 1.0F, 30000U, 0U};
    return value;
}

/** 一拍里关节的期望：位置、速度、上一拍的力矩由车体模型给，出力按底盘请求。 */
struct Rig
{
    explicit Rig(bool vehicle_enabled = true, hal::os::Microseconds manual_lease_us = 0U)
        : chassis_parameters(parameters(vehicle_enabled ? 1U : 0U))
    {
        chassis_parameters.manual_lease_us = manual_lease_us;
        mock::reset();
        mock::set_now_us(0U);
        online.fill(true);
        for (std::size_t index = 0U; index < WHEEL_COUNT; ++index)
        {
            device::JointLink::Binding binding{};
            binding.modes = device::JointLink::TORQUE_ONLY;
            binding.motor_maximum_torque_newton_meter = 3.69F;
            require(device::JointLink::bind(wheels[index], binding), "绑不上轮关节");
            device::JointLink::set_available(wheels[index], true);
            device::JointLink::set_status(wheels[index], true, false, false, 0U);
        }
        for (std::size_t index = 0U; index < STEER_COUNT; ++index)
        {
            device::JointLink::Binding binding{};
            binding.modes = device::JointLink::TORQUE_ONLY;
            binding.motor_maximum_torque_newton_meter = 2.223F;
            binding.position_absolute = true;
            require(device::JointLink::bind(steers[index], binding), "绑不上舵关节");
            device::JointLink::set_available(steers[index], true);
            device::JointLink::set_status(steers[index], true, false, false, 0U);
        }
        const bool initialized = chassis.init(Chassis::Config{{&wheels[0], &wheels[1], &wheels[2], &wheels[3]},
                                                              {&steers[0], &steers[1], &steers[2], &steers[3]},
                                                              chassis_parameters,
                                                              capture.data(),
                                                              capture.size()});
        require(initialized, "底盘 init 失败");
        publisher = topics::command::chassis.claim_publisher();
        require(static_cast<bool>(publisher), "拿不到 command.chassis 的发布者");
        stop_publisher = topics::safety::stop.claim_publisher();
        require(static_cast<bool>(stop_publisher), "拿不到 safety.stop 的发布者");
    }

    /** 操作手确认一次（运行拨杆停够再拨上）：arm_sequence 加 1，随下一帧 safety.stop 发出。 */
    void operator_rearm()
    {
        ++arm_sequence;
    }

    void set_command(ChassisMode new_mode, float vx, float vy, float wz)
    {
        mode = new_mode;
        command_vx = vx;
        command_vy = vy;
        command_wz = wz;
    }

    void set_acceleration(float value)
    {
        chassis_parameters.tunable.drive.acceleration_mps2 = value;
        require(apply_tunable(chassis, chassis_parameters.tunable), "调参该被接受");
    }

    void step()
    {
        mock::set_now_us(now);
        // 1. 把车体模型的状态写进 8 个关节
        for (std::size_t index = 0U; index < WHEEL_COUNT; ++index)
        {
            device::MotorFeedback feedback{};
            feedback.position_rad = plant.wheel_position(index);
            feedback.velocity_rad_per_second = plant.wheel_velocity(index);
            feedback.torque_newton_meter = static_cast<float>(wheel_torque[index]);
            feedback.temperature_celsius = 30.0F;
            feedback.stamp_us = now;
            device::JointLink::publish(wheels[index], feedback);
            device::JointLink::set_status(
                wheels[index], online[index], device::JointLink::enable_requested(wheels[index]), false, 0U);
        }
        for (std::size_t index = 0U; index < STEER_COUNT; ++index)
        {
            device::MotorFeedback feedback{};
            feedback.position_rad = plant.steer_position(index);
            feedback.velocity_rad_per_second = plant.steer_velocity(index);
            feedback.torque_newton_meter = static_cast<float>(steer_torque[index]);
            feedback.temperature_celsius = 30.0F;
            feedback.stamp_us = now;
            device::JointLink::publish(steers[index], feedback);
            device::JointLink::set_status(steers[index],
                                          online[WHEEL_COUNT + index],
                                          device::JointLink::enable_requested(steers[index]),
                                          false,
                                          0U);
        }
        // 2. 2 ms 一帧（和链路一样）
        if (publishing && (steps % 2U) == 0U)
        {
            topics::command::Chassis message{};
            message.mode = mode;
            message.vx = command_vx;
            message.vy = command_vy;
            message.wz = command_wz;
            message.yaw_joint_rad = math::wrap_pi(gimbal_yaw - static_cast<float>(plant.yaw));
            message.yaw_joint_rate = gimbal_rate - static_cast<float>(plant.wz);
            message.timestamp_us = now;
            publisher.publish(message);
            last_publish_us = now;
            topics::safety::Stop stop{};
            stop.stop = false;
            stop.arm_sequence = arm_sequence;
            stop.timestamp_us = now;
            stop_publisher.publish(stop);
        }
        // 3. 底盘算一拍
        chassis.step(now);
        // 4. 取这一拍的力矩
        for (std::size_t index = 0U; index < WHEEL_COUNT; ++index)
        {
            wheel_torque[index] = device::JointLink::command(wheels[index], now).torque_newton_meter;
        }
        for (std::size_t index = 0U; index < STEER_COUNT; ++index)
        {
            steer_torque[index] = device::JointLink::command(steers[index], now).torque_newton_meter;
        }
        // 5. 车体模型走 1 ms
        plant.advance(wheel_torque, steer_torque, 1.0e-3);
        now += STEP_US;
        ++steps;
    }

    /** 从现在起再跑 seconds 秒。 */
    void run(double seconds)
    {
        run_until(now + us(seconds));
    }

    /** 跑到 target 那一拍也执行完（now 变成 target + 1 ms）。 */
    void run_until(hal::os::Microseconds target)
    {
        while (now < target + STEP_US)
        {
            step();
        }
    }

    void run_steps(std::uint32_t count)
    {
        for (std::uint32_t index = 0U; index < count; ++index)
        {
            step();
        }
    }

    [[nodiscard]] double theta() const
    {
        return math::wrap_pi(gimbal_yaw - static_cast<float>(plant.yaw));
    }

    [[nodiscard]] Chassis::Phase phase() const
    {
        return chassis.report().phase;
    }

    [[nodiscard]] Chassis::DisableReason reason() const
    {
        return chassis.report().vehicle.reason;
    }

    [[nodiscard]] Chassis::DisableReason stop_reason() const
    {
        return chassis.report().vehicle.stop_reason;
    }

    vehicle_sim::Plant plant{};
    std::array<device::Joint, WHEEL_COUNT> wheels{};
    std::array<device::Joint, STEER_COUNT> steers{};
    Chassis::Parameters chassis_parameters;
    Chassis chassis;
    topic::Publisher<topics::command::Chassis> publisher{};
    topic::Publisher<topics::safety::Stop> stop_publisher{};
    std::uint32_t arm_sequence{7U};
    std::array<Chassis::CaptureSample, 256U> capture{};
    std::array<bool, JOINT_COUNT> online{};
    std::array<double, WHEEL_COUNT> wheel_torque{};
    std::array<double, STEER_COUNT> steer_torque{};
    ChassisMode mode{ChassisMode::FREE};
    float command_vx{0.0F};
    float command_vy{0.0F};
    float command_wz{0.0F};
    float gimbal_yaw{0.0F};
    float gimbal_rate{0.0F};
    bool publishing{true};
    hal::os::Microseconds now{0U};
    hal::os::Microseconds last_publish_us{0U};
    std::uint32_t steps{0U};
};

bool no_joint_requested(const Rig &rig)
{
    for (const device::Joint &joint : rig.wheels)
    {
        if (device::JointLink::enable_requested(joint))
        {
            return false;
        }
    }
    for (const device::Joint &joint : rig.steers)
    {
        if (device::JointLink::enable_requested(joint))
        {
            return false;
        }
    }
    return true;
}

/** 一段时间里车体速度的平均与极值。 */
struct Window
{
    double sum_vx{0.0};
    double sum_vy{0.0};
    double sum_wz{0.0};
    double min_wz{0.0};
    double max_wz{0.0};
    std::size_t count{0U};

    void add(const vehicle_sim::Plant &plant)
    {
        sum_vx += plant.vx;
        sum_vy += plant.vy;
        sum_wz += plant.wz;
        min_wz = std::fmin(min_wz, plant.wz);
        max_wz = std::fmax(max_wz, plant.wz);
        ++count;
    }

    [[nodiscard]] double vx() const
    {
        return count > 0U ? sum_vx / static_cast<double>(count) : 0.0;
    }

    [[nodiscard]] double vy() const
    {
        return count > 0U ? sum_vy / static_cast<double>(count) : 0.0;
    }

    [[nodiscard]] double wz() const
    {
        return count > 0U ? sum_wz / static_cast<double>(count) : 0.0;
    }
};

/** 从 from 跑到 to，边跑边统计；每一步之后调用 check（可空）。 */
template <typename Check>
Window window(Rig &rig, double from, double to, Check check)
{
    Window result{};
    rig.run_until(us(from));
    while (rig.now < us(to) + STEP_US)
    {
        rig.step();
        // 这一步之后车体模型已经走完，车体状态对应这一步
        result.add(rig.plant);
        check();
    }
    return result;
}

void scenario_straight()
{
    Rig rig;
    rig.set_command(ChassisMode::FREE, 1.0F, 0.0F, 0.0F);
    rig.run(0.2);
    require(rig.plant.vx <= 0.7, "0.2 s 时车速该还在斜坡上");
    require(rig.phase() == Chassis::Phase::RUN, "舵已经在 0，第一帧之后就该是 RUN");

    const Window steady = window(rig, 1.0, 2.0, [] {});
    require(steady.count > 900U, "统计窗口不对");
    require(near(steady.vx(), 1.0, 0.03), "1–2 s 的 vx 平均该是 1 m/s");
    require(std::fabs(steady.vy()) <= 0.03, "直行时侧向速度该接近 0");
    require(std::fabs(steady.wz()) <= 0.02, "直行时角速度该接近 0");
    require(rig.phase() == Chassis::Phase::RUN, "该一直是 RUN");
    require(near(rig.chassis.report().odometry.vx, rig.plant.vx, 0.03), "里程计该跟上轮速");
    require(rig.chassis.report().vehicle.command.vx > 0.99F, "交给逆解的 vx 该到 1");
}

void scenario_lateral()
{
    Rig rig;
    rig.set_command(ChassisMode::FREE, 0.0F, 1.0F, 0.0F);
    // ALIGN 期间轮力矩精确为 0
    while (rig.phase() != Chassis::Phase::RUN)
    {
        rig.step();
        if (rig.phase() == Chassis::Phase::ALIGN)
        {
            for (std::size_t index = 0U; index < WHEEL_COUNT; ++index)
            {
                require(rig.chassis.report().axes[index].output_newton_meter == 0.0F, "ALIGN 期间轮不该出力");
            }
        }
        require(rig.now < us(1.0), "ALIGN 拖太久");
        require(rig.reason() == Chassis::DisableReason::NONE, "对位期间不该被挡");
    }
    require(rig.chassis.report().vehicle.align_duration_us <= us(0.4), "ALIGN 该在 0.4 s 内结束");
    require(rig.chassis.report().vehicle.enable_count == 1U, "只该进一次 ALIGN");

    const Window steady = window(rig, 1.0, 2.0, [] {});
    require(near(steady.vy(), 1.0, 0.03), "1–2 s 的 vy 平均该是 1 m/s");
    require(std::fabs(steady.vx()) <= 0.03, "横移时纵向速度该接近 0");
    for (std::size_t index = 0U; index < STEER_COUNT; ++index)
    {
        require(std::fabs(std::sin(math::wrap_pi(rig.plant.steer_position(index)))) >= 0.998F, "四个舵该转到 ±π/2");
    }
}

void scenario_gimbal_frame()
{
    Rig rig;
    rig.gimbal_yaw = 1.5707963F; // 云台朝左：云台系的"前"就是车体的"左"
    rig.set_command(ChassisMode::FREE, 1.0F, 0.0F, 0.0F);
    rig.run(1.0);
    const Window steady = window(rig, 1.0, 2.0, [] {});
    require(near(steady.vy(), 1.0, 0.03), "云台朝左时向云台前方走就是车往左走");
    require(std::fabs(steady.vx()) <= 0.03, "车体 x 方向该接近 0");
    require(rig.phase() == Chassis::Phase::RUN, "该是 RUN");
}

void scenario_spin()
{
    Rig rig;
    rig.set_command(ChassisMode::SPIN, 0.0F, 0.0F, 4.0F);
    rig.run(1.0);
    require(rig.chassis.report().vehicle.align_duration_us <= us(0.4), "ALIGN 该在 0.4 s 内结束");

    const Window steady = window(rig, 1.0, 2.0, [] {});
    require(near(steady.wz(), 4.0, 0.2), "1–2 s 的角速度该是 4 rad/s");
    require(std::fabs(steady.vx()) <= 0.03 && std::fabs(steady.vy()) <= 0.03, "小陀螺不该有平移");
    require(near(rig.chassis.report().odometry.wz, rig.plant.wz, 0.1), "里程计的 wz 该跟上");
}

void scenario_spin_translate()
{
    Rig rig;
    rig.set_acceleration(1.0F);
    rig.set_command(ChassisMode::SPIN, 0.5F, 0.0F, 4.0F);
    rig.run(1.5);
    const double start_x = rig.plant.x;
    const double start_y = rig.plant.y;
    double sum_wz = 0.0;
    double max_error = 0.0;
    std::size_t count = 0U;
    while (rig.now < us(2.5) + STEP_US)
    {
        rig.step();
        sum_wz += rig.plant.wz;
        for (const float error : rig.chassis.report().vehicle.steer_error_rad)
        {
            max_error = std::fmax(max_error, std::fabs(error));
        }
        ++count;
    }
    require(count > 900U, "统计窗口不对");
    require(rig.plant.x - start_x >= 0.45, "小陀螺平移一个世界系 x 方向该走够");
    require(std::fabs(rig.plant.y - start_y) <= 0.10, "世界系 y 方向的偏移该小");
    require(near(sum_wz / static_cast<double>(count), 4.0, 0.2), "角速度平均该是 4");
    require(max_error <= 0.15, "舵误差最大值该被前馈压住");
}

void scenario_follow()
{
    Rig rig;
    rig.set_command(ChassisMode::FOLLOW, 0.0F, 0.0F, 0.0F);
    rig.run(0.5);
    rig.gimbal_yaw = 0.5F; // 云台跳一下，角速度保持 0
    rig.run(1.0);
    require(std::fabs(rig.theta()) < 0.05, "1.5 s 时 θ 该小于 0.05");
    double min_theta = 1.0;
    double max_wz = 0.0;
    while (rig.now < us(3.0) + STEP_US)
    {
        rig.step();
        min_theta = std::fmin(min_theta, rig.theta());
        max_wz = std::fmax(max_wz, rig.plant.wz);
    }
    require(std::fabs(rig.theta()) < 0.02, "3.0 s 时 θ 该小于 0.02");
    require(min_theta >= -0.05, "跟随不该超调");
    require(max_wz > 0.0, "跟随的转向该对");
    require(rig.phase() == Chassis::Phase::RUN, "零速跟随该一直是 RUN");
}

void scenario_stop()
{
    Rig rig;
    rig.set_command(ChassisMode::FREE, 1.0F, 0.0F, 0.0F);
    rig.run(1.5);
    require(rig.plant.vx > 0.9, "停车前该在跑");
    rig.set_command(ChassisMode::FREE, 0.0F, 0.0F, 0.0F);
    bool stopped = false;
    hal::os::Microseconds stopped_at{0U};
    while (rig.now < us(2.0) + STEP_US)
    {
        rig.step();
        require(rig.phase() == Chassis::Phase::RUN, "停车不该退出 RUN");
        if (!stopped && std::fabs(rig.plant.vx) < 0.05)
        {
            stopped = true;
            stopped_at = rig.now;
        }
    }
    require(stopped && stopped_at <= us(2.0), "半秒内该停住");

    std::array<float, STEER_COUNT> targets{};
    bool has_targets = false;
    while (rig.now < us(3.0) + STEP_US)
    {
        rig.step();
        require(rig.phase() == Chassis::Phase::RUN, "停车后该一直是 RUN");
        for (std::size_t index = 0U; index < STEER_COUNT; ++index)
        {
            const float target = rig.chassis.report().axes[WHEEL_COUNT + index].target;
            if (!has_targets)
            {
                targets[index] = target;
            }
            else
            {
                require(target == targets[index], "零速时舵目标该保持不变");
            }
        }
        has_targets = true;
    }
}

void scenario_restart()
{
    Rig rig;
    rig.set_command(ChassisMode::FREE, 1.0F, 0.0F, 0.0F);
    rig.run(1.0);
    rig.set_command(ChassisMode::FREE, 0.0F, 0.0F, 0.0F);
    rig.run(1.0);
    rig.set_command(ChassisMode::FREE, 0.0F, 1.0F, 0.0F);
    const double start_x = rig.plant.x;
    while (rig.now < us(2.2) + STEP_US)
    {
        rig.step();
        require(rig.phase() == Chassis::Phase::RUN, "停下再走不该重新 ALIGN");
        for (std::size_t index = 0U; index < WHEEL_COUNT; ++index)
        {
            const float cosine = std::cos(rig.chassis.report().vehicle.steer_error_rad[index]);
            const float expected =
                rig.chassis.report().vehicle.wheel_rad_per_second[index] * (cosine > 0.0F ? cosine : 0.0F);
            require(near(rig.chassis.report().axes[index].target, expected, 1.0e-4), "轮速目标该是逆解值乘 cos 舵误差");
        }
    }
    while (rig.now < us(3.0) + STEP_US)
    {
        rig.step();
        require(rig.phase() == Chassis::Phase::RUN, "该一直是 RUN");
    }
    require(std::fabs(rig.plant.x - start_x) <= 0.03, "横移时世界系 x 方向不该走");
}

void scenario_hold()
{
    Rig rig;
    rig.set_command(ChassisMode::FREE, 1.0F, 0.0F, 0.0F);
    rig.run(1.5);
    rig.set_command(ChassisMode::FREE, 0.0F, 0.0F, 0.0F);
    rig.run_until(us(1.79));
    const double before = rig.plant.steer_angle[0];
    while (rig.now < us(1.8) + STEP_US)
    {
        rig.step();
    }
    while (rig.now < us(1.9) + STEP_US)
    {
        rig.plant.steer_disturbance[0] = 0.5;
        rig.step();
    }
    rig.plant.steer_disturbance[0] = 0.0;
    while (rig.now < us(3.0) + STEP_US)
    {
        rig.step();
    }
    require(std::fabs(rig.plant.steer_angle[0] - before) <= 0.03, "扰动后舵该回到原来的角（参考是上一拍目标）");
}

void scenario_timeout()
{
    Rig rig;
    rig.set_command(ChassisMode::FREE, 1.0F, 0.0F, 0.0F);
    rig.run(1.0);
    require(rig.phase() == Chassis::Phase::RUN, "先该跑起来");
    rig.publishing = false;
    const hal::os::Microseconds last = rig.last_publish_us;

    rig.run_until(last + 29000U);
    require(rig.phase() == Chassis::Phase::RUN, "29 ms 时还该是 RUN");
    rig.run_until(last + 30000U);
    require(rig.phase() == Chassis::Phase::DISABLED, "30 ms 时该停");
    require(rig.reason() == Chassis::DisableReason::COMMAND_TIMEOUT, "原因该是 COMMAND_TIMEOUT");
    require(rig.stop_reason() == Chassis::DisableReason::COMMAND_TIMEOUT, "停下来的原因该保留");
    require(no_joint_requested(rig), "停之后不该有任何出力请求");
    const Chassis::VehicleReport &stopped = rig.chassis.report().vehicle;
    require(stopped.target.vx == 0.0F && stopped.command.vx == 0.0F, "停下后报告里不该留着上一拍的目标与指令");
    for (std::size_t index = 0U; index < WHEEL_COUNT; ++index)
    {
        require(stopped.wheel_rad_per_second[index] == 0.0F && stopped.steer_error_rad[index] == 0.0F,
                "停下后报告里不该留着上一拍的轮速与舵误差");
    }

    rig.publishing = true;
    rig.run(0.3);
    require(rig.phase() == Chassis::Phase::RUN, "恢复之后该重新跑起来");
    require(rig.chassis.report().vehicle.enable_count == 2U, "恢复该重新进一次 ALIGN");
}

void scenario_drive_failed()
{
    // 指令换算不了（模式的取值非法）：不进 ALIGN，关节不被使能一下又撤销
    Rig rig;
    rig.set_command(static_cast<ChassisMode>(7U), 1.0F, 0.0F, 0.0F);
    while (rig.now < us(0.1) + STEP_US)
    {
        rig.step();
        require(rig.phase() == Chassis::Phase::DISABLED, "换算不了时该是 DISABLED");
        require(rig.reason() == Chassis::DisableReason::DRIVE_FAILED, "原因该是 DRIVE_FAILED");
        require(no_joint_requested(rig), "换算不了时不该有出力请求");
    }
    require(rig.chassis.report().vehicle.enable_count == 0U, "换算不了时不该进 ALIGN");
    require(rig.chassis.report().vehicle.drive_failures > 0U, "换算失败该计数");

    rig.set_command(ChassisMode::FREE, 1.0F, 0.0F, 0.0F);
    rig.run(0.3);
    require(rig.phase() == Chassis::Phase::RUN, "指令正常后该跑起来");
    require(rig.chassis.report().vehicle.enable_count == 1U, "只该进一次 ALIGN");

    // 运行中换算失败：停下、原因保留；指令正常了也不自己恢复，要操作手重新确认（arm_sequence 变了）
    rig.set_command(static_cast<ChassisMode>(7U), 1.0F, 0.0F, 0.0F);
    rig.run(0.01);
    require(rig.phase() == Chassis::Phase::DISABLED, "运行中换算失败该停");
    require(rig.stop_reason() == Chassis::DisableReason::DRIVE_FAILED, "停下来的原因该保留");
    require(no_joint_requested(rig), "停之后不该有任何出力请求");
    require(rig.chassis.report().vehicle.enable_count == 1U, "换算不了时不该再进 ALIGN");

    rig.set_command(ChassisMode::FREE, 1.0F, 0.0F, 0.0F);
    rig.run(0.3);
    require(rig.phase() == Chassis::Phase::DISABLED, "指令正常了也不该自己恢复");
    require(rig.reason() == Chassis::DisableReason::REARM_REQUIRED, "原因该是 REARM_REQUIRED");
    require(no_joint_requested(rig), "等重新确认时不该有出力请求");
    // 只来一次 DISABLED 不算（仲裁在大 yaw 不可信、底盘锁住时也会发）
    rig.set_command(ChassisMode::DISABLED, 0.0F, 0.0F, 0.0F);
    rig.run(0.05);
    rig.set_command(ChassisMode::FREE, 1.0F, 0.0F, 0.0F);
    rig.run(0.3);
    require(rig.phase() == Chassis::Phase::DISABLED, "只来 DISABLED 不该算重新确认");
    require(rig.reason() == Chassis::DisableReason::REARM_REQUIRED, "原因该还是 REARM_REQUIRED");
    rig.operator_rearm();
    rig.run(0.3);
    require(rig.phase() == Chassis::Phase::RUN, "重新确认后该跑起来");
    require(rig.chassis.report().vehicle.enable_count == 2U, "恢复该重新进一次 ALIGN");
}

void scenario_disabled()
{
    Rig rig;
    rig.set_command(ChassisMode::DISABLED, 0.0F, 0.0F, 0.0F);
    while (rig.now < us(0.5) + STEP_US)
    {
        rig.step();
        require(rig.phase() == Chassis::Phase::DISABLED, "指令 DISABLED 时该是 DISABLED");
        require(rig.reason() == Chassis::DisableReason::COMMAND_DISABLED, "原因该是 COMMAND_DISABLED");
        require(no_joint_requested(rig), "不该有出力请求");
    }
    rig.set_command(ChassisMode::FREE, 0.5F, 0.0F, 0.0F);
    rig.run(0.5);
    require(rig.phase() == Chassis::Phase::RUN, "改成 FREE 之后该跑起来");
}

void scenario_no_command()
{
    Rig rig;
    rig.publishing = false;
    rig.run(0.2);
    require(rig.phase() == Chassis::Phase::DISABLED, "没收到指令时该是 DISABLED");
    require(rig.reason() == Chassis::DisableReason::NO_COMMAND, "原因该是 NO_COMMAND");
    require(no_joint_requested(rig), "不该有出力请求");
}

void scenario_vehicle_off()
{
    Rig rig(false); // 参数里整车模式关着
    rig.set_command(ChassisMode::FREE, 1.0F, 0.0F, 0.0F);
    rig.run(0.2);
    require(rig.phase() == Chassis::Phase::DISABLED, "整车模式关着时该是 DISABLED");
    require(rig.reason() == Chassis::DisableReason::VEHICLE_OFF, "原因该是 VEHICLE_OFF");
    require(no_joint_requested(rig), "不该有出力请求");

    rig.chassis_parameters.tunable.vehicle.enabled = 1U;
    require(apply_tunable(rig.chassis, rig.chassis_parameters.tunable), "调参该被接受");
    rig.run(0.4);
    require(rig.phase() == Chassis::Phase::RUN, "打开整车模式之后该跑起来");
}

void scenario_gate()
{
    Rig rig;
    rig.set_command(ChassisMode::FREE, 1.0F, 0.0F, 0.0F);
    rig.run(1.0);
    require(rig.phase() == Chassis::Phase::RUN, "先该跑起来");
    rig.steers[2].set_inhibited(true);
    rig.step();
    require(rig.phase() == Chassis::Phase::DISABLED, "被安全门禁止时该停");
    require(rig.reason() == Chassis::DisableReason::GATE_LOCKED, "原因该是 GATE_LOCKED");
    require(no_joint_requested(rig), "停之后不该有任何出力请求");

    rig.run(0.1);
    rig.steers[2].set_inhibited(false);
    rig.run(0.4);
    require(rig.phase() == Chassis::Phase::RUN, "解除之后该重新跑起来");
    require(rig.stop_reason() == Chassis::DisableReason::GATE_LOCKED, "停下来的原因该保留");
}

void scenario_joint_fault()
{
    Rig rig;
    rig.set_command(ChassisMode::FREE, 1.0F, 0.0F, 0.0F);
    rig.run(1.0);
    require(rig.phase() == Chassis::Phase::RUN, "先该跑起来");
    rig.online[1] = false; // 左下轮离线
    rig.step();
    require(rig.phase() == Chassis::Phase::DISABLED, "关节离线时该停");
    require(rig.reason() == Chassis::DisableReason::JOINT_FAULT, "原因该是 JOINT_FAULT");
    require(no_joint_requested(rig), "停之后不该有任何出力请求");

    // 反馈恢复了也不自己转起来（还拨着的小陀螺会突然起转），要操作手重新确认
    rig.online[1] = true;
    rig.run(0.4);
    require(rig.phase() == Chassis::Phase::DISABLED, "反馈恢复后不该自己跑起来");
    require(rig.reason() == Chassis::DisableReason::REARM_REQUIRED, "原因该是 REARM_REQUIRED");
    require(rig.stop_reason() == Chassis::DisableReason::JOINT_FAULT, "停下来的原因该保留");
    require(no_joint_requested(rig), "等重新确认时不该有出力请求");

    // 轮掉线叠加大 yaw 不可信：仲裁发 DISABLED、之后恢复成 FREE，都不算重新确认（两种恢复顺序）
    rig.set_command(ChassisMode::DISABLED, 0.0F, 0.0F, 0.0F);
    rig.run(0.05);
    rig.set_command(ChassisMode::FREE, 1.0F, 0.0F, 0.0F);
    rig.run(0.4);
    require(rig.phase() == Chassis::Phase::DISABLED, "仲裁发过 DISABLED 也不该自己跑起来");
    require(rig.reason() == Chassis::DisableReason::REARM_REQUIRED, "原因该还是 REARM_REQUIRED");
    rig.online[1] = false;
    rig.set_command(ChassisMode::DISABLED, 0.0F, 0.0F, 0.0F);
    rig.run(0.05);
    rig.online[1] = true;
    rig.run(0.05);
    rig.set_command(ChassisMode::FREE, 1.0F, 0.0F, 0.0F);
    rig.run(0.4);
    require(rig.phase() == Chassis::Phase::DISABLED, "反着恢复也不该自己跑起来");

    // 关节还掉着时操作手先确认：故障消失后照常跑（确认发生在故障之后）
    rig.online[1] = false;
    rig.run(0.05);
    rig.operator_rearm();
    rig.run(0.05);
    rig.online[1] = true;
    rig.run(0.4);
    require(rig.phase() == Chassis::Phase::RUN, "重新确认后该跑起来");

    // 没在出力时（指令 DISABLED）出的关节故障也记下：恢复后要重新确认
    rig.set_command(ChassisMode::DISABLED, 0.0F, 0.0F, 0.0F);
    rig.run(0.05);
    rig.online[1] = false;
    rig.run(0.05);
    rig.online[1] = true;
    rig.set_command(ChassisMode::FREE, 1.0F, 0.0F, 0.0F);
    rig.run(0.4);
    require(rig.phase() == Chassis::Phase::DISABLED, "没出力时的故障恢复后也该等重新确认");
    require(rig.reason() == Chassis::DisableReason::REARM_REQUIRED, "原因该是 REARM_REQUIRED");
    rig.operator_rearm();
    rig.run(0.4);
    require(rig.phase() == Chassis::Phase::RUN, "重新确认后该跑起来");
}

// 行驶中大 yaw 比轮先掉几毫秒：仲裁先发 DISABLED，底盘已经不在出力时轮才掉线，故障照样记下；
// 只有大 yaw 掉过（底盘自己的关节没事）恢复后照常跟随
void scenario_reverse_fault()
{
    Rig rig;
    rig.set_command(ChassisMode::FREE, 1.0F, 0.0F, 0.0F);
    rig.run(1.0);
    require(rig.phase() == Chassis::Phase::RUN, "先该跑起来");
    rig.set_command(ChassisMode::DISABLED, 0.0F, 0.0F, 0.0F);
    rig.run(0.5);
    rig.set_command(ChassisMode::FREE, 1.0F, 0.0F, 0.0F);
    rig.run(0.5);
    require(rig.phase() == Chassis::Phase::RUN, "只有大 yaw 掉过：恢复后该照常跟随");

    for (int order = 0; order < 2; ++order)
    {
        for (const double lag : {0.001, 0.003, 0.02, 0.25})
        {
            rig.set_command(ChassisMode::DISABLED, 0.0F, 0.0F, 0.0F); // 大 yaw 不可信
            rig.run(lag);
            rig.online[0] = false;
            rig.run(0.2);
            if (order == 0)
            {
                rig.online[0] = true;
                rig.run(0.05);
                rig.set_command(ChassisMode::FREE, 1.0F, 0.0F, 0.0F);
            }
            else
            {
                rig.set_command(ChassisMode::FREE, 1.0F, 0.0F, 0.0F);
                rig.run(0.05);
                rig.online[0] = true;
            }
            rig.run(0.5);
            require(rig.phase() == Chassis::Phase::DISABLED, "大 yaw 先掉、轮后掉，恢复后不该自己跑起来");
            require(rig.reason() == Chassis::DisableReason::REARM_REQUIRED, "原因该是 REARM_REQUIRED");
            require(no_joint_requested(rig), "等重新确认时不该有出力请求");
            rig.operator_rearm();
            rig.run(0.5);
            require(rig.phase() == Chassis::Phase::RUN, "重新确认后该跑起来");
        }
    }
}

void scenario_align_timeout()
{
    // 舵被外力顶着进不了容差：0.3 s 后直接进 RUN，轮速按 cos 舵误差缩；不限时（0）就一直 ALIGN
    Rig rig;
    const auto jammed = [&](hal::os::Microseconds until)
    {
        while (rig.now < until)
        {
            rig.plant.steer_angle[0] = 1.0; // 左上舵卡在 1 rad（目标是 0）
            rig.plant.steer_rate[0] = 0.0;
            rig.step();
        }
    };
    rig.set_command(ChassisMode::FREE, 1.0F, 0.0F, 0.0F);
    jammed(rig.now + us(0.6));
    require(rig.phase() == Chassis::Phase::ALIGN, "不限时该一直 ALIGN");
    require(rig.chassis.report().vehicle.align_timeouts == 0U, "不限时不该计超时");

    rig.set_command(ChassisMode::DISABLED, 0.0F, 0.0F, 0.0F);
    rig.run(0.05);
    rig.chassis_parameters.tunable.vehicle.align_timeout_us = 300000U;
    require(apply_tunable(rig.chassis, rig.chassis_parameters.tunable), "调参该被接受");
    rig.set_command(ChassisMode::FREE, 1.0F, 0.0F, 0.0F);
    const hal::os::Microseconds start = rig.now;
    jammed(start + 299000U);
    require(rig.phase() == Chassis::Phase::ALIGN, "0.3 s 之前还该是 ALIGN");
    jammed(start + 303000U);
    require(rig.phase() == Chassis::Phase::RUN, "0.3 s 到了该进 RUN");
    require(rig.chassis.report().vehicle.align_timeouts == 1U, "超时该计数");
    jammed(rig.now + 2000U);
    for (std::size_t index = 0U; index < WHEEL_COUNT; ++index)
    {
        const float cosine = std::cos(rig.chassis.report().vehicle.steer_error_rad[index]);
        const float expected =
            rig.chassis.report().vehicle.wheel_rad_per_second[index] * (cosine > 0.0F ? cosine : 0.0F);
        require(near(rig.chassis.report().axes[index].target, expected, 1.0e-4), "轮速目标该是逆解值乘 cos 舵误差");
    }

    rig.chassis_parameters.tunable.vehicle.align_timeout_us = 5000001U;
    require(!apply_tunable(rig.chassis, rig.chassis_parameters.tunable), "超过 5 s 的限时该被拒绝");
}

void scenario_wrap()
{
    Rig rig;
    rig.plant.steer_offset = 1000.0 * TWO_PI; // 舵的位置多转了一千圈（float）
    rig.set_command(ChassisMode::FREE, 0.6F, 0.6F, 0.0F);
    rig.run(1.0);
    const Window steady = window(rig, 1.0, 2.0, [] {});
    require(near(steady.vx(), 0.6, 0.03), "舵角多圈时 vx 该跟指令一致");
    require(near(steady.vy(), 0.6, 0.03), "舵角多圈时 vy 该跟指令一致");
    require(std::fabs(steady.wz()) <= 0.02, "斜走时角速度该接近 0");
    require(rig.phase() == Chassis::Phase::RUN, "该是 RUN");
}

void scenario_manual()
{
    Rig rig;
    rig.set_command(ChassisMode::FREE, 1.0F, 0.0F, 0.0F);
    rig.run(1.0);
    require(rig.phase() == Chassis::Phase::RUN, "先该跑起来");

    Chassis::Command manual{};
    manual.sequence = 1U;
    manual.enable = 1U;
    rig.chassis.request_command(manual);
    rig.step();
    require(rig.phase() == Chassis::Phase::MANUAL, "手动指令进来该切到 MANUAL");
    require(rig.reason() == Chassis::DisableReason::MANUAL, "原因该是 MANUAL");
    require(rig.stop_reason() == Chassis::DisableReason::MANUAL, "停整车的原因为 MANUAL");

    manual.enable = 0U;
    manual.sequence = 2U;
    rig.chassis.request_command(manual);
    rig.run(0.5);
    require(rig.phase() == Chassis::Phase::RUN, "退回整车模式该重新对位、跑起来");
}

Chassis::Command wheel_torque(std::uint32_t sequence)
{
    Chassis::Command manual{};
    manual.sequence = sequence;
    manual.enable = 1U;
    manual.mode[0] = static_cast<std::uint32_t>(Chassis::Mode::TORQUE);
    manual.target[0] = 0.4F;
    return manual;
}

// 手动指令：安全门锁住就作废，解锁后旧指令不再生效，要调试器重新写
void scenario_manual_revoke()
{
    Rig rig(false); // 整车模式关着：作废后没有别的出力
    rig.chassis.request_command(wheel_torque(1U));
    rig.run(0.1);
    require(rig.phase() == Chassis::Phase::MANUAL, "手动指令该生效");
    require(rig.chassis.report().axes[0].output_newton_meter > 0.3F, "该按手动力矩出力");
    rig.wheels[2].set_inhibited(true);
    rig.run(0.1);
    rig.wheels[2].set_inhibited(false);
    rig.run(0.5);
    require(rig.phase() != Chassis::Phase::MANUAL, "锁过安全门：旧的手动指令不该再生效");
    require(no_joint_requested(rig), "解锁后不该再按旧指令出力");
    require(rig.chassis.report().manual_revoked_count == 1U, "作废次数该是 1");
    rig.chassis.request_command(wheel_torque(2U));
    rig.run(0.1);
    require(rig.phase() == Chassis::Phase::MANUAL, "调试器重新写之后该生效");
}

// 手动指令的租期：续租（sequence 加 1、内容不变）就一直有效，停写超过租期作废
void scenario_manual_lease()
{
    Rig rig(false, 300000U);
    std::uint32_t sequence = 10U;
    rig.chassis.request_command(wheel_torque(sequence));
    for (int lap = 0; lap < 10; ++lap)
    {
        rig.run(0.1);
        require(rig.phase() == Chassis::Phase::MANUAL, "续租期间该一直有效");
        rig.chassis.request_command(wheel_torque(++sequence));
    }
    rig.step(); // 这一拍收下最后一次续租
    const hal::os::Microseconds last = rig.now;
    while (rig.now < last + us(0.29))
    {
        rig.step();
        require(rig.phase() == Chassis::Phase::MANUAL, "租期以内该还有效");
    }
    rig.run(0.02);
    require(rig.phase() != Chassis::Phase::MANUAL, "停写超过租期该作废");
    require(rig.chassis.report().manual_revoked_count == 1U, "作废次数该是 1");
    require(no_joint_requested(rig), "作废后不该出力");
}

// 手动指令：关节新出现掉线就作废，调试器照常续租也不让旧指令在恢复后接着跑。另一个关节一直没接（台架常见）时也认得出
void scenario_manual_fault()
{
    Rig rig(false, 300000U);
    rig.online[6] = false; // 一个舵一直没上线：手动照样能用
    std::uint32_t sequence = 1U;
    rig.chassis.request_command(wheel_torque(sequence));
    const auto renew = [&](double seconds)
    {
        const hal::os::Microseconds until = rig.now + us(seconds);
        while (rig.now < until)
        {
            rig.run(0.1);
            Chassis::Command keep = rig.chassis.command();
            keep.sequence = ++sequence; // 同 chassis_ident_probe.py：只加 sequence
            rig.chassis.request_command(keep);
        }
    };
    renew(0.3);
    require(rig.phase() == Chassis::Phase::MANUAL, "有关节一直离线时手动该照样生效");
    require(rig.chassis.report().axes[0].output_newton_meter > 0.3F, "该按手动力矩出力");
    rig.online[0] = false; // 被测轮掉线
    renew(0.2);
    rig.online[0] = true;
    renew(0.6);
    require(rig.phase() != Chassis::Phase::MANUAL, "被测轮掉过线：旧的手动指令不该再生效");
    require(no_joint_requested(rig), "恢复后不该再按旧指令出力");
    require(rig.chassis.command().enable == 0U, "调试器那份的 enable 该被清掉");
    require(rig.chassis.report().manual_revoked_count == 1U, "作废次数该是 1");
    rig.chassis.request_command(wheel_torque(++sequence));
    rig.run(0.1);
    require(rig.phase() == Chassis::Phase::MANUAL, "调试器重新写之后该生效");
}

// 手动指令写给已经掉线的关节：当场作废，恢复后也不会接着跑；只是别的关节掉线、要动的关节在线时照常
void scenario_manual_offline()
{
    Rig rig(false, 300000U);
    std::uint32_t sequence = 1U;
    const auto renew = [&](double seconds)
    {
        const hal::os::Microseconds until = rig.now + us(seconds);
        while (rig.now < until)
        {
            rig.run(0.1);
            Chassis::Command keep = rig.chassis.command();
            keep.sequence = ++sequence; // 同 chassis_ident_probe.py：只加 sequence
            rig.chassis.request_command(keep);
        }
    };
    rig.run(0.3);
    rig.online[1] = false; // 1 号轮掉线（先在线、后掉线）
    rig.run(0.2);
    rig.chassis.request_command(wheel_torque(++sequence)); // 动的是 0 号轮
    renew(0.3);
    require(rig.phase() == Chassis::Phase::MANUAL, "别的关节掉线、要动的关节在线：该照常");
    require(rig.chassis.report().manual_revoked_count == 0U, "不该作废");
    rig.chassis.request_command(Chassis::Command{++sequence});
    rig.run(0.1);
    rig.online[0] = false; // 0 号轮也掉线，然后才写给它
    rig.run(0.2);
    rig.chassis.request_command(wheel_torque(++sequence));
    renew(0.3);
    rig.online[0] = true;
    rig.online[1] = true;
    renew(0.6);
    require(rig.phase() != Chassis::Phase::MANUAL, "写给掉线关节的指令：恢复后不该生效");
    require(no_joint_requested(rig), "恢复后不该出力");
    require(rig.chassis.report().manual_revoked_count == 1U, "作废次数该是 1");
}

void scenario_capture()
{
    Rig rig;
    rig.chassis.capture().request(100U, 2U);
    rig.set_command(ChassisMode::FREE, 1.0F, 0.0F, 0.0F);
    while (rig.now < us(0.3) + STEP_US)
    {
        const std::uint32_t before = rig.chassis.capture().control().count;
        rig.step();
        const record::Control &capture = rig.chassis.capture().control();
        if (capture.count > before)
        {
            const Chassis::CaptureSample &sample = rig.capture[capture.count - 1U];
            require(sample.phase == static_cast<std::uint32_t>(rig.chassis.report().phase), "录制的阶段该与报告一致");
            if (rig.phase() == Chassis::Phase::RUN)
            {
                require(near(sample.vx, rig.chassis.report().vehicle.command.vx, 1.0e-5), "录制里该是交给逆解的速度");
                require(near(sample.target[4], rig.chassis.report().axes[4].target, 1.0e-5),
                        "录制里该是这一拍的舵目标");
            }
        }
    }
    const record::Control &capture = rig.chassis.capture().control();
    require(capture.count == 100U && capture.target == 100U && capture.every == 2U, "录制的条数与间隔不对");
    for (std::size_t index = 1U; index < capture.count; ++index)
    {
        require(rig.capture[index].time_us - rig.capture[index - 1U].time_us == 2U * STEP_US, "相邻两条该差 2 ms");
    }
}

void scenario_reject()
{
    // init 时轮半径 0 → 返回 false
    std::array<device::Joint, JOINT_COUNT> joints{};
    for (device::Joint &joint : joints)
    {
        device::JointLink::Binding binding{};
        binding.modes = device::JointLink::TORQUE_ONLY;
        binding.motor_maximum_torque_newton_meter = 3.0F;
        require(device::JointLink::bind(joint, binding), "绑不上关节");
        device::JointLink::set_available(joint, true);
    }
    Chassis::Parameters bad = parameters(1U);
    bad.tunable.drive.wheel_radius_m = 0.0F;
    Chassis rejected;
    require(!rejected.init(Chassis::Config{{&joints[0], &joints[1], &joints[2], &joints[3]},
                                           {&joints[4], &joints[5], &joints[6], &joints[7]},
                                           bad}),
            "轮半径 0 时 init 该失败");

    Rig rig;
    rig.set_command(ChassisMode::FREE, 1.0F, 0.0F, 0.0F);
    rig.run(0.5);
    require(rig.phase() == Chassis::Phase::RUN, "先该跑起来");

    Chassis::Tunable value = rig.chassis_parameters.tunable;
    value.drive.wheel_radius_m = 0.0F;
    require(!apply_tunable(rig.chassis, value), "轮半径 0 的调参该被拒");
    require(rig.chassis.parameters().rejected_count() == 1U, "拒绝次数该加 1");

    value = rig.chassis_parameters.tunable;
    value.vehicle.align_tolerance_rad = 2.0F;
    require(!apply_tunable(rig.chassis, value), "对位容差 2.0 的调参该被拒");
    require(rig.chassis.parameters().rejected_count() == 2U, "拒绝次数该加 1");

    value = rig.chassis_parameters.tunable;
    value.vehicle.enabled = 2U;
    require(!apply_tunable(rig.chassis, value), "enabled = 2 的调参该被拒");
    require(rig.chassis.parameters().rejected_count() == 3U, "拒绝次数该加 1");

    // 单轮上限超过轮最大转速：这条限制不在线开（关节的最大转速是安全参数），init 时就挡住
    Chassis::Parameters mismatched = parameters(1U);
    mismatched.tunable.drive.maximum_wheel_speed_mps =
        mismatched.tunable.drive.wheel_radius_m * mismatched.maximum_speed_rad_per_second[0] + 0.1F;
    Chassis rejected_limits;
    require(!rejected_limits.init(Chassis::Config{{&joints[0], &joints[1], &joints[2], &joints[3]},
                                                  {&joints[4], &joints[5], &joints[6], &joints[7]},
                                                  mismatched}),
            "单轮上限超过轮最大转速时 init 该失败");

    // 旧参数照用，车照常跑
    rig.run(0.5);
    require(rig.phase() == Chassis::Phase::RUN && rig.plant.vx > 0.8, "被拒的调参不该影响运行");
}

} // namespace

int main(int argc, char **argv)
{
    const std::string scenario = argc > 1 ? argv[1] : "";
    if (scenario == "straight")
    {
        scenario_straight();
    }
    else if (scenario == "lateral")
    {
        scenario_lateral();
    }
    else if (scenario == "gimbal_frame")
    {
        scenario_gimbal_frame();
    }
    else if (scenario == "spin")
    {
        scenario_spin();
    }
    else if (scenario == "spin_translate")
    {
        scenario_spin_translate();
    }
    else if (scenario == "follow")
    {
        scenario_follow();
    }
    else if (scenario == "stop")
    {
        scenario_stop();
    }
    else if (scenario == "restart")
    {
        scenario_restart();
    }
    else if (scenario == "hold")
    {
        scenario_hold();
    }
    else if (scenario == "timeout")
    {
        scenario_timeout();
    }
    else if (scenario == "drive_failed")
    {
        scenario_drive_failed();
    }
    else if (scenario == "disabled")
    {
        scenario_disabled();
    }
    else if (scenario == "no_command")
    {
        scenario_no_command();
    }
    else if (scenario == "vehicle_off")
    {
        scenario_vehicle_off();
    }
    else if (scenario == "gate")
    {
        scenario_gate();
    }
    else if (scenario == "joint_fault")
    {
        scenario_joint_fault();
    }
    else if (scenario == "align_timeout")
    {
        scenario_align_timeout();
    }
    else if (scenario == "wrap")
    {
        scenario_wrap();
    }
    else if (scenario == "manual")
    {
        scenario_manual();
    }
    else if (scenario == "reverse_fault")
    {
        scenario_reverse_fault();
    }
    else if (scenario == "manual_revoke")
    {
        scenario_manual_revoke();
    }
    else if (scenario == "manual_lease")
    {
        scenario_manual_lease();
    }
    else if (scenario == "manual_fault")
    {
        scenario_manual_fault();
    }
    else if (scenario == "manual_offline")
    {
        scenario_manual_offline();
    }
    else if (scenario == "capture")
    {
        scenario_capture();
    }
    else if (scenario == "reject")
    {
        scenario_reject();
    }
    else
    {
        std::fprintf(stderr, "未知场景 %s\n", scenario.c_str());
        return 1;
    }
    return 0;
}
