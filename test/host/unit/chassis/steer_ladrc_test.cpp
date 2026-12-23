// 舵向二阶 LADRC：8 个关节由测试经 JointLink 扮演驱动，舵接一个按架空辨识搭的被控对象
// （J、黏性、库仑与静摩擦、一拍力矩延迟、6020 的编码器与 1 rpm 转速量化）。track 走整车模式，其余走手动 POSITION。
// 场景按参数分进程运行：step、wrap、saturation、disturbance、retune、switch、reenable、reject、track。
#include "chassis/chassis.hpp"
#include "mock_os.hpp"
#include "topics/command.hpp"

#include <array>
#include <cassert>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>

namespace
{

using Chassis = chassis::SwerveChassis;
using device::Joint;
using device::JointLink;

constexpr std::size_t JOINT_COUNT{Chassis::JOINT_COUNT};
constexpr std::size_t STEER{Chassis::WHEEL_COUNT}; // 测的是 0 号舵（关节 4）
constexpr hal::os::Microseconds DT_US{1000U};
constexpr float PI{3.14159265359F};
constexpr float TWO_PI{6.28318530718F};
constexpr float ENCODER_STEP{TWO_PI / 8192.0F};
constexpr float RPM_STEP{TWO_PI / 60.0F};

float wrap(float angle)
{
    return std::remainder(angle, TWO_PI);
}

/** 一个舵：θ̈ = (τ − B·ω − 摩擦 + 负载)/J，0.1 ms 子步积分；力矩晚一拍生效。 */
struct SteerPlant
{
    float inertia{0.001F};
    float viscous{0.015F};
    float coulomb{0.15F};
    float load{0.0F}; // 外加的常值力矩（N·m）
    float angle{0.0F};
    float rate{0.0F};
    float pending{0.0F}; // 这一拍收到、下一拍才生效的力矩
    float applied{0.0F};

    void step(float command)
    {
        applied = pending;
        pending = command;
        constexpr int SUBSTEPS{10};
        const float h = 1.0e-3F / static_cast<float>(SUBSTEPS);
        for (int k = 0; k < SUBSTEPS; ++k)
        {
            const float drive = applied + load - viscous * rate;
            if (std::fabs(rate) < 1.0e-3F && std::fabs(drive) <= coulomb)
            {
                rate = 0.0F; // 静摩擦黏住
                continue;
            }
            const float friction = rate > 0.0F || (rate == 0.0F && drive > 0.0F) ? coulomb : -coulomb;
            rate += h * (drive - friction) / inertia;
            angle += h * rate;
        }
    }

    float measured_angle() const
    {
        return std::round(angle / ENCODER_STEP) * ENCODER_STEP;
    }

    float measured_rate() const
    {
        return std::round(rate / RPM_STEP) * RPM_STEP;
    }
};

Chassis::Parameters parameters()
{
    Chassis::Parameters value{};
    for (std::size_t index = 0U; index < Chassis::WHEEL_COUNT; ++index)
    {
        value.tunable.speed[index] = {0.5F, 0.0F, 0.0F, 0.0F, 2.46F};
        value.tunable.position[index] = {8.0F, 0.0F, 0.0F, 0.0F, 10.0F};
        value.maximum_torque_newton_meter[index] = 3.69F;
    }
    for (std::size_t index = Chassis::WHEEL_COUNT; index < JOINT_COUNT; ++index)
    {
        // 与 profile 相同的串级 PID（架空整定），给切换场景用
        value.tunable.speed[index] = {0.03F, 0.15F, 0.0F, 0.6F, 1.0F};
        value.tunable.position[index] = {8.0F, 0.0F, 0.2F, 0.0F, 5.0F};
        value.maximum_torque_newton_meter[index] = 2.0F;
    }
    for (std::size_t index = 0U; index < JOINT_COUNT; ++index)
    {
        value.maximum_speed_rad_per_second[index] = 30.0F;
    }
    for (chassis::SteerLadrc &steer : value.tunable.steer)
    {
        steer = {static_cast<std::uint32_t>(chassis::SteerLaw::LADRC), 1000.0F, 200.0F, 40.0F, 1.0F, 0.8F, 0.0F, 0.5F};
    }
    value.tunable.default_dt_seconds = 0.001F;
    value.tunable.drive = chassis::SwerveDrive::Parameters{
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
    value.tunable.vehicle = {0U, 0.1F, 1.0F, 30000U, 0U};
    return value;
}

/** 底盘、8 个关节与四个舵的对象（整车模式要四个舵都对上位才进 RUN）；轮子不动。判据看 0 号舵。 */
struct Rig
{
    std::array<Joint, JOINT_COUNT> joints{};
    Chassis chassis{};
    std::array<SteerPlant, Chassis::STEER_COUNT> plants{};
    SteerPlant &plant{plants[0]};
    Chassis::Command command{};
    float torque{0.0F}; // 这一拍下发给 0 号舵的力矩
    hal::os::Microseconds now{1000U};

    explicit Rig(const Chassis::Parameters &value = parameters())
    {
        mock::reset();
        mock::set_now_us(now);
        Chassis::Config config{};
        for (std::size_t index = 0U; index < JOINT_COUNT; ++index)
        {
            JointLink::Binding binding{};
            binding.modes = JointLink::TORQUE_ONLY;
            binding.motor_maximum_torque_newton_meter = 3.69F;
            binding.position_absolute = true;
            assert(JointLink::bind(joints[index], binding));
            JointLink::set_available(joints[index], true);
            if (index < Chassis::WHEEL_COUNT)
            {
                config.wheels[index] = &joints[index];
            }
            else
            {
                config.steers[index - Chassis::WHEEL_COUNT] = &joints[index];
            }
        }
        config.parameters = value;
        assert(chassis.init(config));
        command.enable = 1U;
        for (std::size_t index = 0U; index < JOINT_COUNT; ++index)
        {
            command.mode[index] = static_cast<std::uint32_t>(index < Chassis::WHEEL_COUNT ? chassis::Mode::TORQUE
                                                                                          : chassis::Mode::POSITION);
        }
    }

    void target(float angle)
    {
        for (std::size_t index = STEER; index < JOINT_COUNT; ++index)
        {
            command.target[index] = angle;
        }
        ++command.sequence;
        chassis.request_command(command);
    }

    void tick()
    {
        now += DT_US;
        mock::set_now_us(now);
        for (std::size_t index = 0U; index < JOINT_COUNT; ++index)
        {
            Joint &joint = joints[index];
            JointLink::set_status(joint, true, JointLink::enable_requested(joint), false, 0U);
            const bool steer = index >= STEER;
            const SteerPlant &model = plants[steer ? index - STEER : 0U];
            JointLink::publish(
                joint,
                device::MotorFeedback{
                    steer ? model.measured_angle() : 0.0F, steer ? model.measured_rate() : 0.0F, 0.0F, 25.0F, now});
        }
        chassis.step(now);
        for (std::size_t steer = 0U; steer < Chassis::STEER_COUNT; ++steer)
        {
            const float command = JointLink::command(joints[STEER + steer], now).torque_newton_meter;
            plants[steer].step(command);
            if (steer == 0U)
            {
                torque = command;
            }
        }
    }

    /** 跑 n 拍，返回这段时间里沿 direction 方向的最大过冲（相对 goal，回绕后）。 */
    float run(int ticks, float goal, float direction)
    {
        float overshoot = 0.0F;
        for (int k = 0; k < ticks; ++k)
        {
            tick();
            overshoot = std::fmax(overshoot, direction * wrap(plant.angle - goal));
        }
        return overshoot;
    }

    float error(float goal) const
    {
        return wrap(plant.angle - goal);
    }

    bool apply(const Chassis::Tunable &tunable)
    {
        const std::uint32_t rejected = chassis.parameters().rejected_count();
        chassis.parameters().request(tunable);
        tick();
        return chassis.parameters().rejected_count() == rejected;
    }

    Chassis::Tunable tunable()
    {
        Chassis::Tunable value{};
        std::memcpy(&value, chassis.parameters().view().pending, sizeof(value));
        return value;
    }
};

/** 小阶跃：90% 上升时间、超调、0.3 s 后的残差。 */
void step()
{
    Rig rig{};
    rig.target(0.0F);
    rig.run(50, 0.0F, 1.0F);
    rig.target(0.2F);
    int rise = -1;
    float overshoot = 0.0F;
    for (int k = 0; k < 300; ++k)
    {
        rig.tick();
        if (rise < 0 && rig.plant.angle >= 0.18F)
        {
            rise = k + 1;
        }
        overshoot = std::fmax(overshoot, rig.plant.angle - 0.2F);
    }
    const float residual = std::fabs(rig.error(0.2F));
    std::printf("step: rise %d ms, overshoot %.4f rad, residual %.5f rad, f %.1f\n",
                rise,
                static_cast<double>(overshoot),
                static_cast<double>(residual),
                static_cast<double>(rig.chassis.report().axes[STEER].disturbance));
    // 串级 PID 在同一个对象上：上升 265–827 ms、超调到 23%、残差到 2.6°（Decision-20261219-01）
    assert(rise > 0 && rise <= 150); // 双重极点 ω_c = 40 的 90% 上升约 97 ms，加摩擦与延迟
    assert(overshoot <= 0.02F);
    assert(residual <= 4.0F * ENCODER_STEP);
    // 静止时扰动估计扛着库仑摩擦以内的残余，量级不超过 Fc·b₀
    assert(std::fabs(rig.chassis.report().axes[STEER].disturbance) <= 0.2F * 1000.0F);
}

/** 穿越 ±π：从 3.0 到 −3.0 走最近的方向（+0.283 rad），不绕一大圈。 */
void wrap_case()
{
    Rig rig{};
    for (SteerPlant &model : rig.plants)
    {
        model.angle = 3.0F;
    }
    rig.target(3.0F);
    rig.run(50, 3.0F, 1.0F);
    rig.target(-3.0F);
    float lowest = rig.plant.angle;
    for (int k = 0; k < 400; ++k)
    {
        rig.tick();
        lowest = std::fmin(lowest, rig.plant.angle);
    }
    std::printf("wrap: angle %.4f, lowest %.4f, error %.5f\n",
                static_cast<double>(rig.plant.angle),
                static_cast<double>(lowest),
                static_cast<double>(rig.error(-3.0F)));
    assert(lowest >= 2.95F);                                      // 没往回转
    assert(std::fabs(rig.plant.angle - (TWO_PI - 3.0F)) < 0.01F); // 停在 π 的另一侧
    assert(std::fabs(rig.error(-3.0F)) <= 4.0F * ENCODER_STEP);
}

/** 大阶跃顶到力矩上限（这里把速度环的输出上限压到 0.6 N·m，关节上限仍是 2）：LADRC 与 PID 用同一个上限；
 *  ESO 拿钳位后的力矩，收敛、超调有限、不积分饱和。 */
void saturation()
{
    Chassis::Parameters value = parameters();
    for (std::size_t index = STEER; index < JOINT_COUNT; ++index)
    {
        value.tunable.speed[index].output_limit = 0.6F;
    }
    for (chassis::SteerLadrc &steer : value.tunable.steer)
    {
        steer.compensation_limit = 0.5F;
    }
    Rig rig{value};
    rig.target(0.0F);
    rig.run(50, 0.0F, 1.0F);
    rig.target(2.5F);
    int saturated = 0;
    float overshoot = 0.0F;
    float worst = 0.0F; // 顶在上限时扰动估计的最大幅值（rad/s²）
    float peak = 0.0F;
    for (int k = 0; k < 1000; ++k)
    {
        rig.tick();
        peak = std::fmax(peak, std::fabs(rig.torque));
        if (std::fabs(rig.torque) >= 0.599F)
        {
            ++saturated;
            worst = std::fmax(worst, std::fabs(rig.chassis.report().axes[STEER].disturbance));
        }
        overshoot = std::fmax(overshoot, rig.plant.angle - 2.5F);
    }
    std::printf("saturation: %d ms at limit, |f| up to %.0f, overshoot %.4f, error %.5f\n",
                saturated,
                static_cast<double>(worst),
                static_cast<double>(overshoot),
                static_cast<double>(rig.error(2.5F)));
    assert(saturated >= 50);
    assert(peak <= 0.6F + 1.0e-6F);
    // 顶在上限时 ESO 看到的是钳位后的力矩：扰动估计仍是摩擦与黏性的量级（Fc·b₀ = 150，B·ω·b₀ 到 300），
    // 拿钳位前的力矩时它会把被削掉的那部分当成扰动，到 3000 左右
    assert(worst <= 1000.0F);
    assert(overshoot <= 0.1F);
    assert(std::fabs(rig.error(2.5F)) <= 4.0F * ENCODER_STEP);
}

/** 常值负载（落地后轮胎搓地的近似）：ESO 估出来补掉，稳态误差在几格编码器以内。 */
void disturbance()
{
    Rig rig{};
    rig.target(0.0F);
    rig.run(50, 0.0F, 1.0F);
    for (SteerPlant &model : rig.plants)
    {
        model.load = 0.4F;
    }
    const float overshoot = rig.run(600, 0.0F, 1.0F);
    const float estimate = rig.chassis.report().axes[STEER].disturbance / 1000.0F;
    std::printf("disturbance: peak %.4f, error %.5f, f/b0 %.3f\n",
                static_cast<double>(overshoot),
                static_cast<double>(rig.error(0.0F)),
                static_cast<double>(estimate));
    // 0.4 N·m 的负载阶跃（b₀·0.4 = 400 rad/s²）：ω₀ 200 的 ESO 约 20 ms 估出来，期间偏几十毫弧度
    assert(overshoot <= 0.06F);
    assert(std::fabs(rig.error(0.0F)) <= 4.0F * ENCODER_STEP);
    // 停住时静摩擦可正可负：f̂/b₀ 在 负载 ± Fc 之内
    assert(std::fabs(estimate - 0.4F) <= 0.15F + 0.03F);
}

/** 在线换参数：不清状态，换的那一拍力矩不跳，舵不动。 */
void retune()
{
    Rig rig{};
    for (SteerPlant &model : rig.plants)
    {
        model.load = 0.3F;
    }
    rig.target(0.5F);
    rig.run(600, 0.5F, 1.0F);
    const float before = rig.torque;
    Chassis::Tunable tunable = rig.tunable();
    tunable.steer[0].control_bandwidth = 30.0F;
    tunable.steer[0].observer_bandwidth = 150.0F;
    assert(rig.apply(tunable));
    const float jump = std::fabs(rig.torque - before);
    float drift = 0.0F;
    for (int k = 0; k < 300; ++k)
    {
        rig.tick();
        drift = std::fmax(drift, std::fabs(rig.error(0.5F)));
    }
    std::printf("retune: torque jump %.4f, drift %.5f\n", static_cast<double>(jump), static_cast<double>(drift));
    assert(jump <= 0.05F);
    assert(drift <= 0.005F);
}

/** PID → LADRC 在线切换：切换那一拍清新控制律的状态，不冲；再切回 PID 也不冲。 */
void switch_case()
{
    Chassis::Parameters value = parameters();
    for (chassis::SteerLadrc &steer : value.tunable.steer)
    {
        steer.law = static_cast<std::uint32_t>(chassis::SteerLaw::PID);
    }
    Rig rig{value};
    rig.target(0.3F);
    rig.run(1500, 0.3F, 1.0F);
    const float pid_error = std::fabs(rig.error(0.3F));
    assert(rig.chassis.report().axes[STEER].disturbance == 0.0F);

    Chassis::Tunable tunable = rig.tunable();
    tunable.steer[0].law = static_cast<std::uint32_t>(chassis::SteerLaw::LADRC);
    assert(rig.apply(tunable));
    float peak = std::fabs(rig.torque);
    for (int k = 0; k < 400; ++k)
    {
        rig.tick();
        peak = std::fmax(peak, std::fabs(rig.torque));
    }
    const float ladrc_error = std::fabs(rig.error(0.3F));
    std::printf("switch: PID error %.5f, LADRC error %.5f, peak torque %.3f\n",
                static_cast<double>(pid_error),
                static_cast<double>(ladrc_error),
                static_cast<double>(peak));
    assert(rig.chassis.report().axes[STEER].disturbance != 0.0F);
    assert(peak <= 1.0F);
    // PID 停在静摩擦里（几格编码器）；切过去以后不变差，也不冲
    assert(ladrc_error <= pid_error + ENCODER_STEP);

    tunable.steer[0].law = static_cast<std::uint32_t>(chassis::SteerLaw::PID);
    assert(rig.apply(tunable));
    assert(rig.chassis.report().axes[STEER].disturbance == 0.0F);
    assert(std::fabs(rig.torque) <= 1.0F);

    // 用 PID 转到别处，再切回 LADRC：ESO 里还是上次的角度与扰动，切换那一拍必须清掉
    rig.target(-0.4F);
    rig.run(1500, -0.4F, -1.0F);
    tunable.steer[0].law = static_cast<std::uint32_t>(chassis::SteerLaw::LADRC);
    assert(rig.apply(tunable));
    float again = std::fabs(rig.torque);
    for (int k = 0; k < 100; ++k)
    {
        rig.tick();
        again = std::fmax(again, std::fabs(rig.torque));
    }
    std::printf("switch back: peak torque %.3f\n", static_cast<double>(again));
    assert(again <= 1.0F);
}

/** 撤销后在另一个角度重新使能：ESO 用测量初始化，不带着旧扰动与旧角度起步。 */
void reenable()
{
    Rig rig{};
    for (SteerPlant &model : rig.plants)
    {
        model.load = 0.3F;
    }
    rig.target(0.0F);
    rig.run(500, 0.0F, 1.0F);
    rig.command.enable = 0U;
    ++rig.command.sequence;
    rig.chassis.request_command(rig.command);
    for (SteerPlant &model : rig.plants)
    {
        model.load = 0.0F;
    }
    rig.run(20, 0.0F, 1.0F);
    for (SteerPlant &model : rig.plants)
    {
        model.angle = 1.0F; // 不出力时被人转过去
        model.rate = 0.0F;
    }
    rig.run(5, 0.0F, 1.0F);
    rig.command.enable = 1U;
    rig.target(1.0F); // 目标就是当前角：一使能应当几乎不出力
    rig.tick();
    rig.tick();
    const float first = std::fabs(rig.torque);
    std::printf("reenable: first torque %.4f, f %.2f\n",
                static_cast<double>(first),
                static_cast<double>(rig.chassis.report().axes[STEER].disturbance));
    assert(first <= 0.05F);
    assert(std::fabs(rig.chassis.report().axes[STEER].disturbance) <= 50.0F);
}

/** 参数检查：law 超范围、LADRC 的参数无效时整块拒绝；用 PID 的舵不看 LADRC 参数。 */
void reject()
{
    Rig rig{};
    Chassis::Tunable good = rig.tunable();
    Chassis::Tunable bad = good;
    bad.steer[1].law = 2U;
    assert(!rig.apply(bad));
    bad = good;
    bad.steer[2].input_gain = 0.0F;
    assert(!rig.apply(bad));
    bad = good;
    bad.steer[3].observer_bandwidth = 2000.0F; // ω₀·dt > 1
    assert(!rig.apply(bad));
    bad = good;
    bad.steer[0].compensation_gain = 1.5F;
    assert(!rig.apply(bad));
    bad = good;
    bad.steer[0].friction_newton_meter = 3.0F; // 超过舵的力矩上限 2
    assert(!rig.apply(bad));
    bad = good;
    bad.steer[0].friction_speed = 0.0F;
    assert(!rig.apply(bad));
    Chassis::Tunable pid = good;
    pid.steer[1].law = static_cast<std::uint32_t>(chassis::SteerLaw::PID);
    pid.steer[1].input_gain = 0.0F;
    pid.steer[1].observer_bandwidth = 0.0F;
    assert(rig.apply(pid));
    // 字段表里有 32 项 LADRC，law 是 UINT32
    std::size_t ladrc = 0U;
    for (const param::Field &field : Chassis::TUNABLE_FIELDS)
    {
        if (std::strncmp(field.name, "steer[", 6U) == 0)
        {
            ++ladrc;
            const bool law = std::strstr(field.name, ".law") != nullptr;
            assert((field.type == param::FieldType::UINT32) == law);
        }
    }
    assert(ladrc == 32U);
    static_assert(sizeof(Chassis::CaptureSample) == 4U * (5U + 4U * 8U + 4U + 4U), "录制里每轮、每舵一个扰动估计");
    static_assert(sizeof(chassis::OmniChassis::CaptureSample) == 4U * (5U + 4U * 4U + 4U),
                  "全向轮底盘每轮一个扰动估计");
}

/**
 * 整车模式：平移方向来回摆（φ = 0.6·sin(2πt)），舵目标跟着摆、换向频繁。摩擦前馈按参考角速度给，
 * 不送进 ESO：换向时不用等 ESO 重新估摩擦。返回 0 号舵 0.5–2.5 s 的误差 RMS。
 */
float track_rms(topic::Publisher<topics::command::Chassis> &publisher, float friction)
{
    Chassis::Parameters value = parameters();
    value.tunable.vehicle.enabled = 1U;
    for (chassis::SteerLadrc &steer : value.tunable.steer)
    {
        steer.friction_newton_meter = friction;
        steer.friction_speed = 0.3F;
    }
    Rig rig{value};
    rig.command.enable = 0U; // 手动让路
    ++rig.command.sequence;
    rig.chassis.request_command(rig.command);
    float sum = 0.0F;
    int count = 0;
    for (int k = 0; k < 2500; ++k)
    {
        const float time = static_cast<float>(k) * 1.0e-3F;
        const float heading = 0.6F * std::sin(TWO_PI * time);
        publisher.publish(topics::command::Chassis{topics::command::ChassisMode::FREE,
                                                   0.5F * std::cos(heading),
                                                   0.5F * std::sin(heading),
                                                   0.0F,
                                                   0.0F,
                                                   0.0F,
                                                   rig.now + DT_US});
        rig.tick();
        if (k >= 500)
        {
            assert(rig.chassis.report().phase == chassis::Phase::RUN);
            const float error = rig.chassis.report().vehicle.steer_error_rad[0];
            sum += error * error;
            ++count;
        }
    }
    return std::sqrt(sum / static_cast<float>(count));
}

void track()
{
    // 一个进程只能认领一次发布者：两次对照共用
    topic::Publisher<topics::command::Chassis> publisher = topics::command::chassis.claim_publisher();
    assert(publisher);
    const float without = track_rms(publisher, 0.0F);
    const float with = track_rms(publisher, 0.15F);
    std::printf("track: error RMS %.5f rad without friction feedforward, %.5f with\n",
                static_cast<double>(without),
                static_cast<double>(with));
    assert(with <= 0.03F);
    assert(with <= 0.8F * without);
}

} // namespace

int main(int argc, char **argv)
{
    if (argc < 2)
    {
        std::printf("用法：test_chassis_steer_ladrc <场景>\n");
        return 2;
    }
    std::setvbuf(stdout, nullptr, _IONBF, 0);
    const char *scenario = argv[1];
    if (std::strcmp(scenario, "step") == 0)
    {
        step();
    }
    else if (std::strcmp(scenario, "wrap") == 0)
    {
        wrap_case();
    }
    else if (std::strcmp(scenario, "saturation") == 0)
    {
        saturation();
    }
    else if (std::strcmp(scenario, "disturbance") == 0)
    {
        disturbance();
    }
    else if (std::strcmp(scenario, "retune") == 0)
    {
        retune();
    }
    else if (std::strcmp(scenario, "switch") == 0)
    {
        switch_case();
    }
    else if (std::strcmp(scenario, "reenable") == 0)
    {
        reenable();
    }
    else if (std::strcmp(scenario, "reject") == 0)
    {
        reject();
    }
    else if (std::strcmp(scenario, "track") == 0)
    {
        track();
    }
    else
    {
        std::printf("未知场景 %s\n", scenario);
        return 2;
    }
    static_cast<void>(PI);
    return 0;
}
