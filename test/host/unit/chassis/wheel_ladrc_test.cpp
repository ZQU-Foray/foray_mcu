// 轮的"力矩前馈 + 一阶 LADRC"：8 个关节由测试经 JointLink 扮演驱动。轮接一个按架空辨识搭的被控对象
// （轮侧 J、黏性、库仑与静摩擦、两拍力矩延迟、M3508 转子 1 rpm 折到轮侧的转速量化）；舵接简化的二阶对象，
// 只在整车模式里要它们对上位。手动场景的轮走 SPEED、舵在 0 位 POSITION。
// 场景按参数分进程运行：step、landed、load、feedforward、correction、saturation、switch、position、reject、vehicle。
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
constexpr std::size_t WHEELS{Chassis::WHEEL_COUNT};
constexpr hal::os::Microseconds DT_US{1000U};
constexpr float TWO_PI{6.28318530718F};
constexpr float WHEEL_RATIO{268.0F / 17.0F};
constexpr float RATE_STEP{TWO_PI / 60.0F / WHEEL_RATIO}; // 转子 1 rpm 折到轮侧
constexpr float ANGLE_STEP{TWO_PI / 8192.0F / WHEEL_RATIO};
constexpr float AIR_INERTIA{0.0032F};    // 架空辨识的轮侧 J
constexpr float LANDED_INERTIA{0.0197F}; // 加上 (m/4)·r²，m 21.76 kg、r 0.055 m
constexpr float VISCOUS{0.2F};
constexpr float COULOMB{0.137F};

/** 一个轮：ω̇ = (τ − B·ω − 摩擦 + 负载)/J，0.1 ms 子步积分；力矩晚两拍生效。 */
struct WheelPlant
{
    float inertia{AIR_INERTIA};
    float viscous{VISCOUS};
    float coulomb{COULOMB};
    float load{0.0F};
    float angle{0.0F};
    float rate{0.0F};
    std::array<float, 2> pending{};

    void step(float command)
    {
        const float applied = pending[0];
        pending[0] = pending[1];
        pending[1] = command;
        constexpr int SUBSTEPS{10};
        const float h = 1.0e-3F / static_cast<float>(SUBSTEPS);
        for (int k = 0; k < SUBSTEPS; ++k)
        {
            const float drive = applied + load - viscous * rate;
            if (std::fabs(rate) < 1.0e-3F && std::fabs(drive) <= coulomb)
            {
                rate = 0.0F;
                continue;
            }
            const float friction = rate > 0.0F || (rate == 0.0F && drive > 0.0F) ? coulomb : -coulomb;
            rate += h * (drive - friction) / inertia;
            angle += h * rate;
        }
    }

    float measured_angle() const
    {
        return std::round(angle / ANGLE_STEP) * ANGLE_STEP;
    }

    float measured_rate() const
    {
        return std::round(rate / RATE_STEP) * RATE_STEP;
    }
};

/** 舵：理想的二阶对象（J 0.001、黏性 0.015、无库仑），整车模式里只要能对上位。 */
struct SteerPlant
{
    float angle{0.0F};
    float rate{0.0F};

    void step(float torque)
    {
        constexpr int SUBSTEPS{10};
        const float h = 1.0e-3F / static_cast<float>(SUBSTEPS);
        for (int k = 0; k < SUBSTEPS; ++k)
        {
            rate += h * (torque - 0.015F * rate) / 0.001F;
            angle += h * rate;
        }
    }
};

chassis::WheelLadrc profile_ladrc()
{
    // 与 profile 的初值相同（架空 b₀，S2 的修正量下限取速度环输出上限）
    return {static_cast<std::uint32_t>(chassis::WheelLaw::LADRC),
            310.0F,
            200.0F,
            20.0F,
            1.0F,
            2.46F,
            0.3F,
            0.0F,
            0.0F,
            0.5F};
}

Chassis::Parameters parameters()
{
    Chassis::Parameters value{};
    for (std::size_t index = 0U; index < WHEELS; ++index)
    {
        // 与 profile 相同的速度 PI，给切换场景用
        value.tunable.speed[index] = {0.5F, 2.5F, 0.0F, 0.3F, 2.46F};
        value.tunable.position[index] = {8.0F, 0.0F, 0.5F, 0.0F, 10.0F};
        value.maximum_torque_newton_meter[index] = 3.69F;
        value.tunable.wheel[index] = profile_ladrc();
    }
    for (std::size_t index = WHEELS; index < JOINT_COUNT; ++index)
    {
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
        0.055F,
        1.5F, // 不超过轮半径 × 关节最大转速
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

/** 底盘、8 个关节与对象。判据看 0 号轮。 */
struct Rig
{
    std::array<Joint, JOINT_COUNT> joints{};
    Chassis chassis{};
    std::array<WheelPlant, WHEELS> wheels{};
    std::array<SteerPlant, Chassis::STEER_COUNT> steers{};
    std::array<Chassis::CaptureSample, 4> capture{};
    WheelPlant &plant{wheels[0]};
    Chassis::Command command{};
    float torque{0.0F}; // 这一拍下发给 0 号轮的力矩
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
            binding.position_absolute = index >= WHEELS;
            assert(JointLink::bind(joints[index], binding));
            JointLink::set_available(joints[index], true);
            if (index < WHEELS)
            {
                config.wheels[index] = &joints[index];
            }
            else
            {
                config.steers[index - WHEELS] = &joints[index];
            }
        }
        config.parameters = value;
        config.capture_buffer = capture.data();
        config.capture_capacity = capture.size();
        assert(chassis.init(config));
        command.enable = 1U;
        for (std::size_t index = 0U; index < JOINT_COUNT; ++index)
        {
            command.mode[index] =
                static_cast<std::uint32_t>(index < WHEELS ? chassis::Mode::SPEED : chassis::Mode::POSITION);
        }
    }

    void target(float rate)
    {
        for (std::size_t index = 0U; index < WHEELS; ++index)
        {
            command.target[index] = rate;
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
            float angle = 0.0F;
            float rate = 0.0F;
            if (index < WHEELS)
            {
                angle = wheels[index].measured_angle();
                rate = wheels[index].measured_rate();
            }
            else
            {
                angle = steers[index - WHEELS].angle;
                rate = steers[index - WHEELS].rate;
            }
            JointLink::publish(joint, device::MotorFeedback{angle, rate, 0.0F, 25.0F, now});
        }
        chassis.step(now);
        for (std::size_t index = 0U; index < JOINT_COUNT; ++index)
        {
            const float command_torque = JointLink::command(joints[index], now).torque_newton_meter;
            if (index < WHEELS)
            {
                wheels[index].step(command_torque);
            }
            else
            {
                steers[index - WHEELS].step(command_torque);
            }
        }
        torque = JointLink::command(joints[0], now).torque_newton_meter;
    }

    float disturbance() const
    {
        return chassis.report().axes[0].disturbance;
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

struct Response
{
    int rise{-1};          // 到 90% 的拍数
    float overshoot{0.0F}; // 超过目标最多多少（rad/s）
    float error{0.0F};     // 最后 100 拍的平均误差（rad/s）
};

/** 从当前状态把目标改为 goal，跑 ticks 拍。 */
Response respond(Rig &rig, float goal, int ticks)
{
    const float start = rig.plant.rate;
    rig.target(goal);
    Response response{};
    float sum = 0.0F;
    for (int k = 0; k < ticks; ++k)
    {
        rig.tick();
        const float progress = (rig.plant.rate - start) / (goal - start);
        if (response.rise < 0 && progress >= 0.9F)
        {
            response.rise = k + 1;
        }
        response.overshoot = std::fmax(response.overshoot, (rig.plant.rate - goal) * (goal > start ? 1.0F : -1.0F));
        if (k >= ticks - 100)
        {
            sum += rig.plant.rate - goal;
        }
    }
    response.error = sum / 100.0F;
    return response;
}

/** 架空、按 profile 初值：0 → 5 rad/s 的上升、超调与稳态误差。 */
void step()
{
    Rig rig{};
    rig.tick();
    const Response response = respond(rig, 5.0F, 600);
    std::printf("step: rise %d ms, overshoot %.4f, error %.5f rad/s, torque %.3f, f %.1f\n",
                response.rise,
                static_cast<double>(response.overshoot),
                static_cast<double>(response.error),
                static_cast<double>(rig.torque),
                static_cast<double>(rig.disturbance()));
    // 一阶闭环 ω_c = 20：90% 约 115 ms；架空对象自带的黏性（B·b₀ ≈ 62）让 ESO 慢一些，宿主仿真约 200 ms。
    // ω₀ 取 100 时多出一个约 8 rad/s 的慢极点：上升约 290 ms，0.6 s 后还差 0.06 rad/s
    assert(response.rise > 0 && response.rise <= 250);
    assert(response.overshoot <= 0.25F);
    assert(std::fabs(response.error) <= 0.02F);
    // 匀速时扰动估计扛着摩擦：f ≈ −b₀·(B·ω + Fc)
    const float expected = -310.0F * (VISCOUS * 5.0F + COULOMB);
    assert(std::fabs(rig.disturbance() - expected) <= 0.2F * std::fabs(expected));
}

/** 落地（J 大 6 倍）：架空的 b₀ 偏软但不失稳；按落地 J 取 b₀ 时快回来。 */
void landed()
{
    Response soft{};
    {
        Rig rig{};
        for (WheelPlant &model : rig.wheels)
        {
            model.inertia = LANDED_INERTIA;
        }
        rig.tick();
        soft = respond(rig, 5.0F, 1500);
    }
    Chassis::Parameters value = parameters();
    for (chassis::WheelLadrc &wheel : value.tunable.wheel)
    {
        wheel.input_gain = 1.0F / LANDED_INERTIA;
    }
    Rig rig{value};
    for (WheelPlant &model : rig.wheels)
    {
        model.inertia = LANDED_INERTIA;
    }
    rig.tick();
    const Response matched = respond(rig, 5.0F, 1500);
    std::printf("landed: b0 310 rise %d ms overshoot %.4f error %.5f; b0 51 rise %d ms overshoot %.4f error %.5f\n",
                soft.rise,
                static_cast<double>(soft.overshoot),
                static_cast<double>(soft.error),
                matched.rise,
                static_cast<double>(matched.overshoot),
                static_cast<double>(matched.error));
    assert(soft.rise > 0 && soft.overshoot <= 0.5F && std::fabs(soft.error) <= 0.02F);
    assert(matched.rise > 0 && matched.rise <= 200 && matched.overshoot <= 0.25F && std::fabs(matched.error) <= 0.02F);
}

/** 匀速时加 0.5 N·m 的反向负载（被推、上坡）：掉速有限，ESO 估出来补掉。 */
void load()
{
    Rig rig{};
    rig.tick();
    (void)respond(rig, 5.0F, 600);
    for (WheelPlant &model : rig.wheels)
    {
        model.load = -0.5F;
    }
    float dip = 0.0F;
    float sum = 0.0F;
    for (int k = 0; k < 600; ++k)
    {
        rig.tick();
        dip = std::fmax(dip, 5.0F - rig.plant.rate);
        if (k >= 500)
        {
            sum += rig.plant.rate - 5.0F;
        }
    }
    std::printf("load: dip %.4f rad/s, error %.5f, torque %.3f\n",
                static_cast<double>(dip),
                static_cast<double>(sum / 100.0F),
                static_cast<double>(rig.torque));
    // 架空时 0.5 N·m 让轮以 0.5/J ≈ 156 rad/s² 减速，ESO 约 1/ω₀ = 5 ms 加两拍延迟才补上：掉 0.9 左右是下限。
    // 落地后 J 大 6 倍，掉速也小 6 倍
    assert(dip <= 1.2F);
    assert(std::fabs(sum / 100.0F) <= 0.02F);
}

/**
 * 前馈与真实摩擦相同：匀速不留稳态误差（前馈若送进 ESO，会留下 b₀·τ_ff/ω_c 的误差），
 * 正弦参考的跟踪误差比不加前馈小。返回正弦段的误差 RMS。
 */
float sine_rms(float viscous, float friction, float *steady)
{
    Chassis::Parameters value = parameters();
    for (chassis::WheelLadrc &wheel : value.tunable.wheel)
    {
        wheel.viscous_newton_meter_second = viscous;
        wheel.friction_newton_meter = friction;
        wheel.friction_speed = 0.2F;
    }
    Rig rig{value};
    rig.tick();
    *steady = respond(rig, 5.0F, 600).error;
    float sum = 0.0F;
    int count = 0;
    for (int k = 0; k < 3000; ++k)
    {
        const float reference = 6.0F * std::sin(TWO_PI * 2.0F * static_cast<float>(k) * 1.0e-3F);
        rig.command.target[0] = reference;
        ++rig.command.sequence;
        rig.chassis.request_command(rig.command);
        rig.tick();
        if (k >= 1000)
        {
            const float error = rig.plant.rate - reference;
            sum += error * error;
            ++count;
        }
    }
    return std::sqrt(sum / static_cast<float>(count));
}

void feedforward()
{
    float steady_without = 0.0F;
    float steady_with = 0.0F;
    const float without = sine_rms(0.0F, 0.0F, &steady_without);
    const float with = sine_rms(VISCOUS, COULOMB, &steady_with);
    std::printf("feedforward: steady error %.5f / %.5f rad/s, sine RMS %.4f without, %.4f with\n",
                static_cast<double>(steady_without),
                static_cast<double>(steady_with),
                static_cast<double>(without),
                static_cast<double>(with));
    assert(std::fabs(steady_with) <= 0.02F);
    assert(with <= 0.8F * without);
}

/** 修正量限幅：没有前馈时 |τ| ≤ c₀；有前馈时 |τ − τ_ff| ≤ max(c₀, k·|τ_ff|)。 */
void correction()
{
    Chassis::Parameters value = parameters();
    for (chassis::WheelLadrc &wheel : value.tunable.wheel)
    {
        wheel.correction_floor = 0.1F;
    }
    {
        Rig rig{value};
        rig.tick();
        rig.target(5.0F);
        float peak = 0.0F;
        for (int k = 0; k < 300; ++k)
        {
            rig.tick();
            peak = std::fmax(peak, std::fabs(rig.torque));
        }
        std::printf("correction: no feedforward, peak torque %.4f\n", static_cast<double>(peak));
        assert(peak <= 0.1F + 1.0e-5F);
        assert(peak >= 0.099F);
    }
    for (chassis::WheelLadrc &wheel : value.tunable.wheel)
    {
        wheel.viscous_newton_meter_second = VISCOUS;
    }
    Rig rig{value};
    rig.tick();
    rig.target(5.0F);
    const float feedforward = VISCOUS * 5.0F;
    float worst = 0.0F;
    for (int k = 0; k < 300; ++k)
    {
        rig.tick();
        worst = std::fmax(worst, std::fabs(rig.torque - feedforward));
    }
    std::printf("correction: feedforward %.3f, worst |tau - ff| %.4f\n",
                static_cast<double>(feedforward),
                static_cast<double>(worst));
    assert(worst <= 0.3F * feedforward + 1.0e-5F);
    assert(worst >= 0.29F * feedforward);
}

/** 顶上限（速度环输出上限压到 0.6，关节上限仍是 3.69）：输出不超；ESO 拿钳位后的力矩，f̂ 不跑飞，退出后快回来。 */
void saturation()
{
    Chassis::Parameters value = parameters();
    for (std::size_t index = 0U; index < WHEELS; ++index)
    {
        value.tunable.speed[index].output_limit = 0.6F;
    }
    Rig rig{value};
    rig.tick();
    rig.target(20.0F); // 稳态要 4.1 N·m，到不了
    float peak = 0.0F;
    float worst = 0.0F;
    for (int k = 0; k < 600; ++k)
    {
        rig.tick();
        peak = std::fmax(peak, std::fabs(rig.torque));
        worst = std::fmax(worst, std::fabs(rig.disturbance()));
    }
    const float stuck = rig.plant.rate;
    const Response response = respond(rig, 1.0F, 600);
    std::printf("saturation: peak %.4f, |f| up to %.0f, stuck at %.3f rad/s; back to 1: overshoot %.4f, error %.5f\n",
                static_cast<double>(peak),
                static_cast<double>(worst),
                static_cast<double>(stuck),
                static_cast<double>(response.overshoot),
                static_cast<double>(response.error));
    assert(peak <= 0.6F + 1.0e-5F);
    // 真实的 f ≈ −b₀·(B·ω + Fc) ≈ −186；拿钳位前的力矩时 ESO 把削掉的那部分当成扰动，到 −900 左右
    assert(worst <= 400.0F);
    assert(response.overshoot <= 0.2F);
    assert(std::fabs(response.error) <= 0.02F);
}

/** PID ↔ LADRC 来回切：切到 PID 扰动为 0；在 PID 下换了转速再切回，ESO 从测量开始、很快回来。 */
void switch_case()
{
    Chassis::Parameters value = parameters();
    for (chassis::WheelLadrc &wheel : value.tunable.wheel)
    {
        wheel.law = static_cast<std::uint32_t>(chassis::WheelLaw::PID);
    }
    Rig rig{value};
    rig.tick();
    (void)respond(rig, 3.0F, 600);
    assert(rig.disturbance() == 0.0F);

    Chassis::Tunable tunable = rig.tunable();
    tunable.wheel[0].law = static_cast<std::uint32_t>(chassis::WheelLaw::LADRC);
    assert(rig.apply(tunable));
    assert(rig.disturbance() == 0.0F); // 切换那一拍 ESO 用测量初始化
    const Response ladrc = respond(rig, 3.0F, 800);
    assert(rig.disturbance() != 0.0F);

    tunable.wheel[0].law = static_cast<std::uint32_t>(chassis::WheelLaw::PID);
    assert(rig.apply(tunable));
    assert(rig.disturbance() == 0.0F);
    (void)respond(rig, -2.0F, 800);

    tunable.wheel[0].law = static_cast<std::uint32_t>(chassis::WheelLaw::LADRC);
    assert(rig.apply(tunable));
    assert(rig.disturbance() == 0.0F);
    float worst = 0.0F;
    float sum = 0.0F;
    for (int k = 0; k < 800; ++k)
    {
        rig.tick();
        worst = std::fmax(worst, std::fabs(rig.plant.rate + 2.0F));
        if (k >= 700)
        {
            sum += rig.plant.rate + 2.0F;
        }
    }
    std::printf("switch: LADRC error %.5f; back from PID at -2: worst %.4f, error %.5f\n",
                static_cast<double>(ladrc.error),
                static_cast<double>(worst),
                static_cast<double>(sum / 100.0F));
    assert(std::fabs(ladrc.error) <= 0.02F);
    // 切回那一拍扰动从 0 开始（约定：ESO 用测量初始化），维持 2 rad/s 要的约 0.54 N·m 先掉下来，
    // ESO 约 1/ω₀ 内补回：架空时掉 1.2 左右，落地后小 6 倍
    assert(worst <= 1.5F);
    assert(std::fabs(sum / 100.0F) <= 0.02F);
}

/** 轮的位置模式（调试用）：外环位置 PID，内环换成 LADRC，停到目标附近。 */
void position()
{
    Rig rig{};
    for (std::size_t index = 0U; index < WHEELS; ++index)
    {
        rig.command.mode[index] = static_cast<std::uint32_t>(chassis::Mode::POSITION);
        rig.command.target[index] = 3.0F;
    }
    ++rig.command.sequence;
    rig.chassis.request_command(rig.command);
    for (int k = 0; k < 2000; ++k)
    {
        rig.tick();
    }
    std::printf(
        "position: angle %.4f, f %.1f\n", static_cast<double>(rig.plant.angle), static_cast<double>(rig.disturbance()));
    assert(std::fabs(rig.plant.angle - 3.0F) <= 0.02F);
    assert(rig.disturbance() != 0.0F);
}

/** law 超范围、用 LADRC 的轮参数无效：整块拒绝；用 PID 的轮不看 LADRC 参数。 */
void reject()
{
    Rig rig{};
    rig.tick();
    const Chassis::Tunable good = rig.tunable();
    const auto rejects = [&rig, &good](auto change)
    {
        Chassis::Tunable bad = good;
        change(bad.wheel[1]);
        return !rig.apply(bad);
    };
    assert(rejects([](chassis::WheelLadrc &w) { w.law = 2U; }));
    assert(rejects([](chassis::WheelLadrc &w) { w.observer_bandwidth = 2000.0F; })); // ω₀·dt > 1
    assert(rejects([](chassis::WheelLadrc &w) { w.input_gain = 0.0F; }));
    assert(rejects([](chassis::WheelLadrc &w) { w.control_bandwidth = 0.0F; }));
    assert(rejects([](chassis::WheelLadrc &w) { w.compensation_gain = 1.5F; }));
    assert(rejects([](chassis::WheelLadrc &w) { w.correction_floor = 4.0F; })); // 超过关节上限
    assert(rejects([](chassis::WheelLadrc &w) { w.correction_ratio = -0.1F; }));
    assert(rejects([](chassis::WheelLadrc &w) { w.viscous_newton_meter_second = -0.1F; }));
    assert(rejects([](chassis::WheelLadrc &w) { w.friction_newton_meter = 4.0F; }));
    assert(rejects([](chassis::WheelLadrc &w) { w.friction_speed = 0.0F; }));
    assert(rejects([](chassis::WheelLadrc &w) { w.input_gain = std::nanf(""); }));
    Chassis::Tunable pid = good;
    pid.wheel[1] = chassis::WheelLadrc{};
    assert(rig.apply(pid));
    assert(rig.chassis.report().axes[1].disturbance == 0.0F);
}

/** 整车模式：对位时轮不出力、扰动为 0；进 RUN 后轮走 LADRC、车速跟上，录制里有轮的 f̂。 */
void vehicle()
{
    topic::Publisher<topics::command::Chassis> publisher = topics::command::chassis.claim_publisher();
    assert(publisher);
    Chassis::Parameters value = parameters();
    value.tunable.vehicle.enabled = 1U;
    Rig rig{value};
    for (SteerPlant &steer : rig.steers)
    {
        steer.angle = 0.5F; // 舵不在位，要先对位
    }
    rig.command.enable = 0U;
    ++rig.command.sequence;
    rig.chassis.request_command(rig.command);
    bool aligned = false;
    int run_ticks = 0;
    float sum = 0.0F;
    for (int k = 0; k < 1500; ++k)
    {
        publisher.publish(topics::command::Chassis{
            topics::command::ChassisMode::FREE, 0.3F, 0.0F, 0.0F, 0.0F, 0.0F, rig.now + DT_US});
        rig.tick();
        const Chassis::Report &report = rig.chassis.report();
        if (report.phase == chassis::Phase::ALIGN)
        {
            assert(!aligned);
            for (std::size_t index = 0U; index < WHEELS; ++index)
            {
                assert(report.axes[index].output_newton_meter == 0.0F);
                assert(report.axes[index].disturbance == 0.0F);
            }
        }
        if (report.phase == chassis::Phase::RUN)
        {
            aligned = true;
            ++run_ticks;
            if (run_ticks > 1000)
            {
                sum += rig.plant.rate - report.axes[0].target;
            }
        }
    }
    std::printf("vehicle: RUN %d ticks, wheel target %.3f, error %.5f, f %.1f\n",
                run_ticks,
                static_cast<double>(rig.chassis.report().axes[0].target),
                static_cast<double>(sum / static_cast<float>(run_ticks - 1000)),
                static_cast<double>(rig.disturbance()));
    assert(aligned && run_ticks > 1100);
    assert(rig.chassis.report().axes[0].target > 5.0F); // 0.3 m/s ÷ 0.055 m
    assert(std::fabs(sum / static_cast<float>(run_ticks - 1000)) <= 0.02F);
    assert(rig.disturbance() != 0.0F);

    // 录一条：轮与舵的 f̂ 与报告相同
    rig.chassis.capture().request(1U, 1U);
    publisher.publish(
        topics::command::Chassis{topics::command::ChassisMode::FREE, 0.3F, 0.0F, 0.0F, 0.0F, 0.0F, rig.now + DT_US});
    rig.tick();
    assert(rig.chassis.capture().control().count == 1U);
    for (std::size_t index = 0U; index < WHEELS; ++index)
    {
        assert(rig.capture[0].wheel_disturbance[index] == rig.chassis.report().axes[index].disturbance);
        assert(rig.capture[0].wheel_disturbance[index] != 0.0F);
        assert(rig.capture[0].steer_disturbance[index] == rig.chassis.report().axes[WHEELS + index].disturbance);
    }
}

} // namespace

int main(int argc, char **argv)
{
    if (argc < 2)
    {
        std::printf("用法：test_chassis_wheel_ladrc <场景>\n");
        return 2;
    }
    std::setvbuf(stdout, nullptr, _IONBF, 0);
    const char *scenario = argv[1];
    if (std::strcmp(scenario, "step") == 0)
    {
        step();
    }
    else if (std::strcmp(scenario, "landed") == 0)
    {
        landed();
    }
    else if (std::strcmp(scenario, "load") == 0)
    {
        load();
    }
    else if (std::strcmp(scenario, "feedforward") == 0)
    {
        feedforward();
    }
    else if (std::strcmp(scenario, "correction") == 0)
    {
        correction();
    }
    else if (std::strcmp(scenario, "saturation") == 0)
    {
        saturation();
    }
    else if (std::strcmp(scenario, "switch") == 0)
    {
        switch_case();
    }
    else if (std::strcmp(scenario, "position") == 0)
    {
        position();
    }
    else if (std::strcmp(scenario, "reject") == 0)
    {
        reject();
    }
    else if (std::strcmp(scenario, "vehicle") == 0)
    {
        vehicle();
    }
    else
    {
        std::printf("未知场景 %s\n", scenario);
        return 2;
    }
    return 0;
}
