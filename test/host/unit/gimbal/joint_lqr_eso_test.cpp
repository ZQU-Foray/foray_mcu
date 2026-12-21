// gimbal::JointLqrEso：接一个关节被控对象（J、黏性、库仑摩擦、常值负载、一拍力矩延迟、编码器与角速度量化），
// 按 FoldGimbal 的用法每拍 update() → 总限幅 → apply()。场景按参数分进程运行。
#include "gimbal/joint_lqr_eso.hpp"

#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>

namespace
{

using gimbal::JointLqrEso;

constexpr float DT{0.001F};
constexpr float ANGLE_STEP{6.28318530718F / 65536.0F};
constexpr float RATE_STEP{0.01F};

JointLqrEso::Parameters parameters(float bandwidth = 30.0F)
{
    return JointLqrEso::Parameters{
        bandwidth * bandwidth, 2.0F * bandwidth, 10.0F, 4.0F * bandwidth, 1.0F, 1.0F, 3.0F, 0.0F, 0.5F};
}

/** 一个关节：J·θ̈ = τ + 负载 − B·ω − 摩擦，0.1 ms 子步；力矩晚一拍生效。 */
struct Plant
{
    float inertia{0.02F};
    float viscous{0.01F};
    float coulomb{0.05F};
    float load{0.0F};
    float angle{0.0F};
    float rate{0.0F};
    float pending{0.0F};

    void step(float torque)
    {
        const float applied = pending;
        pending = torque;
        for (int k = 0; k < 10; ++k)
        {
            const float drive = applied + load - viscous * rate;
            if (std::fabs(rate) < 1.0e-3F && std::fabs(drive) <= coulomb)
            {
                rate = 0.0F;
                continue;
            }
            const float friction = rate > 0.0F || (rate == 0.0F && drive > 0.0F) ? coulomb : -coulomb;
            rate += 1.0e-4F * (drive - friction) / inertia;
            angle += 1.0e-4F * rate;
        }
    }

    JointLqrEso::Measurement measured() const
    {
        const float r = std::round(rate / RATE_STEP) * RATE_STEP;
        return JointLqrEso::Measurement{std::round(angle / ANGLE_STEP) * ANGLE_STEP, r, r};
    }
};

/** 控制律与对象连在一起，按 FoldGimbal 的顺序走一拍。 */
struct Loop
{
    JointLqrEso law{};
    Plant plant{};
    float model_inertia{0.02F}; // 交给 update() 的查表值
    float limit{3.0F};          // 总限幅
    float gravity{0.0F};        // 调用方加的前馈（不进控制律）
    float torque{0.0F};
    JointLqrEso::Output output{};

    explicit Loop(const JointLqrEso::Parameters &p = parameters())
    {
        assert(law.init(p));
    }

    void tick(float target, float rate = 0.0F)
    {
        output = law.update(plant.measured(), JointLqrEso::Reference{target, rate, 0.0F}, model_inertia, DT);
        const float total = std::fmax(-limit, std::fmin(limit, output.torque + gravity));
        law.apply(total - gravity);
        torque = total;
        plant.step(total);
    }

    /** 跑 n 拍定点，返回最大过冲。 */
    float hold(float target, int ticks)
    {
        float overshoot = 0.0F;
        for (int k = 0; k < ticks; ++k)
        {
            tick(target);
            overshoot = std::fmax(overshoot, plant.angle - target);
        }
        return overshoot;
    }
};

void step()
{
    Loop loop{};
    loop.hold(0.0F, 50);
    int rise = -1;
    float overshoot = 0.0F;
    for (int k = 0; k < 600; ++k)
    {
        loop.tick(0.2F);
        if (rise < 0 && loop.plant.angle >= 0.18F)
        {
            rise = k + 1;
        }
        overshoot = std::fmax(overshoot, loop.plant.angle - 0.2F);
    }
    const float residual = std::fabs(loop.plant.angle - 0.2F);
    std::printf("step: rise %d ms, overshoot %.4f, residual %.6f\n",
                rise,
                static_cast<double>(overshoot),
                static_cast<double>(residual));
    // 双重极点 ω_c = 30：90% 上升约 130 ms，加一拍延迟与摩擦
    assert(rise > 0 && rise <= 180);
    assert(overshoot <= 0.01F);
    assert(residual <= 10.0F * ANGLE_STEP);
}

/** 模型惯量偏一半、偏一倍（b₀ 偏两倍）：仍然收敛，超调有限。 */
void mismatch()
{
    for (const float scale : {0.5F, 2.0F})
    {
        Loop loop{};
        loop.model_inertia = 0.02F * scale;
        loop.hold(0.0F, 50);
        const float overshoot = loop.hold(0.2F, 1000);
        std::printf("mismatch ×%.1f: overshoot %.4f, error %.6f\n",
                    static_cast<double>(scale),
                    static_cast<double>(overshoot),
                    static_cast<double>(loop.plant.angle - 0.2F));
        assert(overshoot <= 0.05F);
        assert(std::fabs(loop.plant.angle - 0.2F) <= 10.0F * ANGLE_STEP);
    }
}

/** 常值负载（重力前馈的误差）：ESO 估出来补掉，诊断里的补偿力矩就是负载的相反数。 */
void disturbance()
{
    Loop loop{};
    loop.hold(0.0F, 100);
    loop.plant.load = 0.4F;
    const float peak = loop.hold(0.0F, 800);
    const float compensation = loop.output.diagnostics.compensation_newton_meter;
    std::printf("disturbance: peak %.4f, error %.6f, compensation %.3f\n",
                static_cast<double>(peak),
                static_cast<double>(loop.plant.angle),
                static_cast<double>(compensation));
    assert(peak <= 0.02F);
    assert(std::fabs(loop.plant.angle) <= 10.0F * ANGLE_STEP);
    assert(std::fabs(compensation + 0.4F) <= 0.05F + loop.plant.coulomb);
}

/** 顶在总限幅上：ESO 看到的是限幅后的力矩，扰动估计不会把被削掉的部分当成扰动。 */
void saturation()
{
    // ω_max 要和限幅下的减速能力相配（(0.3 − 0.05)/0.02 ≈ 12 rad/s²）：从 2 rad/s 停下约 0.17 rad
    JointLqrEso::Parameters p = parameters();
    p.maximum_rate = 2.0F;
    Loop loop{p};
    loop.limit = 0.3F;
    loop.hold(0.0F, 50);
    int saturated = 0;
    float worst = 0.0F;
    float overshoot = 0.0F;
    for (int k = 0; k < 2000; ++k)
    {
        loop.tick(1.0F);
        if (std::fabs(loop.torque) >= 0.299F)
        {
            ++saturated;
            worst = std::fmax(worst, std::fabs(loop.law.disturbance()));
        }
        overshoot = std::fmax(overshoot, loop.plant.angle - 1.0F);
    }
    std::printf("saturation: %d ms at limit, |f| up to %.1f, overshoot %.4f, error %.6f\n",
                saturated,
                static_cast<double>(worst),
                static_cast<double>(overshoot),
                static_cast<double>(loop.plant.angle - 1.0F));
    assert(saturated >= 50);
    // 摩擦与黏性折成加速度：(0.05 + 0.01·10)/0.02 ≈ 7.5 rad/s²；拿限幅前的力矩会到上百
    assert(worst <= 30.0F);
    assert(overshoot <= 0.05F);
    assert(std::fabs(loop.plant.angle - 1.0F) <= 10.0F * ANGLE_STEP);
}

/** 在线换参数：不清状态，换的那一拍力矩不跳；未 init 时 retune 失败、无效参数不改任何东西。 */
void retune()
{
    Loop loop{};
    loop.plant.load = 0.3F;
    loop.hold(0.5F, 800);
    const float before = loop.torque;
    assert(loop.law.retune(parameters(20.0F)));
    loop.tick(0.5F);
    const float jump = std::fabs(loop.torque - before);
    float drift = 0.0F;
    for (int k = 0; k < 300; ++k)
    {
        loop.tick(0.5F);
        drift = std::fmax(drift, std::fabs(loop.plant.angle - 0.5F));
    }
    std::printf("retune: jump %.4f, drift %.6f\n", static_cast<double>(jump), static_cast<double>(drift));
    assert(jump <= 0.02F);
    assert(drift <= 0.002F);

    JointLqrEso::Parameters bad = parameters();
    bad.observer_bandwidth = 2000.0F; // ω₀·h > 1
    assert(!loop.law.retune(bad));
    JointLqrEso fresh{};
    assert(!fresh.retune(parameters()));
}

/** 正弦跟踪、换向频繁：摩擦前馈按参考角速度给、不送进 ESO，误差比不加前馈小。 */
float track_rms(float friction)
{
    JointLqrEso::Parameters p = parameters();
    p.observer_bandwidth = 60.0F; // ESO 慢一些时摩擦前馈的作用才看得出来
    p.friction_newton_meter = friction;
    p.friction_speed = 0.2F;
    Loop loop{p};
    loop.plant.coulomb = 0.3F;
    float sum = 0.0F;
    int count = 0;
    for (int k = 0; k < 3000; ++k)
    {
        const float time = static_cast<float>(k) * DT;
        const float target = 0.3F * std::sin(6.28318530718F * time);
        const float rate = 0.3F * 6.28318530718F * std::cos(6.28318530718F * time);
        loop.tick(target, rate);
        if (k >= 1000)
        {
            const float error = loop.plant.angle - target;
            sum += error * error;
            ++count;
        }
    }
    return std::sqrt(sum / static_cast<float>(count));
}

void friction()
{
    const float without = track_rms(0.0F);
    const float with = track_rms(0.3F);
    std::printf("friction: RMS %.5f without, %.5f with\n", static_cast<double>(without), static_cast<double>(with));
    assert(with <= 0.8F * without);
}

/** 非有限输入输出 0、状态不动；参数检查。 */
void invalid()
{
    Loop loop{};
    loop.plant.load = 0.2F;
    loop.hold(0.1F, 500);
    const float nan = std::numeric_limits<float>::quiet_NaN();
    const float disturbance = loop.law.disturbance();
    JointLqrEso::Output output =
        loop.law.update(JointLqrEso::Measurement{nan, 0.0F, 0.0F}, JointLqrEso::Reference{0.1F, 0.0F, 0.0F}, 0.02F, DT);
    assert(output.torque == 0.0F && loop.law.disturbance() == disturbance);
    output = loop.law.update(loop.plant.measured(), JointLqrEso::Reference{0.1F, 0.0F, 0.0F}, 0.0F, DT);
    assert(output.torque == 0.0F && loop.law.disturbance() == disturbance);
    output = loop.law.update(loop.plant.measured(), JointLqrEso::Reference{nan, 0.0F, 0.0F}, 0.02F, DT);
    assert(output.torque == 0.0F && loop.law.disturbance() == disturbance);

    JointLqrEso law{};
    assert(law.update(loop.plant.measured(), JointLqrEso::Reference{}, 0.02F, DT).torque == 0.0F); // 未 init
    const auto rejected = [](void (*change)(JointLqrEso::Parameters &))
    {
        JointLqrEso::Parameters p = parameters();
        change(p);
        JointLqrEso candidate{};
        return !JointLqrEso::valid(p) && !candidate.init(p);
    };
    assert(rejected([](JointLqrEso::Parameters &p) { p.angle_gain = 0.0F; }));
    assert(rejected([](JointLqrEso::Parameters &p) { p.rate_gain = -1.0F; }));
    assert(rejected([](JointLqrEso::Parameters &p) { p.maximum_rate = 0.0F; }));
    assert(rejected([](JointLqrEso::Parameters &p) { p.observer_bandwidth = 1500.0F; }));
    assert(rejected([](JointLqrEso::Parameters &p) { p.inertia_scale = 0.0F; }));
    assert(rejected([](JointLqrEso::Parameters &p) { p.compensation_gain = 1.2F; }));
    assert(rejected([](JointLqrEso::Parameters &p) { p.compensation_limit = -0.1F; }));
    assert(rejected([](JointLqrEso::Parameters &p) { p.friction_newton_meter = -0.1F; }));
    assert(rejected([](JointLqrEso::Parameters &p) { p.friction_speed = 0.0F; }));
    assert(rejected([](JointLqrEso::Parameters &p) { p.angle_gain = std::numeric_limits<float>::infinity(); }));
}

/** 复位后第一拍用测量初始化：带着负载停住后复位，下一拍不带旧扰动。 */
void reset()
{
    Loop loop{};
    loop.plant.load = 0.4F;
    loop.hold(0.0F, 800);
    assert(std::fabs(loop.law.disturbance()) > 5.0F);
    loop.law.reset();
    loop.plant.load = 0.0F;
    loop.tick(loop.plant.angle);
    std::printf(
        "reset: torque %.4f, f %.3f\n", static_cast<double>(loop.torque), static_cast<double>(loop.law.disturbance()));
    assert(std::fabs(loop.law.disturbance()) <= 1.0e-6F);
    assert(std::fabs(loop.torque) <= 0.05F);
}

} // namespace

int main(int argc, char **argv)
{
    std::setvbuf(stdout, nullptr, _IONBF, 0);
    if (argc < 2)
    {
        std::printf("用法：test_joint_lqr_eso <场景>\n");
        return 2;
    }
    const char *scenario = argv[1];
    struct Case
    {
        const char *name;
        void (*run)();
    };
    constexpr Case CASES[]{{"step", step},
                           {"mismatch", mismatch},
                           {"disturbance", disturbance},
                           {"saturation", saturation},
                           {"retune", retune},
                           {"friction", friction},
                           {"invalid", invalid},
                           {"reset", reset}};
    for (const Case &item : CASES)
    {
        if (std::strcmp(scenario, item.name) == 0)
        {
            item.run();
            return 0;
        }
    }
    std::printf("未知场景 %s\n", scenario);
    return 2;
}
