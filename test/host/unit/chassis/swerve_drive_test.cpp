// chassis::SwerveDrive：云台系指令 → 钳位、加速度斜坡、按 θ 转到车体系、舵轮逆解；轮速里程计。
// 纯计算，不碰关节与 topic 实例。
#include "chassis/swerve_drive.hpp"
#include "lib/kinematics/swerve.hpp"
#include "topics/command.hpp"

#include <array>
#include <cassert>
#include <cmath>
#include <cstddef>
#include <limits>

namespace
{

using Drive = chassis::SwerveDrive;
using topics::command::ChassisMode;

constexpr float PI{3.14159265359F};
constexpr float TWO_PI{6.28318530718F};
constexpr std::size_t MODULE_COUNT{Drive::MODULE_COUNT};

// 测试用的整车参数：模块 ±0.2 m、轮半径 0.06、单轮上限 1.75、平移上限 2、角速度上限 8
Drive::Parameters parameters()
{
    return Drive::Parameters{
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

bool near(float actual, float expected, float tolerance = 1.0e-4F)
{
    return std::fabs(actual - expected) <= tolerance;
}

Drive::Input input(
    ChassisMode mode, float vx, float vy, float wz, float yaw = 0.0F, float rate = 0.0F, hal::os::Microseconds age = 0U)
{
    Drive::Input value{};
    value.mode = mode;
    value.vx = vx;
    value.vy = vy;
    value.wz = wz;
    value.yaw_joint_rad = yaw;
    value.yaw_joint_rate = rate;
    value.age_us = age;
    return value;
}

std::array<float, MODULE_COUNT> steer_of(const std::array<kinematics::ModuleState, MODULE_COUNT> &modules)
{
    std::array<float, MODULE_COUNT> steer{};
    for (std::size_t index = 0U; index < MODULE_COUNT; ++index)
    {
        steer[index] = modules[index].steer_rad;
    }
    return steer;
}

constexpr std::array<float, MODULE_COUNT> ZERO_STEER{0.0F, 0.0F, 0.0F, 0.0F};

void test_chassis_frame()
{
    Drive drive;
    assert(drive.init(parameters()));
    Drive::Output output{};
    assert(drive.update(input(ChassisMode::FREE, 1.0F, 0.0F, 0.0F, PI / 3.0F), ZERO_STEER, true, 0.001F, output));
    assert(near(output.target.vx, 0.5F) && near(output.target.vy, 0.866025F) && near(output.target.wz, 0.0F));
    assert(near(output.command.vx, output.target.vx) && near(output.command.vy, output.target.vy));
    for (const kinematics::ModuleState &module : output.modules)
    {
        assert(near(module.steer_rad, PI / 3.0F));
    }
}

void test_reverse()
{
    Drive drive;
    assert(drive.init(parameters()));
    Drive::Output output{};
    assert(drive.update(input(ChassisMode::FREE, 1.0F, 0.0F, 0.0F, PI), ZERO_STEER, true, 0.001F, output));
    assert(near(output.target.vx, -1.0F) && near(output.target.vy, 0.0F));

    // 舵参考 0：差 180° 时翻转换向，舵目标仍是 0、轮速取反；斜坡走满
    for (std::size_t cycle = 0U; cycle < 500U; ++cycle)
    {
        assert(drive.update(input(ChassisMode::FREE, 1.0F, 0.0F, 0.0F, PI), ZERO_STEER, false, 0.001F, output));
    }
    for (std::size_t index = 0U; index < MODULE_COUNT; ++index)
    {
        assert(near(output.modules[index].steer_rad, 0.0F));
        assert(near(output.modules[index].wheel_speed_mps, -1.0F));
    }
}

void test_extrapolation()
{
    Drive drive;
    assert(drive.init(parameters()));
    Drive::Output output{};
    assert(
        drive.update(input(ChassisMode::FREE, 0.0F, 0.0F, 0.0F, 0.1F, 2.0F, 5000U), ZERO_STEER, true, 0.001F, output));
    assert(near(output.yaw_joint_rad, 0.11F));

    // 只推 extrapolation_limit_us（10 ms）：50 ms 的年龄也只推 10 ms
    assert(
        drive.update(input(ChassisMode::FREE, 0.0F, 0.0F, 0.0F, 0.1F, 2.0F, 50000U), ZERO_STEER, true, 0.001F, output));
    assert(near(output.yaw_joint_rad, 0.12F));

    assert(drive.update(input(ChassisMode::FREE, 0.0F, 0.0F, 0.0F, 0.1F, 2.0F, 0U), ZERO_STEER, true, 0.001F, output));
    assert(near(output.yaw_joint_rad, 0.1F));
}

void test_extrapolation_wrap()
{
    Drive drive;
    assert(drive.init(parameters()));
    Drive::Output output{};
    assert(drive.update(
        input(ChassisMode::FREE, 0.0F, 0.0F, 0.0F, 3.1F, 10.0F, 10000U), ZERO_STEER, true, 0.001F, output));
    assert(near(output.yaw_joint_rad, 3.2F - TWO_PI));
}

void test_follow()
{
    Drive drive;
    assert(drive.init(parameters()));
    Drive::Output output{};
    // wz = kp·θ + kd·θ̇；输入里的 wz 被忽略
    assert(drive.update(input(ChassisMode::FOLLOW, 0.0F, 0.0F, 5.0F, 0.2F, 0.0F), ZERO_STEER, true, 0.001F, output));
    assert(near(output.target.wz, 1.2F));
    assert(drive.update(input(ChassisMode::FOLLOW, 0.0F, 0.0F, 5.0F, 0.2F, 1.0F), ZERO_STEER, true, 0.001F, output));
    assert(near(output.target.wz, 1.5F));
    assert(drive.update(input(ChassisMode::FOLLOW, 0.0F, 0.0F, 5.0F, 2.0F, 0.0F), ZERO_STEER, true, 0.001F, output));
    assert(near(output.target.wz, 8.0F));
}

void test_spin_free()
{
    Drive drive;
    assert(drive.init(parameters()));
    Drive::Output output{};
    assert(drive.update(input(ChassisMode::SPIN, 0.0F, 0.0F, 5.0F), ZERO_STEER, true, 0.001F, output));
    assert(near(output.target.wz, 5.0F));
    assert(drive.update(input(ChassisMode::FREE, 0.0F, 0.0F, -3.0F), ZERO_STEER, true, 0.001F, output));
    assert(near(output.target.wz, -3.0F));
    assert(drive.update(input(ChassisMode::SPIN, 0.0F, 0.0F, 10.0F), ZERO_STEER, true, 0.001F, output));
    assert(near(output.target.wz, 8.0F));
}

void test_translation_clamp()
{
    Drive drive;
    assert(drive.init(parameters()));
    Drive::Output output{};
    assert(drive.update(input(ChassisMode::FREE, 3.0F, 4.0F, 0.0F), ZERO_STEER, true, 0.001F, output));
    assert(near(output.target.vx, 1.2F) && near(output.target.vy, 1.6F));
}

void test_translation_ramp()
{
    Drive drive;
    assert(drive.init(parameters()));
    Drive::Output output{};
    // 加速度 3 m/s²、dt 1 ms：每拍 0.003
    assert(drive.update(input(ChassisMode::FREE, 1.0F, 0.0F, 0.0F), ZERO_STEER, false, 0.001F, output));
    assert(near(output.command.vx, 0.003F, 1.0e-6F));
    for (int cycle = 1; cycle < 100; ++cycle)
    {
        assert(drive.update(input(ChassisMode::FREE, 1.0F, 0.0F, 0.0F), ZERO_STEER, false, 0.001F, output));
    }
    assert(near(output.command.vx, 0.3F));

    // 目标 (1, 1)：沿对角线走，两轴相等、合速度每拍 0.003
    drive.reset();
    for (int cycle = 0; cycle < 10; ++cycle)
    {
        assert(drive.update(input(ChassisMode::FREE, 1.0F, 1.0F, 0.0F), ZERO_STEER, false, 0.001F, output));
    }
    assert(near(output.command.vx, output.command.vy, 1.0e-6F));
    assert(near(std::hypot(output.command.vx, output.command.vy), 0.03F, 1.0e-5F));
}

void test_ramp_in_gimbal_frame()
{
    // 斜坡加在云台系：目标不随 θ 转，转到车体系是斜坡之后的事
    Drive drive;
    assert(drive.init(parameters()));
    Drive::Output output{};
    for (int cycle = 1; cycle <= 100; ++cycle)
    {
        assert(drive.update(input(ChassisMode::FREE, 1.0F, 0.0F, 0.0F, 0.01F * static_cast<float>(cycle)),
                            ZERO_STEER,
                            false,
                            0.001F,
                            output));
    }
    assert(near(output.command.vx, 0.3F * std::cos(1.0F), 1.0e-3F));
    assert(near(output.command.vy, 0.3F * std::sin(1.0F), 1.0e-3F));
}

void test_angular_ramp()
{
    Drive drive;
    assert(drive.init(parameters()));
    Drive::Output output{};
    for (int cycle = 0; cycle < 10; ++cycle)
    {
        assert(drive.update(input(ChassisMode::SPIN, 0.0F, 0.0F, 5.0F), ZERO_STEER, false, 0.001F, output));
    }
    assert(near(output.command.wz, 0.2F));
}

void test_align()
{
    Drive drive;
    assert(drive.init(parameters()));
    Drive::Output output{};
    // 对位：不走斜坡，command = target；轮速给 0，舵角照用逆解结果
    assert(drive.update(input(ChassisMode::FREE, 0.0F, 1.0F, 0.0F), ZERO_STEER, true, 0.001F, output));
    assert(near(output.command.vx, 0.0F) && near(output.command.vy, 1.0F) && near(output.command.wz, 0.0F));
    for (std::size_t index = 0U; index < MODULE_COUNT; ++index)
    {
        assert(output.wheel_rad_per_second[index] == 0.0F);
        assert(near(output.modules[index].wheel_speed_mps, 0.0F));
        assert(std::fabs(std::sin(output.modules[index].steer_rad)) >= 0.999F); // ±π/2 都对
    }

    // 接着一次非对位调用：斜坡从 0 起
    assert(drive.update(input(ChassisMode::FREE, 0.0F, 1.0F, 0.0F), ZERO_STEER, false, 0.001F, output));
    assert(near(std::hypot(output.command.vx, output.command.vy), 0.003F, 1.0e-5F));
}

void test_standstill_hold()
{
    Drive drive;
    assert(drive.init(parameters()));
    Drive::Output output{};
    const std::array<float, MODULE_COUNT> reference{0.3F, -1.0F, 2.0F, 7.0F};
    assert(drive.update(input(ChassisMode::FREE, 0.0F, 0.0F, 0.0F), reference, false, 0.001F, output));
    for (std::size_t index = 0U; index < MODULE_COUNT; ++index)
    {
        // 零速保持：逆解把传进去的"当前角"原样还回来
        assert(output.modules[index].steer_rad == reference[index]);
    }
}

void test_nearest_unwrap()
{
    Drive drive;
    assert(drive.init(parameters()));
    Drive::Output output{};
    const float current = 6.0F * PI + 0.1F;
    const std::array<float, MODULE_COUNT> reference{current, current, current, current};
    // 对位时直接用目标速度：非对位的第一次调用还在斜坡上，模块速度低于零速门限
    assert(drive.update(input(ChassisMode::FREE, 1.0F, 0.0F, 0.0F), reference, true, 0.001F, output));
    for (std::size_t index = 0U; index < MODULE_COUNT; ++index)
    {
        assert(near(output.modules[index].steer_rad - current, -0.1F, 1.0e-3F));
    }
}

void test_wheel_rate()
{
    Drive drive;
    assert(drive.init(parameters()));
    Drive::Output output{};
    for (std::size_t cycle = 0U; cycle < 400U; ++cycle)
    {
        assert(drive.update(input(ChassisMode::FREE, 1.0F, 0.0F, 0.0F), ZERO_STEER, false, 0.001F, output));
    }
    for (std::size_t index = 0U; index < MODULE_COUNT; ++index)
    {
        assert(near(output.wheel_rad_per_second[index], 1.0F / 0.06F, 1.0e-3F));
    }
}

void test_invalid_input()
{
    Drive drive;
    assert(drive.init(parameters()));
    Drive::Output output{};
    assert(drive.update(input(ChassisMode::FREE, 1.0F, 0.0F, 0.0F), ZERO_STEER, false, 0.001F, output));
    assert(near(output.command.vx, 0.003F, 1.0e-6F));

    // 失败时 output 不动
    Drive::Output probe{};
    probe.yaw_joint_rad = 123.0F;
    probe.target.vx = 4.0F;
    const std::array<float, MODULE_COUNT> bad_reference{std::numeric_limits<float>::quiet_NaN(), 0.0F, 0.0F, 0.0F};
    assert(!drive.update(input(ChassisMode::FREE, std::numeric_limits<float>::quiet_NaN(), 0.0F, 0.0F),
                         ZERO_STEER,
                         false,
                         0.001F,
                         probe));
    assert(!drive.update(input(ChassisMode::FREE, 0.0F, 0.0F, 0.0F, std::numeric_limits<float>::infinity()),
                         ZERO_STEER,
                         false,
                         0.001F,
                         probe));
    assert(!drive.update(input(ChassisMode::FREE, 0.0F, 0.0F, 0.0F), bad_reference, false, 0.001F, probe));
    assert(!drive.update(input(ChassisMode::FREE, 0.0F, 0.0F, 0.0F), ZERO_STEER, false, 0.0F, probe));
    assert(!drive.update(
        input(ChassisMode::FREE, 0.0F, 0.0F, 0.0F), ZERO_STEER, false, std::numeric_limits<float>::quiet_NaN(), probe));
    assert(!drive.update(input(ChassisMode::DISABLED, 0.0F, 0.0F, 0.0F), ZERO_STEER, false, 0.001F, probe));
    assert(!drive.update(input(static_cast<ChassisMode>(7U), 0.0F, 0.0F, 0.0F), ZERO_STEER, false, 0.001F, probe));
    assert(probe.yaw_joint_rad == 123.0F && probe.target.vx == 4.0F);

    // 失败没改斜坡：下一次正常调用接着 0.003 走
    assert(drive.update(input(ChassisMode::FREE, 1.0F, 0.0F, 0.0F), ZERO_STEER, false, 0.001F, output));
    assert(near(output.command.vx, 0.006F, 1.0e-6F));
}

void test_parameters()
{
    const Drive::Parameters good = parameters();
    assert(Drive::parameters_valid(good));

    Drive drive;
    const auto rejected = [&](const Drive::Parameters &value)
    {
        assert(!Drive::parameters_valid(value));
        assert(!drive.init(value));
    };

    Drive::Parameters value = good;
    value.wheel_radius_m = 0.0F;
    rejected(value);
    value = good;
    value.wheel_radius_m = std::numeric_limits<float>::quiet_NaN();
    rejected(value);
    value = good;
    value.maximum_speed_mps = 0.0F;
    rejected(value);
    value = good;
    value.acceleration_mps2 = 0.0F;
    rejected(value);
    value = good;
    value.angular_acceleration_rad_per_second2 = 0.0F;
    rejected(value);
    value = good;
    value.follow_kp = -1.0F;
    rejected(value);
    value = good;
    value.follow_kd = -1.0F;
    rejected(value);
    // 单轮上限不能低于零速门限，否则逆解的饱和缩放会削掉保舵所需的速度
    value = good;
    value.maximum_wheel_speed_mps = value.standstill_speed_mps;
    rejected(value);
    // 四个模块都在原点：正解退化
    value = good;
    value.modules = {{{0.0F, 0.0F}, {0.0F, 0.0F}, {0.0F, 0.0F}, {0.0F, 0.0F}}};
    rejected(value);
}

void test_retune()
{
    Drive drive;
    assert(drive.init(parameters()));
    Drive::Output output{};
    for (int cycle = 0; cycle < 100; ++cycle)
    {
        assert(drive.update(input(ChassisMode::FREE, 1.0F, 0.0F, 0.0F), ZERO_STEER, false, 0.001F, output));
    }
    assert(near(output.command.vx, 0.3F));

    Drive::Parameters changed = parameters();
    changed.acceleration_mps2 = 6.0F;
    assert(drive.retune(changed));
    assert(drive.update(input(ChassisMode::FREE, 1.0F, 0.0F, 0.0F), ZERO_STEER, false, 0.001F, output));
    assert(near(output.command.vx, 0.306F));

    // init 同样的参数：斜坡清零
    assert(drive.init(changed));
    assert(drive.update(input(ChassisMode::FREE, 1.0F, 0.0F, 0.0F), ZERO_STEER, false, 0.001F, output));
    assert(near(output.command.vx, 0.006F));
}

void test_odometry()
{
    Drive drive;
    assert(drive.init(parameters()));
    std::array<float, MODULE_COUNT> wheel{};
    wheel.fill(1.0F / 0.06F);
    kinematics::ChassisVelocity velocity{};
    assert(drive.odometry(wheel, ZERO_STEER, velocity));
    assert(near(velocity.vx, 1.0F, 1.0e-3F) && near(velocity.vy, 0.0F, 1.0e-3F) && near(velocity.wz, 0.0F, 1.0e-3F));

    // SPIN wz 2：把逆解出来的轮速与舵角喂回去
    Drive::Output output{};
    for (int cycle = 0; cycle < 200; ++cycle)
    {
        assert(drive.update(input(ChassisMode::SPIN, 0.0F, 0.0F, 2.0F), ZERO_STEER, false, 0.001F, output));
    }
    assert(drive.odometry(output.wheel_rad_per_second, steer_of(output.modules), velocity));
    assert(near(velocity.wz, 2.0F, 1.0e-3F) && near(velocity.vx, 0.0F, 1.0e-3F) && near(velocity.vy, 0.0F, 1.0e-3F));
}

} // namespace

int main()
{
    test_chassis_frame();
    test_reverse();
    test_extrapolation();
    test_extrapolation_wrap();
    test_follow();
    test_spin_free();
    test_translation_clamp();
    test_translation_ramp();
    test_ramp_in_gimbal_frame();
    test_angular_ramp();
    test_align();
    test_standstill_hold();
    test_nearest_unwrap();
    test_wheel_rate();
    test_invalid_input();
    test_parameters();
    test_retune();
    test_odometry();
    return 0;
}
