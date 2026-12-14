// chassis::OmniDrive：云台系指令经 CommandShaper 到四个全向轮的轮速；轮速里程计；参数与输入检查。
// 整形本身（外推、跟随、斜坡的细节）由 swerve_drive_test.cpp 覆盖，这里查它接到全向轮逆解上是对的。
#include "chassis/omni_drive.hpp"
#include "topics/command.hpp"

#include <array>
#include <cassert>
#include <cmath>
#include <cstddef>
#include <limits>

namespace
{

using chassis::OmniDrive;
using topics::command::ChassisMode;

using Wheels = std::array<float, OmniDrive::WHEEL_COUNT>;

constexpr float PI{3.14159265359F};
constexpr float SQRT_HALF{0.70710678119F};
constexpr float RADIUS{0.05F};
constexpr std::array<float, OmniDrive::STEER_COUNT> NO_STEER{};

OmniDrive::Parameters parameters()
{
    OmniDrive::Parameters value{};
    value.wheels = {{{0.2F, 0.2F, 0.75F * PI},
                     {-0.2F, 0.2F, -0.75F * PI},
                     {-0.2F, -0.2F, -0.25F * PI},
                     {0.2F, -0.2F, 0.25F * PI}}};
    value.wheel_radius_m = RADIUS;
    value.maximum_wheel_speed_mps = 3.0F;
    value.maximum_speed_mps = 2.0F;
    value.maximum_rate_rad_per_second = 8.0F;
    value.acceleration_mps2 = 4.0F;
    value.angular_acceleration_rad_per_second2 = 20.0F;
    value.follow_kp = 6.0F;
    value.follow_kd = 0.3F;
    value.extrapolation_limit_us = 10000U;
    return value;
}

OmniDrive::Input input(ChassisMode mode, float vx, float vy, float wz, float yaw = 0.0F)
{
    OmniDrive::Input value{};
    value.mode = mode;
    value.vx = vx;
    value.vy = vy;
    value.wz = wz;
    value.yaw_joint_rad = yaw;
    return value;
}

bool near(float actual, float expected, float tolerance = 1.0e-3F)
{
    return std::fabs(actual - expected) <= tolerance;
}

bool near(const Wheels &actual, const Wheels &expected)
{
    for (std::size_t index = 0U; index < actual.size(); ++index)
    {
        if (!near(actual[index], expected[index]))
        {
            return false;
        }
    }
    return true;
}

OmniDrive::Output settle(OmniDrive &drive, const OmniDrive::Input &command)
{
    OmniDrive::Output output{};
    for (int cycle = 0; cycle < 1000; ++cycle)
    {
        assert(drive.update(command, NO_STEER, false, 0.001F, output));
    }
    return output;
}

void test_directions()
{
    const float wheel = SQRT_HALF / RADIUS; // 1 m/s 平移时的轮角速度
    OmniDrive drive;
    assert(drive.init(parameters()));
    OmniDrive::Output output = settle(drive, input(ChassisMode::FREE, 1.0F, 0.0F, 0.0F));
    assert(near(output.wheel_rad_per_second, {-wheel, -wheel, wheel, wheel}));
    // 云台朝左（θ = 90°）时"向前"就是车往左
    output = settle(drive, input(ChassisMode::FREE, 1.0F, 0.0F, 0.0F, PI / 2.0F));
    assert(near(output.command.vx, 0.0F) && near(output.command.vy, 1.0F));
    assert(near(output.wheel_rad_per_second, {wheel, -wheel, -wheel, wheel}));
    // 自转：四个轮子同速
    output = settle(drive, input(ChassisMode::SPIN, 0.0F, 0.0F, 2.0F));
    const float spin = 0.2F * std::sqrt(2.0F) * 2.0F / RADIUS;
    assert(near(output.wheel_rad_per_second, {spin, spin, spin, spin}));
    // 跟随：底盘朝云台转，指令里的 wz 不用
    output = settle(drive, input(ChassisMode::FOLLOW, 0.0F, 0.0F, -5.0F, 0.1F));
    assert(near(output.command.wz, 0.6F));
}

void test_ramp_and_enable()
{
    OmniDrive drive;
    assert(drive.init(parameters()));
    OmniDrive::Output output{};
    // 使能的那一拍：轮速 0、斜坡不动
    assert(drive.update(input(ChassisMode::FREE, 1.0F, 0.0F, 0.0F), NO_STEER, true, 0.001F, output));
    assert(near(output.target.vx, 1.0F) && near(output.wheel_rad_per_second, {0.0F, 0.0F, 0.0F, 0.0F}));
    // 之后从 0 起步，每拍 a·dt
    assert(drive.update(input(ChassisMode::FREE, 1.0F, 0.0F, 0.0F), NO_STEER, false, 0.001F, output));
    assert(near(output.command.vx, 0.004F, 1.0e-6F));
    // 重新调参保留斜坡，reset 清掉
    assert(drive.retune(parameters()));
    assert(drive.update(input(ChassisMode::FREE, 1.0F, 0.0F, 0.0F), NO_STEER, false, 0.001F, output));
    assert(near(output.command.vx, 0.008F, 1.0e-6F));
    drive.reset();
    assert(drive.update(input(ChassisMode::FREE, 1.0F, 0.0F, 0.0F), NO_STEER, false, 0.001F, output));
    assert(near(output.command.vx, 0.004F, 1.0e-6F));
}

void test_odometry()
{
    OmniDrive drive;
    kinematics::ChassisVelocity velocity{};
    assert(!drive.odometry({}, NO_STEER, velocity)); // 没初始化
    assert(drive.init(parameters()));
    const OmniDrive::Output output = settle(drive, input(ChassisMode::SPIN, 0.5F, -0.4F, 1.5F, 0.3F));
    assert(drive.odometry(output.wheel_rad_per_second, NO_STEER, velocity));
    assert(near(velocity.vx, output.command.vx) && near(velocity.vy, output.command.vy) &&
           near(velocity.wz, output.command.wz));
}

void test_rejects()
{
    constexpr float NOT_A_NUMBER = std::numeric_limits<float>::quiet_NaN();
    OmniDrive drive;
    OmniDrive::Output output{};
    output.command.vx = 7.0F;
    const OmniDrive::Input good = input(ChassisMode::FREE, 1.0F, 0.0F, 0.0F);
    assert(!drive.update(good, NO_STEER, false, 0.001F, output)); // 没初始化

    OmniDrive::Parameters bad = parameters();
    bad.wheel_radius_m = 0.0F;
    assert(!OmniDrive::parameters_valid(bad) && !drive.init(bad));
    bad = parameters();
    bad.acceleration_mps2 = -1.0F;
    assert(!OmniDrive::parameters_valid(bad));
    bad = parameters();
    bad.wheels = {}; // 几何没填：自转与横移都约束不了
    assert(!OmniDrive::parameters_valid(bad));

    assert(drive.init(parameters()));
    assert(!drive.retune(bad)); // 坏参数被拒，原来的继续用
    assert(!drive.update(input(ChassisMode::DISABLED, 1.0F, 0.0F, 0.0F), NO_STEER, false, 0.001F, output));
    assert(!drive.update(input(ChassisMode::FREE, NOT_A_NUMBER, 0.0F, 0.0F), NO_STEER, false, 0.001F, output));
    assert(!drive.update(good, NO_STEER, false, 0.0F, output));
    assert(output.command.vx == 7.0F);
    // 失败的几拍没有动斜坡
    assert(drive.update(good, NO_STEER, false, 0.001F, output));
    assert(near(output.command.vx, 0.004F, 1.0e-6F));
}

} // namespace

int main()
{
    test_directions();
    test_ramp_and_enable();
    test_odometry();
    test_rejects();
    return 0;
}
