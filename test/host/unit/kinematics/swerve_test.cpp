// swerve：四舵轮的逆解/正解、就近展开、±π 翻转换向、零速保持与饱和缩放。
#include "lib/kinematics/swerve.hpp"

#include <array>
#include <cassert>
#include <cmath>
#include <cstddef>
#include <limits>

namespace
{

using kinematics::ChassisVelocity;
using kinematics::ModuleState;
using kinematics::Swerve;

constexpr float PI{3.14159265359F};
constexpr float TWO_PI{6.28318530718F};
constexpr float HALF_PI{1.57079632679F};

Swerve::Config config()
{
    Swerve::Config value{};
    value.modules = {{{0.3F, 0.3F}, {-0.3F, 0.3F}, {-0.3F, -0.3F}, {0.3F, -0.3F}}}; // 左上、左下、右下、右上
    value.maximum_wheel_speed_mps = 5.0F;
    value.standstill_speed_mps = 0.02F;
    return value;
}

bool near(float actual, float expected, float tolerance = 1.0e-5F)
{
    return std::fabs(actual - expected) <= tolerance;
}

struct Vector
{
    float x;
    float y;
};

Vector vector_of(const ModuleState &module)
{
    return Vector{module.wheel_speed_mps * std::cos(module.steer_rad),
                  module.wheel_speed_mps * std::sin(module.steer_rad)};
}

std::array<float, Swerve::MODULE_COUNT> steer(float value)
{
    std::array<float, Swerve::MODULE_COUNT> result{};
    result.fill(value);
    return result;
}

void test_straight()
{
    Swerve swerve;
    assert(swerve.init(config()));
    std::array<ModuleState, Swerve::MODULE_COUNT> modules{};
    assert(swerve.inverse(ChassisVelocity{1.0F, 0.0F, 0.0F}, steer(0.0F), modules));
    for (const ModuleState &module : modules)
    {
        assert(near(module.wheel_speed_mps, 1.0F));
        assert(near(module.steer_rad, 0.0F));
    }
}

void test_strafe()
{
    Swerve swerve;
    assert(swerve.init(config()));
    std::array<ModuleState, Swerve::MODULE_COUNT> modules{};
    assert(swerve.inverse(ChassisVelocity{0.0F, 0.5F, 0.0F}, steer(0.0F), modules));
    for (const ModuleState &module : modules)
    {
        const Vector vector = vector_of(module);
        assert(near(vector.x, 0.0F));
        assert(near(vector.y, 0.5F));
    }
}

void test_rotation()
{
    Swerve swerve;
    assert(swerve.init(config()));
    std::array<ModuleState, Swerve::MODULE_COUNT> modules{};
    assert(swerve.inverse(ChassisVelocity{0.0F, 0.0F, 1.0F}, steer(0.0F), modules));
    // 模块的速度 = ω × r：左上 (−0.3, +0.3)、左下 (−0.3, −0.3)、右下 (+0.3, −0.3)、右上 (+0.3, +0.3)
    const std::array<Vector, Swerve::MODULE_COUNT> expected{
        Vector{-0.3F, 0.3F}, Vector{-0.3F, -0.3F}, Vector{0.3F, -0.3F}, Vector{0.3F, 0.3F}};
    for (std::size_t index = 0U; index < Swerve::MODULE_COUNT; ++index)
    {
        const Vector vector = vector_of(modules[index]);
        assert(near(vector.x, expected[index].x));
        assert(near(vector.y, expected[index].y));
        assert(near(std::fabs(modules[index].wheel_speed_mps), std::hypot(expected[index].x, expected[index].y)));
    }
}

void test_nearest_angle()
{
    Swerve swerve;
    assert(swerve.init(config()));
    std::array<ModuleState, Swerve::MODULE_COUNT> modules{};
    // 当前舵角 3.0 rad，直行：目标应取附近的 π，轮子反过来转，而不是转 3 rad 回到 0
    assert(swerve.inverse(ChassisVelocity{1.0F, 0.0F, 0.0F}, steer(3.0F), modules));
    for (const ModuleState &module : modules)
    {
        assert(near(module.wheel_speed_mps, -1.0F));
        assert(near(module.steer_rad, PI));
        const float delta = std::remainder(module.steer_rad - 3.0F, TWO_PI);
        assert(std::fabs(delta) <= HALF_PI + 1.0e-5F);
    }
}

void test_multiturn_angle()
{
    Swerve swerve;
    assert(swerve.init(config()));
    std::array<ModuleState, Swerve::MODULE_COUNT> modules{};
    // 当前舵角 7.0 rad（≈ 0.72 + 2π），直行：目标应取 2π 附近，而不是 0
    assert(swerve.inverse(ChassisVelocity{1.0F, 0.0F, 0.0F}, steer(7.0F), modules));
    for (const ModuleState &module : modules)
    {
        assert(near(module.wheel_speed_mps, 1.0F));
        assert(near(module.steer_rad, TWO_PI));
        assert(std::fabs(std::remainder(module.steer_rad - 7.0F, TWO_PI)) <= HALF_PI + 1.0e-5F);
    }
}

void test_standstill_keeps_steer()
{
    Swerve swerve;
    assert(swerve.init(config()));
    const std::array<float, Swerve::MODULE_COUNT> current{1.0F, 2.0F, 3.0F, 4.0F};
    std::array<ModuleState, Swerve::MODULE_COUNT> modules{};
    assert(swerve.inverse(ChassisVelocity{0.0F, 0.0F, 0.0F}, current, modules));
    for (std::size_t index = 0U; index < Swerve::MODULE_COUNT; ++index)
    {
        assert(modules[index].wheel_speed_mps == 0.0F);
        assert(modules[index].steer_rad == current[index]);
    }
    // 低于静止阈值也按不动处理
    assert(swerve.inverse(ChassisVelocity{0.01F, 0.0F, 0.0F}, current, modules));
    for (std::size_t index = 0U; index < Swerve::MODULE_COUNT; ++index)
    {
        assert(modules[index].wheel_speed_mps == 0.0F);
        assert(modules[index].steer_rad == current[index]);
    }
}

void test_desaturation()
{
    Swerve swerve;
    Swerve::Config limited = config();
    limited.maximum_wheel_speed_mps = 2.0F;
    assert(swerve.init(limited));
    std::array<ModuleState, Swerve::MODULE_COUNT> modules{};
    assert(swerve.inverse(ChassisVelocity{10.0F, 0.0F, 0.0F}, steer(0.0F), modules));
    for (const ModuleState &module : modules)
    {
        assert(near(module.wheel_speed_mps, 2.0F));
        assert(near(module.steer_rad, 0.0F));
    }
}

void test_forward_roundtrip()
{
    Swerve swerve;
    assert(swerve.init(config()));
    const std::array<ChassisVelocity, 3> inputs{
        ChassisVelocity{0.8F, -0.3F, 0.6F}, ChassisVelocity{0.0F, 0.0F, 1.0F}, ChassisVelocity{1.0F, 0.0F, 0.0F}};
    for (const ChassisVelocity &input : inputs)
    {
        std::array<ModuleState, Swerve::MODULE_COUNT> modules{};
        assert(swerve.inverse(input, steer(0.0F), modules));
        ChassisVelocity output{};
        assert(swerve.forward(modules, output));
        assert(near(output.vx, input.vx, 1.0e-4F));
        assert(near(output.vy, input.vy, 1.0e-4F));
        assert(near(output.wz, input.wz, 1.0e-4F));
    }
}

void test_forward_after_flip()
{
    Swerve swerve;
    assert(swerve.init(config()));
    std::array<ModuleState, Swerve::MODULE_COUNT> modules{};
    assert(swerve.inverse(ChassisVelocity{1.0F, 0.0F, 0.0F}, steer(3.0F), modules));
    ChassisVelocity output{};
    assert(swerve.forward(modules, output));
    assert(near(output.vx, 1.0F, 1.0e-4F));
    assert(near(output.vy, 0.0F, 1.0e-4F));
    assert(near(output.wz, 0.0F, 1.0e-4F));
}

void test_invalid()
{
    Swerve uninitialized;
    std::array<ModuleState, Swerve::MODULE_COUNT> modules{};
    ChassisVelocity velocity{};
    assert(!uninitialized.inverse(ChassisVelocity{1.0F, 0.0F, 0.0F}, steer(0.0F), modules));
    assert(!uninitialized.forward(modules, velocity));

    Swerve degenerate;
    Swerve::Config coincident = config();
    coincident.modules = {{{0.0F, 0.0F}, {0.0F, 0.0F}, {0.0F, 0.0F}, {0.0F, 0.0F}}};
    assert(!degenerate.init(coincident));

    Swerve swerve;
    assert(swerve.init(config()));
    assert(!swerve.inverse(ChassisVelocity{std::numeric_limits<float>::quiet_NaN(), 0.0F, 0.0F}, steer(0.0F), modules));
    std::array<float, Swerve::MODULE_COUNT> bad_steer = steer(0.0F);
    bad_steer[2] = std::numeric_limits<float>::quiet_NaN();
    assert(!swerve.inverse(ChassisVelocity{1.0F, 0.0F, 0.0F}, bad_steer, modules));
    modules[1].steer_rad = std::numeric_limits<float>::infinity();
    assert(!swerve.forward(modules, velocity));
}

} // namespace

int main()
{
    test_straight();
    test_strafe();
    test_rotation();
    test_nearest_angle();
    test_multiturn_angle();
    test_standstill_keeps_steer();
    test_desaturation();
    test_forward_roundtrip();
    test_forward_after_flip();
    test_invalid();
    return 0;
}
