// omni：45° 四全向轮的逆解/正解、打滑与冗余、饱和缩放、任意布置与退化布置的拒绝。
#include "lib/kinematics/omni.hpp"

#include <array>
#include <cassert>
#include <cmath>
#include <cstddef>
#include <limits>

namespace
{

using kinematics::ChassisVelocity;
using kinematics::Omni;

using Speeds = std::array<float, Omni::WHEEL_COUNT>;

constexpr float PI{3.14159265359F};
constexpr float SQRT_HALF{0.70710678119F};

// 左上、左下、右下、右上；滚动正方向都取逆时针的切向，车体逆时针转时四个轮子都正转
Omni::Config config()
{
    Omni::Config value{};
    value.wheels = {{{0.2F, 0.2F, 0.75F * PI},
                     {-0.2F, 0.2F, -0.75F * PI},
                     {-0.2F, -0.2F, -0.25F * PI},
                     {0.2F, -0.2F, 0.25F * PI}}};
    value.maximum_wheel_speed_mps = 3.0F;
    return value;
}

bool near(float actual, float expected, float tolerance = 1.0e-5F)
{
    return std::fabs(actual - expected) <= tolerance;
}

bool near(const Speeds &actual, const Speeds &expected)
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

Speeds inverse(const Omni &omni, const ChassisVelocity &velocity)
{
    Speeds speeds{};
    assert(omni.inverse(velocity, speeds));
    return speeds;
}

// 手算的三个方向：平移时轮速是车速的 1/√2，自转时是 R·wz（R = 0.2√2）
void test_axes()
{
    Omni omni;
    assert(omni.init(config()));
    assert(near(inverse(omni, {1.0F, 0.0F, 0.0F}), {-SQRT_HALF, -SQRT_HALF, SQRT_HALF, SQRT_HALF}));
    assert(near(inverse(omni, {0.0F, 1.0F, 0.0F}), {SQRT_HALF, -SQRT_HALF, -SQRT_HALF, SQRT_HALF}));
    const float spin = 0.2F * std::sqrt(2.0F) * 3.0F;
    assert(near(inverse(omni, {0.0F, 0.0F, 3.0F}), {spin, spin, spin, spin}));
    // 沿一对轮子的轴线走：那一对不转，另一对等于车速
    assert(near(inverse(omni, {SQRT_HALF, SQRT_HALF, 0.0F}), {0.0F, -1.0F, 0.0F, 1.0F}));
}

void test_round_trip()
{
    Omni omni;
    assert(omni.init(config()));
    for (int step = 0; step < 200; ++step)
    {
        const float phase = static_cast<float>(step) * 0.37F;
        const ChassisVelocity input{0.9F * std::cos(phase), 0.7F * std::sin(2.1F * phase), 2.5F * std::sin(phase)};
        ChassisVelocity output{};
        assert(omni.forward(inverse(omni, input), output));
        assert(near(output.vx, input.vx) && near(output.vy, input.vy) && near(output.wz, input.wz));
    }
}

// 四个轮子三个自由度，多出来的一维是内部对顶：只有它时正解为 0，叠加它不影响正解
void test_redundancy()
{
    Omni omni;
    assert(omni.init(config()));
    const Speeds conflict{0.5F, -0.5F, 0.5F, -0.5F};
    ChassisVelocity output{};
    assert(omni.forward(conflict, output));
    assert(near(output.vx, 0.0F) && near(output.vy, 0.0F) && near(output.wz, 0.0F));

    Speeds speeds = inverse(omni, {0.4F, -0.3F, 1.0F});
    for (std::size_t index = 0U; index < speeds.size(); ++index)
    {
        speeds[index] += conflict[index];
    }
    assert(omni.forward(speeds, output));
    assert(near(output.vx, 0.4F) && near(output.vy, -0.3F) && near(output.wz, 1.0F));
}

// 超速等比缩放：最快的轮子正好到上限，车体速度的三个分量按同一比例缩小
void test_saturation()
{
    Omni omni;
    Omni::Config value = config();
    value.maximum_wheel_speed_mps = 1.0F;
    assert(omni.init(value));
    const ChassisVelocity input{2.0F, 1.0F, 4.0F};
    const Speeds speeds = inverse(omni, input);
    float maximum = 0.0F;
    for (const float speed : speeds)
    {
        maximum = std::fmax(maximum, std::fabs(speed));
    }
    assert(near(maximum, 1.0F));
    ChassisVelocity output{};
    assert(omni.forward(speeds, output));
    const float scale = output.vx / input.vx;
    assert(scale > 0.0F && scale < 1.0F);
    assert(near(output.vy, input.vy * scale) && near(output.wz, input.wz * scale));
}

// 布置不对称、车体原点不在四轮中心：正逆解仍互逆
void test_arbitrary_layout()
{
    Omni omni;
    Omni::Config value = config();
    value.wheels = {{{0.31F, 0.18F, 2.2F}, {-0.15F, 0.22F, -2.4F}, {-0.22F, -0.25F, -0.6F}, {0.27F, -0.11F, 0.9F}}};
    assert(omni.init(value));
    const ChassisVelocity input{0.8F, -0.5F, 1.7F};
    ChassisVelocity output{};
    assert(omni.forward(inverse(omni, input), output));
    assert(near(output.vx, input.vx, 1.0e-4F) && near(output.vy, input.vy, 1.0e-4F) &&
           near(output.wz, input.wz, 1.0e-4F));
}

void test_rejects()
{
    constexpr float NOT_A_NUMBER = std::numeric_limits<float>::quiet_NaN();
    constexpr float INFINITE = std::numeric_limits<float>::infinity();
    Omni omni;
    Speeds speeds{7.0F, 7.0F, 7.0F, 7.0F};
    ChassisVelocity velocity{7.0F, 7.0F, 7.0F};
    assert(!omni.inverse({1.0F, 0.0F, 0.0F}, speeds) && !omni.forward(speeds, velocity)); // 没初始化

    Omni::Config value = config();
    value.maximum_wheel_speed_mps = 0.0F;
    assert(!omni.init(value));
    value = config();
    value.wheels[2].direction_rad = NOT_A_NUMBER;
    assert(!omni.init(value));
    value = config();
    for (kinematics::OmniWheel &wheel : value.wheels)
    {
        wheel.direction_rad = 0.0F; // 四个轮子同向：横移约束不了
    }
    assert(!omni.init(value));
    value = config();
    for (kinematics::OmniWheel &wheel : value.wheels)
    {
        wheel.x = 0.0F; // 都在原点：自转约束不了
        wheel.y = 0.0F;
    }
    assert(!omni.init(value));

    assert(omni.init(config()));
    assert(!omni.inverse({NOT_A_NUMBER, 0.0F, 0.0F}, speeds));
    assert(!omni.inverse({0.0F, 0.0F, INFINITE}, speeds));
    assert(near(speeds, {7.0F, 7.0F, 7.0F, 7.0F})); // 失败时输出不动
    speeds[1] = NOT_A_NUMBER;
    assert(!omni.forward(speeds, velocity));
    assert(velocity.vx == 7.0F && velocity.vy == 7.0F && velocity.wz == 7.0F);
}

} // namespace

int main()
{
    test_axes();
    test_round_trip();
    test_redundancy();
    test_saturation();
    test_arbitrary_layout();
    test_rejects();
    return 0;
}
