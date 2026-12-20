// serial_chain：串联转动链的正运动学与平衡重力的力矩。
#include "lib/kinematics/serial_chain.hpp"

#include <array>
#include <cassert>
#include <cmath>
#include <initializer_list>
#include <limits>

namespace
{

using kinematics::ChainJoint;
using kinematics::ChainLink;
using kinematics::SerialChain;
using math::Vector3;

constexpr float PI{3.14159265359F};
constexpr float G{9.81F};

bool near(float actual, float expected, float tolerance = 1.0e-5F)
{
    return std::fabs(actual - expected) <= tolerance;
}

bool near(const Vector3 &actual, const Vector3 &expected, float tolerance = 1.0e-5F)
{
    return near(actual.x, expected.x, tolerance) && near(actual.y, expected.y, tolerance) &&
           near(actual.z, expected.z, tolerance);
}

// 单摆：绕 +y 转，质心在关节前方 0.1 m、质量 2 kg。绕 +y 转正向使 +x 转向 −z（低头）。
void test_pendulum()
{
    SerialChain<1>::Config config{};
    config.joints[0].position = {0.0F, 0.0F, 0.5F};
    config.joints[0].axis = {0.0F, 1.0F, 0.0F};
    config.links[0] = ChainLink{2.0F, {0.1F, 0.0F, 0.0F}};
    SerialChain<1> chain;
    assert(chain.init(config));
    for (const float q : {0.0F, 0.4F, -1.0F})
    {
        assert(chain.update({q}));
        assert(near(chain.point(0, {0.1F, 0.0F, 0.0F}), Vector3{0.1F * std::cos(q), 0.0F, 0.5F - 0.1F * std::sin(q)}));
        std::array<float, 1> torque{};
        assert(chain.holding_torque({0.0F, 0.0F, -G}, torque));
        // 重力让质心往下转（q 增大），要用负力矩托住，大小 m·g·l·cos(q)
        assert(near(torque[0], -2.0F * G * 0.1F * std::cos(q), 1.0e-4F));
    }
    // 基座倒过来（重力朝 +z），力矩反号
    assert(chain.update({0.0F}));
    std::array<float, 1> torque{};
    assert(chain.holding_torque({0.0F, 0.0F, G}, torque));
    assert(near(torque[0], 2.0F * G * 0.1F, 1.0e-4F));
}

// 一般的三关节链：带固定旋转与斜轴；位姿与手推一致，平衡力矩与势能的数值梯度一致
SerialChain<3>::Config general()
{
    SerialChain<3>::Config config{};
    config.joints[0].position = {0.0F, 0.0F, 0.02F};
    config.joints[0].axis = {0.0F, 0.0F, 1.0F};
    config.joints[1].position = {0.115F, 0.0F, 0.045F};
    // 关节系相对父刚体绕 z 转 90°：关节系的 x 是父系的 y
    config.joints[1].rotation = math::Matrix3{{0.0F, -1.0F, 0.0F, 1.0F, 0.0F, 0.0F, 0.0F, 0.0F, 1.0F}};
    config.joints[1].axis = {0.6F, 0.8F, 0.0F};
    config.joints[2].position = {-0.1F, 0.0F, 0.05F};
    config.joints[2].axis = {0.0F, 1.0F, 0.0F};
    config.links[0] = ChainLink{4.3F, {-0.02F, -0.007F, 0.05F}};
    config.links[1] = ChainLink{0.8F, {-0.02F, 0.002F, 0.03F}};
    config.links[2] = ChainLink{1.25F, {0.05F, 0.005F, 0.001F}};
    return config;
}

float potential(SerialChain<3> &chain, const std::array<float, 3> &q, const Vector3 &gravity)
{
    assert(chain.update(q));
    float value = 0.0F;
    for (std::size_t i = 0U; i < 3U; ++i)
    {
        const ChainLink &link = chain.config().links[i];
        value -= link.mass_kg * math::dot(gravity, chain.point(i, link.center_of_mass));
    }
    return value;
}

void test_general_chain()
{
    SerialChain<3> chain;
    assert(chain.init(general()));

    // q = 0：刚体系原点逐级相加；第 1 个关节系转过 90°，所以第 2 个关节的 (−0.1, 0, 0.05) 在基座系是 (0, −0.1, 0.05)
    assert(chain.update({0.0F, 0.0F, 0.0F}));
    assert(near(chain.frame(1).position, Vector3{0.115F, 0.0F, 0.065F}));
    assert(near(chain.frame(2).position, Vector3{0.115F, -0.1F, 0.115F}));
    // 第 0 个关节转 90°：第 1 个关节的位置绕 z 转到 (0, 0.115, 0.065)
    assert(chain.update({0.5F * PI, 0.0F, 0.0F}));
    assert(near(chain.frame(1).position, Vector3{0.0F, 0.115F, 0.065F}, 1.0e-5F));
    // 转轴换到基座系：第 1 个关节的轴 (0.6, 0.8, 0) 先过 90° 的固定旋转，再过第 0 个关节的 90°，共绕 z 转 180°
    assert(near(chain.axis(1), Vector3{-0.6F, -0.8F, 0.0F}, 1.0e-5F));

    const Vector3 gravities[] = {{0.0F, 0.0F, -G}, {1.7F, -2.2F, -9.4F}};
    const std::array<float, 3> poses[] = {{0.0F, 0.0F, 0.0F}, {0.7F, -0.4F, 0.3F}, {-2.5F, 1.1F, -0.9F}};
    for (const Vector3 &gravity : gravities)
    {
        for (const std::array<float, 3> &pose : poses)
        {
            assert(chain.update(pose));
            std::array<float, 3> torque{};
            assert(chain.holding_torque(gravity, torque));
            // 平衡力矩 = 势能对关节角的梯度
            const float step = 1.0e-3F;
            for (std::size_t j = 0U; j < 3U; ++j)
            {
                std::array<float, 3> plus = pose;
                std::array<float, 3> minus = pose;
                plus[j] += step;
                minus[j] -= step;
                const float gradient =
                    (potential(chain, plus, gravity) - potential(chain, minus, gravity)) / (2.0F * step);
                assert(near(torque[j], gradient, 2.0e-3F));
            }
        }
    }
}

void test_invalid()
{
    SerialChain<3> chain;
    std::array<float, 3> torque{};
    assert(!chain.update({0.0F, 0.0F, 0.0F})); // 未初始化
    assert(chain.init(general()));
    assert(!chain.holding_torque({0.0F, 0.0F, -G}, torque)); // 没有 update 过

    SerialChain<3>::Config config = general();
    config.joints[1].axis = {0.0F, 0.0F, 2.0F};
    assert(!chain.init(config));
    config = general();
    config.joints[1].rotation.value[0] = 2.0F;
    assert(!chain.init(config));
    config = general();
    config.joints[1].rotation = math::Matrix3{{1.0F, 0.0F, 0.0F, 0.0F, 1.0F, 0.0F, 0.0F, 0.0F, -1.0F}}; // 镜像
    assert(!chain.init(config));
    config = general();
    config.links[2].mass_kg = -1.0F;
    assert(!chain.init(config));
    config = general();
    config.links[0].center_of_mass.x = std::numeric_limits<float>::quiet_NaN();
    assert(!chain.init(config));

    // 转轴长度在 1% 以内时归一化
    config = general();
    config.joints[2].axis = {0.0F, 1.005F, 0.0F};
    assert(chain.init(config));
    assert(near(math::norm(chain.config().joints[2].axis), 1.0F));

    assert(chain.update({0.0F, 0.0F, 0.0F}));
    torque = {7.0F, 7.0F, 7.0F};
    assert(!chain.update({0.0F, std::numeric_limits<float>::infinity(), 0.0F}));
    assert(!chain.holding_torque({0.0F, std::numeric_limits<float>::quiet_NaN(), 0.0F}, torque));
    assert(torque[0] == 7.0F); // 失败时输出不改
}

} // namespace

int main()
{
    test_pendulum();
    test_general_chain();
    test_invalid();
    return 0;
}
