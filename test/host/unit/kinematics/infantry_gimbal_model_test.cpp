// infantry_gimbal_model：步兵云台的链与折叠四连杆，对照整车模型（MuJoCo、linkage.py）生成的数据。
// 数据与参数由 tool/robot_model/export_gimbal.py 生成；质量是估计值，这里只核对库与导出是否一致。
#include "unit/kinematics/infantry_gimbal_model.hpp"

#include <array>
#include <cassert>
#include <cmath>
#include <initializer_list>
#include <cstddef>

namespace
{

bool near(float actual, float expected, float tolerance)
{
    return std::fabs(actual - expected) <= tolerance;
}

void test_chain_against_mujoco()
{
    infantry_gimbal::Chain chain;
    assert(chain.init(infantry_gimbal::chain()));
    for (const infantry_gimbal::ChainVector &vector : infantry_gimbal::CHAIN_VECTORS)
    {
        assert(chain.update(vector.joint_rad));
        std::array<float, infantry_gimbal::JOINT_COUNT> torque{};
        assert(chain.holding_torque(vector.gravity, torque));
        for (std::size_t j = 0U; j < infantry_gimbal::JOINT_COUNT; ++j)
        {
            // 力矩量级 1 N·m，单精度与 MuJoCo 双精度之差远小于 1 mN·m
            assert(near(torque[j], vector.torque[j], 1.0e-3F));
        }
        const math::Vector3 gyro = chain.point(3U, infantry_gimbal::EXTERNAL_GYRO);
        assert(near(gyro.x, vector.external_gyro.x, 1.0e-5F));
        assert(near(gyro.y, vector.external_gyro.y, 1.0e-5F));
        assert(near(gyro.z, vector.external_gyro.z, 1.0e-5F));
    }
}

void test_fold_against_sweep()
{
    kinematics::FourBar fold;
    assert(fold.init(infantry_gimbal::fold()));
    // 装配位姿：电机 0 ↔ 折叠 0
    float value = 1.0F;
    float ratio = 0.0F;
    assert(fold.output(0.0F, value, ratio));
    assert(near(value, 0.0F, 1.0e-5F));
    assert(fold.input(0.0F, value, ratio));
    assert(near(value, 0.0F, 1.0e-5F));
    for (const infantry_gimbal::FoldVector &vector : infantry_gimbal::FOLD_VECTORS)
    {
        assert(fold.output(vector.motor_rad, value, ratio));
        assert(near(value, vector.fold_rad, 1.0e-4F));
        // 扫描的传动比是 0.1° 步长的数值微分
        assert(near(ratio, vector.ratio, 5.0e-3F));
        float motor = 0.0F;
        float inverse_ratio = 0.0F;
        assert(fold.input(vector.fold_rad, motor, inverse_ratio));
        assert(near(motor, vector.motor_rad, 5.0e-4F));
        assert(near(inverse_ratio, ratio, 1.0e-3F));
    }
}

// 折叠电机的平衡力矩 = 折叠关节的平衡力矩 × 传动比（虚功）。用链与四连杆一起算，
// 与"转一点电机、看势能变化"的数值结果比，检查两者的符号约定接得上。
void test_fold_motor_torque()
{
    infantry_gimbal::Chain chain;
    kinematics::FourBar fold;
    assert(chain.init(infantry_gimbal::chain()));
    assert(fold.init(infantry_gimbal::fold()));
    const math::Vector3 gravity{0.0F, 0.0F, -9.81F};
    const auto potential = [&](float motor_rad)
    {
        float fold_rad = 0.0F;
        float unused = 0.0F;
        assert(fold.output(motor_rad, fold_rad, unused));
        assert(chain.update({0.0F, 0.0F, fold_rad, -fold_rad})); // 枪管保持水平
        float energy = 0.0F;
        for (std::size_t i = 0U; i < infantry_gimbal::JOINT_COUNT; ++i)
        {
            const kinematics::ChainLink &link = chain.config().links[i];
            energy -= link.mass_kg * math::dot(gravity, chain.point(i, link.center_of_mass));
        }
        return energy;
    };
    for (const float motor : {-1.0F, 0.0F, 1.0F, 2.0F})
    {
        float fold_rad = 0.0F;
        float ratio = 0.0F;
        assert(fold.output(motor, fold_rad, ratio));
        assert(chain.update({0.0F, 0.0F, fold_rad, -fold_rad}));
        std::array<float, infantry_gimbal::JOINT_COUNT> torque{};
        assert(chain.holding_torque(gravity, torque));
        // pitch 随折叠反转（保持枪管水平）时，电机转一点对应 fold、pitch 同时变：两项都折回电机
        const float motor_torque = (torque[2] - torque[3]) * ratio;
        const float step = 1.0e-3F;
        const float gradient = (potential(motor + step) - potential(motor - step)) / (2.0F * step);
        assert(near(motor_torque, gradient, 3.0e-3F));
    }
}

} // namespace

int main()
{
    test_chain_against_mujoco();
    test_fold_against_sweep();
    test_fold_motor_torque();
    return 0;
}
