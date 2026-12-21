// sentry_gimbal_model：哨兵云台的链，对照整车模型（MuJoCo）生成的数据。
// 数据与参数由 tool/robot_model/export_sentry_gimbal.py 生成；质量是导出值，这里只核对库与导出是否一致。
#include "unit/kinematics/sentry_gimbal_model.hpp"

#include <array>
#include <cassert>
#include <cmath>
#include <cstddef>

namespace
{

bool near(float actual, float expected, float tolerance)
{
    return std::fabs(actual - expected) <= tolerance;
}

void test_chain_against_mujoco()
{
    sentry_gimbal::Chain chain;
    assert(chain.init(sentry_gimbal::chain()));
    for (const sentry_gimbal::ChainVector &vector : sentry_gimbal::CHAIN_VECTORS)
    {
        assert(chain.update(vector.joint_rad));
        std::array<float, sentry_gimbal::JOINT_COUNT> torque{};
        assert(chain.holding_torque(vector.gravity, torque));
        for (std::size_t j = 0U; j < sentry_gimbal::JOINT_COUNT; ++j)
        {
            // 力矩量级 1 N·m，单精度与 MuJoCo 双精度之差远小于 1 mN·m
            assert(near(torque[j], vector.torque[j], 1.0e-3F));
        }
        const math::Vector3 gyro = chain.point(2U, sentry_gimbal::EXTERNAL_GYRO);
        assert(near(gyro.x, vector.external_gyro.x, 1.0e-5F));
        assert(near(gyro.y, vector.external_gyro.y, 1.0e-5F));
        assert(near(gyro.z, vector.external_gyro.z, 1.0e-5F));
    }
}

void test_inertia()
{
    // 大 yaw 带着整个云台，惯量最大；三个都为正
    for (const float value : sentry_gimbal::INERTIA)
    {
        assert(value > 0.0F);
    }
    assert(sentry_gimbal::INERTIA[0] > sentry_gimbal::INERTIA[1]);
}

} // namespace

int main()
{
    test_chain_against_mujoco();
    test_inertia();
    return 0;
}
