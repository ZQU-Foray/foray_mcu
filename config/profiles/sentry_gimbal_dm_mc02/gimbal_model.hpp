#ifndef GIMBAL_MODEL_HPP
#define GIMBAL_MODEL_HPP

// 由 tool/robot_model/export_sentry_gimbal.py 从整车模型生成，不要手改。
// sentry_gimbal_dm_mc02 的云台几何：链（大 yaw、小 yaw、pitch，基座是底盘系，x 向前、z 向上）与三个关节的
// 等效惯量。质量是 SolidWorks 导出值（tool/robot_model/sentry/mass_table.csv）。

#include "gimbal/dual_yaw_gimbal.hpp"

#include <array>

namespace params
{

inline constexpr gimbal::DualYawGimbal::Chain::Config GIMBAL_CHAIN = []
{
    gimbal::DualYawGimbal::Chain::Config config{};
    // big_yaw
    config.joints[0].position = {0.0F, 0.0F, 0.0F};
    config.joints[0].axis = {0.0F, 0.0F, 1.0F};
    config.links[0] = kinematics::ChainLink{5.63937631F, {-0.0610692051F, -0.0168928035F, 0.0975696269F}};
    // small_yaw
    config.joints[1].position = {0.0802771909F, 0.0148866548F, 0.0F};
    config.joints[1].axis = {0.0F, 0.0F, 1.0F};
    config.links[1] = kinematics::ChainLink{0.592924712F, {-0.000312240483F, -0.0317086693F, 0.130457631F}};
    // pitch
    config.joints[2].position = {-0.000513275456F, -7.63833804e-08F, 0.153997168F};
    config.joints[2].axis = {-0.00014881557F, 0.999999989F, 1.57036751e-21F};
    config.links[2] = kinematics::ChainLink{0.931778626F, {0.0855169574F, 0.00271950275F, 0.0066024398F}};
    return config;
}();

// 三个关节在零位的等效惯量（kg·m²，含转子）：LQR + ESO 的 b₀ = 1/J
inline constexpr std::array<float, gimbal::DualYawGimbal::JOINT_COUNT> GIMBAL_INERTIA{
    {0.1792211F, 0.0178916834F, 0.0139836567F}};

} // namespace params

#endif
