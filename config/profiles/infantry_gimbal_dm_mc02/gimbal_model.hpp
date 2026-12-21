#ifndef GIMBAL_MODEL_HPP
#define GIMBAL_MODEL_HPP

// 由 tool/robot_model/export_gimbal.py 从整车模型生成，不要手改。
// infantry_gimbal_dm_mc02 的云台几何：链（大 yaw、小 yaw、折叠、pitch，基座是底盘系，x 向前、z 向上）
// 与折叠四连杆（输入是折叠电机的关节角，输出是折叠角）。质量是估计值
// （tool/robot_model/infantry/mass_table.csv），称重后重新生成。

#include "gimbal/fold_gimbal.hpp"

namespace params
{

inline constexpr gimbal::FoldGimbal::Chain::Config GIMBAL_CHAIN = []
{
    gimbal::FoldGimbal::Chain::Config config{};
    // big_yaw
    config.joints[0].position = {-1.83800201e-09F, 6.56441384e-09F, 0.0209000309F};
    config.joints[0].rotation = math::Matrix3{{1.0F, 0.0F, 0.0F, 0.0F, 1.0F, 0.0F, 0.0F, 0.0F, 1.0F}};
    config.joints[0].axis = {0.0F, 0.0F, 1.0F};
    config.links[0] = kinematics::ChainLink{4.31627164F, {-0.0244437533F, -0.00678398321F, 0.0505217864F}};
    // small_yaw
    config.joints[1].position = {0.114998504F, 1.84450313e-06F, 0.0454629955F};
    config.joints[1].rotation = math::Matrix3{{1.0F, 0.0F, 0.0F, 0.0F, 1.0F, 0.0F, 0.0F, 0.0F, 1.0F}};
    config.joints[1].axis = {0.0F, 0.0F, 1.0F};
    config.links[1] = kinematics::ChainLink{0.804302027F, {-0.0264923957F, 0.00416500093F, 0.0328786013F}};
    // fold
    config.joints[2].position = {1.10504377e-06F, 0.00279813596F, 0.039537454F};
    config.joints[2].rotation = math::Matrix3{{1.0F, 0.0F, 0.0F, 0.0F, 1.0F, 0.0F, 0.0F, 0.0F, 1.0F}};
    config.joints[2].axis = {0.0F, 1.0F, 0.0F};
    config.links[2] = kinematics::ChainLink{0.404760173F, {-0.055683845F, -0.0198370875F, 0.0248712245F}};
    // pitch
    config.joints[3].position = {-0.107512368F, -0.00225F, 0.0532997667F};
    config.joints[3].rotation = math::Matrix3{{1.0F, 0.0F, 0.0F, 0.0F, 1.0F, 0.0F, 0.0F, 0.0F, 1.0F}};
    config.joints[3].axis = {0.0F, 1.0F, 0.0F};
    config.links[3] = kinematics::ChainLink{1.24550386F, {0.0496486333F, 0.00466290442F, 0.00112203034F}};
    return config;
}();

inline constexpr kinematics::FourBar::Config GIMBAL_FOLD = []
{
    kinematics::FourBar::Config config{};
    config.input_pivot = {-0.0529188245F, 0.00349952053F};
    config.output_pivot = {0.0F, 0.0F};
    config.input_length_m = 0.0360666039F;
    config.coupler_length_m = 0.04F;
    config.output_length_m = 0.07102061F;
    config.input_zero_rad = -2.54069825F;
    config.output_zero_rad = 2.8511319F;
    config.input_sign = -1.0F;
    config.output_sign = -1.0F;
    config.output_branch = 1.0F;
    config.input_branch = -1.0F;
    return config;
}();

// 四个关节的等效惯量（kg·m²，含转子）随折叠电机角的变化：LQR + ESO 的 b₀ = 1/J 按它插值
inline constexpr gimbal::FoldGimbal::InertiaTable GIMBAL_INERTIA = []
{
    gimbal::FoldGimbal::InertiaTable table{};
    table.motor_rad[0] = 0.0F;
    table.inertia[0] = {0.0890464449F, 0.0219804864F, 0.00365951067F, 0.022061865F};
    table.motor_rad[1] = 0.335F;
    table.inertia[1] = {0.0900163837F, 0.0209395521F, 0.00443052472F, 0.022061865F};
    table.motor_rad[2] = 0.67F;
    table.inertia[2] = {0.091597097F, 0.0196141543F, 0.00562423934F, 0.022061865F};
    table.motor_rad[3] = 1.005F;
    table.inertia[3] = {0.0941417466F, 0.0181254589F, 0.00709579549F, 0.022061865F};
    table.motor_rad[4] = 1.34F;
    table.inertia[4] = {0.0980104837F, 0.0168129957F, 0.00842684228F, 0.022061865F};
    table.motor_rad[5] = 1.675F;
    table.inertia[5] = {0.103351729F, 0.0161358008F, 0.00902097773F, 0.022061865F};
    table.motor_rad[6] = 2.01F;
    table.inertia[6] = {0.109791756F, 0.0163877215F, 0.00819219076F, 0.022061865F};
    table.motor_rad[7] = 2.345F;
    table.inertia[7] = {0.116067147F, 0.0173636688F, 0.00536188163F, 0.022061865F};
    table.motor_rad[8] = 2.68F;
    table.inertia[8] = {0.11943756F, 0.0180981398F, 0.00203835094F, 0.022061865F};
    return table;
}();

} // namespace params

#endif
