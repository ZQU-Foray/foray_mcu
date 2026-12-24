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
    config.links[0] = kinematics::ChainLink{4.32287164F, {-0.0244463471F, -0.00687982588F, 0.0504742846F}};
    // small_yaw
    config.joints[1].position = {0.114998504F, 1.84450313e-06F, 0.0454629955F};
    config.joints[1].rotation = math::Matrix3{{1.0F, 0.0F, 0.0F, 0.0F, 1.0F, 0.0F, 0.0F, 0.0F, 1.0F}};
    config.joints[1].axis = {0.0F, 0.0F, 1.0F};
    config.links[1] = kinematics::ChainLink{0.807602027F, {-0.0266003741F, 0.0041629262F, 0.0329201102F}};
    // fold
    config.joints[2].position = {1.10504377e-06F, 0.00279813596F, 0.039537454F};
    config.joints[2].rotation = math::Matrix3{{1.0F, 0.0F, 0.0F, 0.0F, 1.0F, 0.0F, 0.0F, 0.0F, 1.0F}};
    config.joints[2].axis = {0.0F, 1.0F, 0.0F};
    config.links[2] = kinematics::ChainLink{0.404760173F, {-0.055683845F, -0.0198370875F, 0.0248712245F}};
    // pitch
    config.joints[3].position = {-0.107512368F, -0.00225F, 0.0532997667F};
    config.joints[3].rotation = math::Matrix3{{1.0F, 0.0F, 0.0F, 0.0F, 1.0F, 0.0F, 0.0F, 0.0F, 1.0F}};
    config.joints[3].axis = {0.0F, 1.0F, 0.0F};
    config.links[3] = kinematics::ChainLink{1.24880386F, {0.0493815424F, 0.00464822838F, 0.00111026613F}};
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
    table.inertia[0] = {0.0891632257F, 0.0220755304F, 0.00317735295F, 0.0220719688F};
    table.motor_rad[1] = 0.335F;
    table.inertia[1] = {0.0901315082F, 0.021028279F, 0.00370201913F, 0.0220719688F};
    table.motor_rad[2] = 0.67F;
    table.inertia[2] = {0.0917102853F, 0.0196942805F, 0.00449762768F, 0.0220719688F};
    table.motor_rad[3] = 1.005F;
    table.inertia[3] = {0.0942530996F, 0.0181945586F, 0.00544602962F, 0.0220719688F};
    table.motor_rad[4] = 1.34F;
    table.inertia[4] = {0.0981208996F, 0.0168693972F, 0.00625745344F, 0.0220719688F};
    table.motor_rad[5] = 1.675F;
    table.inertia[5] = {0.103463041F, 0.0161794729F, 0.00655783433F, 0.0220719688F};
    table.motor_rad[6] = 2.01F;
    table.inertia[6] = {0.109906198F, 0.0164205447F, 0.00595032019F, 0.0220719688F};
    table.motor_rad[7] = 2.345F;
    table.inertia[7] = {0.116186034F, 0.0173889983F, 0.00412084182F, 0.0220719688F};
    table.motor_rad[8] = 2.68F;
    table.inertia[8] = {0.119559241F, 0.0181203753F, 0.00203351211F, 0.0220719688F};
    return table;
}();

} // namespace params

#endif
