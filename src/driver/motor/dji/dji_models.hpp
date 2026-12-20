#ifndef DRIVER_MOTOR_DJI_DJI_MODELS_HPP
#define DRIVER_MOTOR_DJI_DJI_MODELS_HPP

#include "driver/motor/dji/dji_motor.hpp"

// 大疆型号（型号做成数据，按品牌分文件）。减速比是转子到电机输出轴的原生减速箱，
// 外接传动写在关节的 JointMechanics 里。GM6020 必须在电调里设成电流模式，软件选型不会改电调。

namespace device::dji
{

/** M2006 + C610：36:1，Kt 0.18 N·m/A（输出轴），电流满量程 10 A，无温度反馈，位置从第一帧起算。 */
inline constexpr DjiMotor::Model M2006{DjiMotor::Profile::c610(), 36.0F, false};

/** M3508 + C620：19.2:1，Kt 0.3 N·m/A（输出轴），电流满量程 20 A，位置从第一帧起算。 */
inline constexpr DjiMotor::Model M3508{DjiMotor::Profile::c620(), 19.2F, false};

/**
 * M3508 换 268:17（转子直连，原 19.2 已换）：输出轴 Kt 0.2463 N·m/A（手册 V1.2 额定 2.46 N·m / 10 A），
 * 电气满量程 4.93 N·m；机械连续额定 2.46 N·m、堵转 3.69 N·m，台架与底盘按机械值限幅。位置从第一帧起算。
 */
inline constexpr DjiMotor::Model M3508_268_17{DjiMotor::Profile::c620_268_17(), 268.0F / 17.0F, false};

/** GM6020 电流模式：直驱，Kt 0.741 N·m/A，电流满量程 3 A，位置上电即绝对。 */
inline constexpr DjiMotor::Model GM6020_CURRENT{DjiMotor::Profile::gm6020_current(), 1.0F, true};

/**
 * 达妙 DM-J4310 刷一拖四固件（兼容 C620 协议，所以走 DjiMotor）。**待台架实测**：反馈的角度按输出轴角
 * （双编码器，上电即绝对，减速比记 1）；如果实测是转子角，改成 10、位置从第一帧起算。满量程见
 * Profile::dm4310_one_to_four()。
 */
inline constexpr DjiMotor::Model DM4310_ONE_TO_FOUR{DjiMotor::Profile::dm4310_one_to_four(), 1.0F, true};

} // namespace device::dji

#endif // DRIVER_MOTOR_DJI_DJI_MODELS_HPP
