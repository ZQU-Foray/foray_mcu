# app：RM 业务能力（产品）。CMake 文件按层组织：app/ 的全部 target 定义在这里，不在能力子目录里各放一个。
# 以 app/ 为 include 根：#include "topics/bringup.hpp"、"bringup/monitor.hpp"。
#
# - app_topics：本产品的全部 topic（规则 17），能力之间只经它通信（规则 18）；
# - app_<能力>：一个能力一个 target，只提供 init/step，零 RTOS，不得依赖其他能力、任务运行器与 platform；
# 固件构建与宿主构建都加入本文件；宿主测试直接链接能力 target。

# app_library(<名称> <源文件与头文件>...)：能力的 STATIC 库，带严格告警与 -Wdouble-promotion。
function(app_library name)
    add_library(${name} STATIC ${ARGN})
    target_include_directories(${name} PUBLIC "${PROJECT_SOURCE_DIR}/app")
    enable_strict_warnings(${name})
    # 与框架相同（规则 14）：能力也要在没有双精度 FPU 的板上跑
    target_compile_options(${name} PRIVATE $<$<COMPILE_LANGUAGE:C,CXX>:-Wdouble-promotion>)
endfunction()

# app_topics：本产品的全部 topic（消息类型 + 实例，规则 17），只依赖 topic 机制与时基。
add_library(app_topics INTERFACE
    topics/all.hpp
    topics/bringup.hpp
    topics/chassis.hpp
    topics/command.hpp
    topics/gimbal.hpp
    topics/imu.hpp
    topics/operator_input.hpp
    topics/pc_link.hpp
    topics/power.hpp
    topics/referee.hpp
    topics/remote.hpp
    topics/safety.hpp)
target_include_directories(app_topics INTERFACE "${PROJECT_SOURCE_DIR}/app")
target_link_libraries(app_topics INTERFACE middleware_topic hal_os)

# app_actuator：安全门，按 safety.stop 集中决定一组关节能不能出力。
app_library(app_actuator
    actuator/safety_gate.cpp
    actuator/safety_gate.hpp
    actuator/power_outputs.cpp
    actuator/power_outputs.hpp)
target_link_libraries(app_actuator PUBLIC app_topics middleware_topic driver_motor hal_os)

# app_chassis：轮式底盘：整车速度模式（状态机、按构型选策略做逆解）与逐关节手动模式，外加录制。
# 关节由组合根注入；能力不认识电机品牌。Status 发布 chassis.state。
app_library(app_chassis
    chassis/chassis.cpp
    chassis/chassis.hpp
    chassis/command_shaper.cpp
    chassis/command_shaper.hpp
    chassis/fields.hpp
    chassis/omni_drive.cpp
    chassis/omni_drive.hpp
    chassis/status.cpp
    chassis/status.hpp
    chassis/swerve_drive.cpp
    chassis/swerve_drive.hpp
    chassis/types.hpp)
target_link_libraries(app_chassis PUBLIC
    app_topics
    middleware_param
    middleware_record
    middleware_topic
    driver_motor
    lib_control
    lib_estimate
    lib_kinematics
    hal
    hal_os
    utils_math)

# app_imu：板载 BMI088 → 云台姿态 imu.attitude；上电零偏标定（SETTLING/READY/DEGRADED）与 yaw 归零。
# 由 bringup::ImuCheck 改写。
app_library(app_imu
    imu/imu.cpp
    imu/imu.hpp)
target_link_libraries(app_imu PUBLIC
    app_topics
    middleware_topic
    hal
    hal_os
    driver_bmi088
    lib_estimate
    utils_math)

# app_pc_link：上位机链路 RoboLink v0.2 经 USB 虚拟串口：imu.attitude → GIMBAL_ATTITUDE，
# 收到的控制快照发布到 pc_link.control（第一版只记账）。不叫 link：与 POSIX 的 link() 重名。
app_library(app_pc_link
    pc_link/pc_link.cpp
    pc_link/pc_link.hpp)
target_link_libraries(app_pc_link PUBLIC
    app_topics
    middleware_topic
    middleware_robolink
    hal
    hal_os)

# app_referee：裁判系统常规链路（115200）：帧层定界、消息解码、去重、链路判活，发布 referee.* topic。
# 第一版只收；0x0301 等发送在后续步骤加进同一个能力（UART 单写者）。
app_library(app_referee
    referee/referee.cpp
    referee/referee.hpp)
target_link_libraries(app_referee PUBLIC
    app_topics
    middleware_topic
    hal
    hal_os
    driver_protocol_referee
    utils_math)

# app_power_meter：电流计分电板（USART1，115200）→ power.measurement；只读，不发。
app_library(app_power_meter
    power_meter/power_meter.cpp
    power_meter/power_meter.hpp)
target_link_libraries(app_power_meter PUBLIC
    app_topics
    middleware_topic
    hal
    hal_os
    driver_protocol_power_meter)

# 外挂陀螺仪经 RS485 单向推流，主控换算安装方向后发布姿态。
app_library(app_imu_link
    imu_link/imu_link.cpp
    imu_link/imu_link.hpp)
target_link_libraries(app_imu_link PUBLIC app_topics hal hal_os driver_protocol_imu_link lib_estimate utils_math)

# app_board_link：板间链路（RS485）：消息编解码、附加组与两端的收发（*_end），两个节点上接 topic 的能力（*_node）。
app_library(app_board_link
    board_link/chassis_end.cpp
    board_link/chassis_end.hpp
    board_link/chassis_node.cpp
    board_link/chassis_node.hpp
    board_link/gimbal_end.cpp
    board_link/gimbal_end.hpp
    board_link/gimbal_node.cpp
    board_link/gimbal_node.hpp
    board_link/group_rotation.cpp
    board_link/group_rotation.hpp
    board_link/messages.cpp
    board_link/messages.hpp)
target_link_libraries(app_board_link PUBLIC
    app_topics
    middleware_topic
    hal
    hal_os
    driver_protocol_board_link)

# app_command：仲裁。把操作输入（现在只有 SBUS 遥控）翻译成功能，发布 safety.stop 与 command.gimbal。
# 绑定与功能映射在 Parameters 里，能力本身不认具体的拨杆。
app_library(app_command
    command/arbiter.cpp
    command/arbiter.hpp)
target_link_libraries(app_command PUBLIC
    app_topics
    middleware_topic
    hal_os
    utils_math)

# app_remote：遥控的最小版——只把 SBUS 解析成 safety.stop（急停与人工确认），不控制云台与底盘。
# 仲裁能力做好后改发布 remote.input，safety.stop 由仲裁发布。
app_library(app_remote
    remote/remote.cpp
    remote/remote.hpp)
target_link_libraries(app_remote PUBLIC
    app_topics
    middleware_topic
    hal
    hal_os
    driver_protocol_sbus)

# app_bringup：框架验证用的能力（心跳与监视），不含 RM 业务，零 RTOS。
# 外设检查：IMU（BMI088 + 中断里发布 + VQF + 加热）、CAN（只收）、SBUS、USB 报告、指示；
# 上电打开板上电源输出；达妙电机检查；板间 RS485 的一问一答自检。
app_library(app_bringup
    bringup/can_check.cpp
    bringup/can_check.hpp
    bringup/dm_check.cpp
    bringup/dm_check.hpp
    bringup/flash_check.cpp
    bringup/flash_check.hpp
    bringup/heartbeat.cpp
    bringup/heartbeat.hpp
    bringup/imu_check.cpp
    bringup/imu_check.hpp
    bringup/indicator.cpp
    bringup/indicator.hpp
    bringup/link_check.cpp
    bringup/link_check.hpp
    bringup/monitor.cpp
    bringup/monitor.hpp
    bringup/sbus_check.cpp
    bringup/sbus_check.hpp
    bringup/text_line.cpp
    bringup/text_line.hpp
    bringup/usb_report.cpp
    bringup/usb_report.hpp)
target_link_libraries(app_bringup PUBLIC
    app_topics
    middleware_topic
    hal
    hal_os
    driver_bmi088
    driver_buzzer
    driver_motor_dm
    driver_ws2812
    driver_protocol_sbus
    lib_estimate
    utils_crc
    utils_math)

# app_gimbal：云台能力。按 imu.attitude 稳住指向、跟踪 PC 目标；只用关节 Joint，不认识电机品牌。
# axis_loop 是单轴串级的控制律（纯计算），由 gimbal.cpp 使用，也单独做宿主测试。
# yaw_split 是大小 yaw 的分配（纯计算）：跟随窗口、大 yaw 目标曲线、小 yaw 补偿，两种双 yaw 云台共用。
# joint_excitation 是单关节激励（纯计算）与录制的样本，标定、辨识用，两种双 yaw 云台共用。
# fold_posture 是折叠云台的姿态管理（纯计算）：折叠两态、小陀螺联锁，大小 yaw 交给 yaw_split。
# gimbal 是两轴云台（台架），fold_gimbal 是四关节的折叠云台（步兵），dual_yaw_gimbal 是三关节的双 yaw 云台
# （哨兵），由组合根选一个。
app_library(app_gimbal
    gimbal/axis_loop.cpp
    gimbal/axis_loop.hpp
    gimbal/dual_yaw_gimbal.cpp
    gimbal/dual_yaw_gimbal.hpp
    gimbal/fold_gimbal.cpp
    gimbal/fold_gimbal.hpp
    gimbal/fold_posture.cpp
    gimbal/fold_posture.hpp
    gimbal/gimbal.cpp
    gimbal/gimbal.hpp
    gimbal/joint_excitation.cpp
    gimbal/joint_excitation.hpp
    gimbal/joint_lqr_eso.cpp
    gimbal/joint_lqr_eso.hpp
    gimbal/stall_guard.cpp
    gimbal/stall_guard.hpp
    gimbal/yaw_split.cpp
    gimbal/yaw_split.hpp)
target_link_libraries(app_gimbal PUBLIC
    app_topics
    middleware_param
    middleware_record
    middleware_topic
    driver_motor
    hal_os
    utils_math
    lib_control
    lib_estimate
    lib_kinematics)

# ---- 新能力加在这一行之前（tool/scaffold/new_capability.py 按它定位） ----
