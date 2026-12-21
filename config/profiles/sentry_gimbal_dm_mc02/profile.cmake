# profile：哨兵云台节点（DM-MC02，FreeRTOS）：大 yaw + 小 yaw + pitch（CAN1 三台 DM-J4310，一拖四固件）、IMU、上位机链路、遥控、仲裁、板间链路。只含数据。
set(PROFILE_ID sentry_gimbal_dm_mc02)
set(BOARD st/dm_mc02)
# 链接的能力：app_<能力>。组合根是 config/assembly/sentry_gimbal_dm_mc02.cpp（与步兵云台的结构相同）。
set(CAPABILITIES actuator imu pc_link gimbal remote command board_link)
# 组合根直接构造、而能力不链接的驱动：driver_<名称>
set(DRIVERS motor_dji)
