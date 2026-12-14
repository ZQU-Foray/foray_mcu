# profile：哨兵底盘节点（DM-MC01，STM32C593，FreeRTOS）：4 个全向轮、IMU、裁判系统、电流计、板间链路。只含数据。
set(PROFILE_ID sentry_chassis_dm_mc01)
set(BOARD st/dm_mc01)
# 链接的能力：app_<能力>。组合根是 config/assembly/sentry_chassis_dm_mc01.cpp。
set(CAPABILITIES actuator chassis imu referee power_meter board_link)
# 组合根直接构造大疆驱动：能力只用关节 Joint
set(DRIVERS motor_dji)
