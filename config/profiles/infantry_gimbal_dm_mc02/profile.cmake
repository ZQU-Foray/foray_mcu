set(PROFILE_ID infantry_gimbal_dm_mc02)
set(BOARD st/dm_mc02)
set(CAPABILITIES actuator imu imu_link pc_link gimbal remote command board_link)
# 组合根直接构造、而能力不链接的驱动：driver_<名称>
set(DRIVERS motor_dji)
