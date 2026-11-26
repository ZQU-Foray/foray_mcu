# profile：裁判系统接入的台架（DM-MC02）：IMU + 上位机链路 + 裁判系统常规链路，先只收。
# 用来在接电源管理模块（或 replay.py 灌帧）时看 report()/snapshot() 与 topic；不接电机。
set(PROFILE_ID referee_dm_mc02)

# 板卡：platform/ 下的路径（厂商/板），其中 board.cmake 声明板标识、CPU 与烧录配置。
set(BOARD st/dm_mc02)

# 链接的能力：app_<能力>。组合根是 config/assembly/referee_dm_mc02.cpp。
set(CAPABILITIES actuator imu pc_link referee)
