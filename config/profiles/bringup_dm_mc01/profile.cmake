# profile：框架验证用的 bringup（DM-MC01，STM32C593，FreeRTOS），不含 RM 能力。只含数据。
# 裸机版是 bringup_baremetal_dm_mc01。
set(PROFILE_ID bringup_dm_mc01)
set(BOARD st/dm_mc01)

# 链接的能力：app_<能力>。组合根是 config/assembly/bringup_dm_mc01.cpp。
set(CAPABILITIES bringup actuator)
