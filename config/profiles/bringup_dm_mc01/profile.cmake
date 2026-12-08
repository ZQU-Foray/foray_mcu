# profile：框架验证用的裸机 bringup（DM-MC01，STM32C593），不含 RM 能力。只含数据。
set(PROFILE_ID bringup_dm_mc01)
set(BOARD st/dm_mc01)
set(OS baremetal)

# 链接的能力：app_<能力>。组合根是 config/assembly/bringup_dm_mc01.cpp。
set(CAPABILITIES bringup actuator)
