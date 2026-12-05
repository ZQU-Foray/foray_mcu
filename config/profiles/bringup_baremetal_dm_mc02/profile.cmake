# profile：bringup 的裸机版（DM-MC02），组合根与参数与 bringup_dm_mc02 相同，只换 OS 实现。
# BASE 复用被继承的 profile 的组合根与 params.hpp；BOARD、CAPABILITIES 不重写。
include("${CMAKE_CURRENT_LIST_DIR}/../bringup_dm_mc02/profile.cmake")
set(BASE ${PROFILE_ID})
set(PROFILE_ID bringup_baremetal_dm_mc02)
set(OS baremetal)
