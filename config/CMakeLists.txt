# config：一台机器人的数据（profiles）与组合根（assembly）。只在固件构建中加入。
# CMake 文件按层组织：config/ 的 target 都定义在这里。

# profile 可以继承一层（BASE）：组合根与参数来自被继承的 profile，profile 名与 OS 来自自己。
set(source_profile ${PROFILE_ID})
if(BASE)
    set(source_profile ${BASE})
endif()

# profile_<名称>：纯数据的生成头，叶子 target，没有任何依赖（规则 4）。
set(profile_generated_dir "${CMAKE_CURRENT_BINARY_DIR}/generated/${PROFILE_ID}")
configure_file(profiles/profile.hpp.in "${profile_generated_dir}/profile.hpp" @ONLY)
add_library(profile_${PROFILE_ID} INTERFACE)
# params.hpp（只含数据，规则 4）在 profile 目录里；它 include 的能力配置类型头由组合根提供 include 路径。
target_include_directories(profile_${PROFILE_ID} INTERFACE
    "${profile_generated_dir}"
    "${CMAKE_CURRENT_SOURCE_DIR}/profiles/${source_profile}")

# assembly_<profile>：组合根——构造对象、建任务表、注入参数、实现启动入口（评审报告 §5.2）。
# 只有最终固件可以链接它（规则 5）。
#
# 每个 profile 一个组合根 assembly/<profile>.cpp（继承时用 source_profile 的那一份），链接 profile.cmake
# 的 CAPABILITIES（app_<能力>）与 DRIVERS（driver_<名称>：组合根直接构造、能力又不链接的驱动）。
set(assembly assembly_${PROFILE_ID})

add_library(${assembly} STATIC
    "assembly/${source_profile}.cpp")
enable_strict_warnings(${assembly})
target_link_libraries(${assembly} PRIVATE
    boot
    hal
    hal_os
    middleware_scheduler
    profile_${PROFILE_ID})
foreach(capability IN LISTS CAPABILITIES)
    target_link_libraries(${assembly} PRIVATE app_${capability})
endforeach()
foreach(driver IN LISTS DRIVERS)
    target_link_libraries(${assembly} PRIVATE driver_${driver})
endforeach()
link_object_library(${assembly} board_${BOARD_ID})
# OS 契约的实现：按 profile 选的 OS 链接一份（两个可执行文件里不能同时有）。
if(OS STREQUAL "freertos")
    link_object_library(${assembly} os_freertos_impl_${BOARD_ID})
elseif(OS STREQUAL "baremetal")
    link_object_library(${assembly} os_baremetal)
else()
    message(FATAL_ERROR "未知的 OS：${OS}（用 freertos 或 baremetal）")
endif()
