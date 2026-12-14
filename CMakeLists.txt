# foray_mcu 构建入口：顶层只做工具链检查、选项与组合（评审报告 §5.2、§5.4）。
#
# 三种构建，用 CMakePresets.json 选择：
#   固件  cmake --preset arm-debug | arm-release    交叉编译（DM-MC01 用 arm-m33-debug | arm-m33-release），唯一的开关是 -DPROFILE=<名称>，
#                                                   板卡、能力、参数都来自 config/profiles/<名称>/profile.cmake
#   宿主  cmake --preset host-tests                 框架 + platform/mock + 能力（app/，不含任务运行器）+ 宿主测试（ctest）
#   框架  cmake --preset framework | framework-m0plus
#                                                   只有框架（-DFRAMEWORK_ONLY=ON）：src + 模板实例化检查，
#                                                   宿主上另加 platform/mock；不含 app/、config/、test/host 与任何板卡。
#                                                   CI 在只含这些文件的副本里构建，证明框架不引用产品（规则 2、15）
#
# 迁移期的构建开关已全部删除：BMI088 的陀螺带宽改为驱动 Config 参数（例外 X-14 关闭）。
cmake_minimum_required(VERSION 3.22)
project(foray_mcu LANGUAGES C CXX)

# 语言标准与迁移源一致：C11（含 GNU 扩展，即 gnu11），C++17（不含扩展）。
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

list(APPEND CMAKE_MODULE_PATH "${PROJECT_SOURCE_DIR}/cmake")
include(targets)

option(FRAMEWORK_ONLY "只构建框架（src；宿主上另加 platform/mock），不含产品、板卡与宿主测试" OFF)
option(HOST_SIM "宿主下位机：用 platform/host_sim 顶替板卡，构建 firmware_sim（不构建宿主测试）" OFF)

if(FRAMEWORK_ONLY)
    # 框架独立构建（规则 2、15）。交叉编译时不选板卡：框架只依赖契约，
    # 契约的实现在 port，这里只编译不链接。framework-m0plus 用它检查原子读改写（规则 13）。
    add_subdirectory(src)
    # OS 契约的裸机实现与芯片无关，框架构建里也编译（port 的两个钩子只声明、不链接）。
    add_subdirectory(platform/os)
    # 交叉编译（Cortex-M0+）时整个框架都编译：例外 X-17 已在 F3 关闭。
    if(NOT CMAKE_CROSSCOMPILING)
        add_subdirectory(platform/mock)
    endif()
    # 只有头文件的模板没人用就不会被编译：在这里显式实例化，宿主与 Cortex-M0+ 上都编一遍。
    add_library(check_templates STATIC test/framework/template_check.cpp)
    target_link_libraries(check_templates PRIVATE middleware_record middleware_scheduler middleware_topic utils_concurrency)
    enable_strict_warnings(check_templates)
    # arch_check.py 的 atomics 检查只看静态库：把 OBJECT 库的目标文件包一层，M0+ 上也能检查到它。
    add_library(check_os_baremetal STATIC $<TARGET_OBJECTS:os_baremetal>)
elseif(CMAKE_CROSSCOMPILING)
    enable_language(ASM)

    # ---- profile 与板卡 ----
    set(PROFILE "" CACHE STRING "要构建的 profile（config/profiles/ 下的目录名）")
    if(NOT PROFILE)
        message(FATAL_ERROR "固件构建需要 -DPROFILE=<名称>（config/profiles/ 下的目录名），或使用 arm-debug / arm-release preset")
    endif()
    set(profile_file "${PROJECT_SOURCE_DIR}/config/profiles/${PROFILE}/profile.cmake")
    if(NOT EXISTS "${profile_file}")
        message(FATAL_ERROR "找不到 profile：${profile_file}")
    endif()
    include("${profile_file}")
    if(NOT PROFILE_ID STREQUAL PROFILE)
        message(FATAL_ERROR "${profile_file} 中的 PROFILE_ID（${PROFILE_ID}）必须与目录名 ${PROFILE} 一致")
    endif()

    # ---- OS：profile 里选（不写时用 freertos），板卡在 board.cmake 的 BOARD_OS 里声明支持哪几种 ----
    if(NOT OS)
        set(OS freertos)
    endif()

    # ---- BASE：组合根与参数复用被继承的 profile（只能一层） ----
    if(BASE)
        set(base_profile_file "${PROJECT_SOURCE_DIR}/config/profiles/${BASE}/profile.cmake")
        if(NOT EXISTS "${base_profile_file}")
            message(FATAL_ERROR "profile ${PROFILE} 的 BASE 指向不存在的 profile：${BASE}")
        endif()
        if(BASE STREQUAL PROFILE_ID)
            message(FATAL_ERROR "profile ${PROFILE} 的 BASE 不能指向自己")
        endif()
        # 被继承的 profile 自己不能再有 BASE，并且要是同一块板：单独 include 一遍（在自己的作用域里）看它设了什么
        function(check_base_profile file board)
            unset(BASE)
            include("${file}")
            if(BASE)
                message(FATAL_ERROR "profile ${PROFILE} 的 BASE（${BASE}）自己也有 BASE：profile 只能继承一层")
            endif()
            if(NOT BOARD STREQUAL board)
                message(FATAL_ERROR "profile ${PROFILE} 的板卡是 ${board}，BASE（${PROFILE_ID}）的板卡是 ${BOARD}：BASE 只能指向同一块板的 profile")
            endif()
        endfunction()
        check_base_profile("${base_profile_file}" "${BOARD}")
    endif()

    set(board_root "${PROJECT_SOURCE_DIR}/platform/${BOARD}")
    if(NOT EXISTS "${board_root}/board.cmake")
        message(FATAL_ERROR "profile ${PROFILE} 指定的板卡 ${BOARD} 不存在（缺少 ${board_root}/board.cmake）")
    endif()
    include("${board_root}/board.cmake")
    if(NOT BOARD_CPU STREQUAL TOOLCHAIN_CPU)
        message(FATAL_ERROR "板卡 ${BOARD} 需要 ${BOARD_CPU} 工具链，当前工具链是 ${TOOLCHAIN_CPU}")
    endif()
    if(NOT OS IN_LIST BOARD_OS)
        message(FATAL_ERROR "profile ${PROFILE} 选的 OS（${OS}）板卡 ${BOARD} 不支持（支持：${BOARD_OS}）")
    endif()
    message(STATUS "profile=${PROFILE} board=${BOARD}（${BOARD_ID}） cpu=${BOARD_CPU} os=${OS}")

    # ---- 各层 ----
    add_subdirectory(src)
    # platform/os 在板之前：板级 CMake 要调用 add_os_freertos()
    add_subdirectory(platform/os)
    add_subdirectory("platform/${BOARD}" "platform/${BOARD_ID}")
    add_subdirectory(app)
    add_subdirectory(config)

    # ---- 固件：只链接组合根与 port，其余经它们传递（评审报告 §5.2） ----
    set(firmware firmware_${PROFILE_ID})
    add_executable(${firmware})
    target_link_libraries(${firmware} PRIVATE assembly_${PROFILE_ID} port_${BOARD_ID})
    add_firmware_outputs(${firmware})
    if(BOARD_OPENOCD_CONFIG) # OpenOCD 不支持的芯片不给配置，也就没有 flash target
        add_flash_targets(${firmware} "${BOARD_OPENOCD_CONFIG}")
    endif()
else()
    if(NOT CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
        message(FATAL_ERROR "宿主构建需要 GCC 或 Clang（当前为 ${CMAKE_CXX_COMPILER_ID}）")
    endif()

    # 框架 + 能力；不含 config/ 与任何板卡。能力零 RTOS。
    add_subdirectory(src)
    add_subdirectory(app)
    if(HOST_SIM)
        # 宿主下位机：真实时钟 + PTY 上的 hal::usb_cdc，组装 firmware_sim。
        # 与 platform/mock 符号重复，二者只能选一个；这类构建不做宿主单测。
        add_subdirectory(platform/host_sim)
        # 宿主下位机：把 app/pc_link 与 platform_host_sim 组装成可执行文件，参数与 infantry_gimbal_dm_mc02 一致。
        # 组合点放在这里（与固件目标同一层），framework 目录不引用产品。
        add_executable(firmware_sim app/host_sim/main.cpp)
        target_link_libraries(firmware_sim PRIVATE app_pc_link platform_host_sim)
        enable_strict_warnings(firmware_sim)
        enable_testing()
        add_subdirectory(test/host_sim)
    else()
        add_subdirectory(platform/os)
        add_subdirectory(platform/mock)
        enable_testing()
        add_subdirectory(test/host)
    endif()
endif()
