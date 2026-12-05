# platform/os：OS 契约（hal_os）按 OS 的实现，与芯片无关；和芯片相关的部分由各板 port 经 os_port.hpp 提供。
# os_baremetal：裸机实现（OBJECT），框架构建、M0+ 构建与选了裸机的固件都编译它。
# 用 OBJECT 而不是 STATIC：它在链接行里要排在用它的库前面，静态库会让链接器回头找不到符号。
add_library(os_baremetal OBJECT
    os_port.hpp
    baremetal/mutex.cpp
    baremetal/queue.cpp
    baremetal/signal.cpp
    baremetal/thread.cpp
    baremetal/timer.cpp)
target_include_directories(os_baremetal PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}")
target_link_libraries(os_baremetal PRIVATE hal_os)
enable_strict_warnings(os_baremetal)
# add_os_freertos(<板标识>)：为一块板生成 FreeRTOS 实现 os_freertos_impl_<板>（OBJECT），
# 用这块板的 FreeRTOS 头与配置（os_freertos_<板>）。由板级 CMake 调用。
# 函数里用 ${PROJECT_SOURCE_DIR} 拼路径：函数在板级 CMake 里被调用时，相对路径按调用处算。
function(add_os_freertos board_id)
    add_library(os_freertos_impl_${board_id} OBJECT
        "${PROJECT_SOURCE_DIR}/platform/os/freertos/freertos_os.hpp"
        "${PROJECT_SOURCE_DIR}/platform/os/freertos/mutex.cpp"
        "${PROJECT_SOURCE_DIR}/platform/os/freertos/queue.cpp"
        "${PROJECT_SOURCE_DIR}/platform/os/freertos/signal.cpp"
        "${PROJECT_SOURCE_DIR}/platform/os/freertos/thread.cpp"
        "${PROJECT_SOURCE_DIR}/platform/os/freertos/timer.cpp")
    target_include_directories(os_freertos_impl_${board_id} PRIVATE "${PROJECT_SOURCE_DIR}/platform/os")
    target_link_libraries(os_freertos_impl_${board_id} PRIVATE hal_os os_freertos_${board_id})
    enable_strict_warnings(os_freertos_impl_${board_id})
endfunction()
