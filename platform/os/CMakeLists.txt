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