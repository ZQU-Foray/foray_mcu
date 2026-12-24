# 宿主测试：由根工程在宿主构建中引入（cmake --preset host-tests），用 ctest 运行。
#
#   cmake --preset host-tests
#   cmake --build --preset host-tests
#   ctest --preset host-tests
#
# 单元测试直接链接被测 target（src/ 的框架库、app/ 的能力库）与 platform_mock。
# 测试来源：ControllerCode 提交 fd1edbb 的 Tests/ 与 F1 起新写的测试，适配记录见 README.md。
find_package(Threads REQUIRED)

# host_test(<名称> [NO_TEST] SOURCES <源文件>... [LINK <target>...])
#   可执行文件为 test_<名称>，ctest 名称为 <名称>。
#   LINK：链接的被测 target（框架库、能力库、platform_mock）。
#   NO_TEST：只建可执行文件，由调用方自行登记测试（用于带参数的场景测试）。
function(host_test name)
    cmake_parse_arguments(PARSE_ARGV 1 ARG "NO_TEST" "" "SOURCES;LINK")
    set(target test_${name})
    add_executable(${target} ${ARG_SOURCES})
    enable_strict_warnings(${target})
    target_compile_options(${target} PRIVATE -UNDEBUG)
    # 测试以 test/host 为根引用支持文件（"support/..."）；被测代码的头文件随链接的 target 而来。
    target_include_directories(${target} PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}")
    target_link_libraries(${target} PRIVATE ${ARG_LINK})
    if(NOT ARG_NO_TEST)
        add_test(NAME ${name} COMMAND ${target})
    endif()
endfunction()

# ---- 单元测试（框架） ----
# 任务运行器：裸机路径的场景在一个进程里跑完；有线程的场景单独一个进程（mock 的线程永不返回，
# 结束时用 std::_Exit(0) 退出），照 signal_misuse 的写法按参数选场景。
host_test(scheduler NO_TEST
    SOURCES unit/scheduler/task_runner_test.cpp
    LINK middleware_scheduler platform_mock)
add_test(NAME scheduler COMMAND test_scheduler)
add_test(NAME scheduler_threads COMMAND test_scheduler threads)
host_test(dji_protocol
    SOURCES unit/protocol/dji_esc_test.cpp
    LINK driver_protocol_dji)
host_test(dm_protocol
    SOURCES unit/protocol/dm_esc_test.cpp
    LINK driver_protocol_dm)
# SBUS：帧边界只靠线路空闲认；实测数据见 test/data/sbus/README.md
host_test(sbus
    SOURCES unit/protocol/sbus_test.cpp
    LINK driver_protocol_sbus)
target_compile_definitions(test_sbus PRIVATE
    SBUS_CAPTURE_PATH="${PROJECT_SOURCE_DIR}/test/data/sbus/static_20261221.txt")
# DJI 电机：总线收发与时间经 platform_mock 的 hal::can、hal_os 替身。
host_test(dji_motor
    SOURCES unit/motor/dji_motor_test.cpp
    LINK driver_motor_dji platform_mock)
host_test(angle_wrap
    SOURCES unit/motor/angle_wrap_test.cpp
    LINK driver_motor_dji platform_mock)
# 达妙电机：启动回读核对、使能、反馈与故障，经 CanBus 收帧、经关节控制；电机由测试按说明书的帧格式扮演。
host_test(dm_motor
    SOURCES unit/motor/dm_motor_test.cpp
    LINK driver_motor_dm platform_mock)
# 舵轮运动学：逆解/正解、就近展开、±π 翻转换向、零速保持与饱和缩放
host_test(swerve
    SOURCES unit/kinematics/swerve_test.cpp
    LINK lib_kinematics)
# 全向轮运动学：45° 布置的手算值、正逆解互逆、冗余、饱和缩放与退化布置
host_test(omni
    SOURCES unit/kinematics/omni_test.cpp
    LINK lib_kinematics)
# 平面四连杆：平行四边形的手算值、正反解互逆、传动比与数值微分一致、死点与无效参数
host_test(four_bar
    SOURCES unit/kinematics/four_bar_test.cpp
    LINK lib_kinematics)
# 串联转动链：单摆与双摆的手算值、位姿、平衡重力的力矩与能量法一致、无效参数
host_test(serial_chain
    SOURCES unit/kinematics/serial_chain_test.cpp
    LINK lib_kinematics)
# 步兵云台：整车模型导出的链与四连杆参数，对照 MuJoCo 与 linkage.py 生成的数据
host_test(infantry_gimbal_model
    SOURCES unit/kinematics/infantry_gimbal_model_test.cpp
    LINK lib_kinematics)
# 哨兵云台：整车模型导出的链参数，对照 MuJoCo 生成的数据
host_test(sentry_gimbal_model
    SOURCES unit/kinematics/sentry_gimbal_model_test.cpp
    LINK lib_kinematics)
# 底盘电机组：4 轮 + 4 舵经 DjiMotor 与 mock CAN，闭环只经关节 Joint。
host_test(chassis
    SOURCES unit/chassis/chassis_test.cpp
    LINK app_chassis driver_motor_dji platform_mock)
# 整车的指令换算与舵轮逆解：纯计算，不碰关节。
host_test(chassis_swerve_drive
    SOURCES unit/chassis/swerve_drive_test.cpp
    LINK app_chassis)
# 底盘整车模式：8 个关节由测试经 JointLink 扮演驱动，车体、轮、舵是 vehicle_sim.hpp 的模型；
# command.chassis 由测试发布（云台的 yaw 在世界系里给定，θ = 云台 yaw − 车体 yaw）。场景按参数分进程运行。
host_test(chassis_vehicle NO_TEST
    SOURCES unit/chassis/vehicle_test.cpp
    LINK app_chassis platform_mock)
foreach(scenario
        straight lateral gimbal_frame spin spin_translate follow stop restart hold
        timeout drive_failed disabled no_command vehicle_off gate joint_fault reverse_fault align_timeout wrap manual
        manual_revoke manual_lease manual_fault manual_offline capture reject)
    add_test(NAME chassis_vehicle_${scenario} COMMAND test_chassis_vehicle ${scenario})
endforeach()
# 舵向二阶 LADRC：舵接按架空辨识搭的被控对象（摩擦、一拍延迟、编码器与转速量化），手动 POSITION 与整车模式。
host_test(chassis_steer_ladrc NO_TEST
    SOURCES unit/chassis/steer_ladrc_test.cpp
    LINK app_chassis platform_mock)
foreach(scenario step wrap saturation disturbance retune switch reenable reject track)
    add_test(NAME chassis_steer_ladrc_${scenario} COMMAND test_chassis_steer_ladrc ${scenario})
endforeach()
# 轮的"力矩前馈 + 一阶 LADRC"：轮接按架空辨识搭的被控对象（黏性、库仑、两拍延迟、转速量化），手动与整车模式。
host_test(chassis_wheel_ladrc NO_TEST
    SOURCES unit/chassis/wheel_ladrc_test.cpp
    LINK app_chassis platform_mock)
foreach(scenario step landed load feedforward correction saturation switch position reject vehicle)
    add_test(NAME chassis_wheel_ladrc_${scenario} COMMAND test_chassis_wheel_ladrc ${scenario})
endforeach()
# 全向轮底盘：换算（纯计算）与整车模式的闭环仿真（含没有舵时的 chassis.state）。
host_test(chassis_omni_drive
    SOURCES unit/chassis/omni_drive_test.cpp
    LINK app_chassis)
host_test(chassis_omni_vehicle
    SOURCES unit/chassis/omni_vehicle_test.cpp
    LINK app_chassis platform_mock)
# 底盘的 chassis.state（L3 的最小版本）：关节由测试经 JointLink 扮演驱动。
host_test(chassis_status
    SOURCES unit/chassis/status_test.cpp
    LINK app_chassis platform_mock)
# 关节与 CAN 总线分发
host_test(joint
    SOURCES unit/motor/joint_test.cpp
    LINK driver_motor platform_mock)
host_test(can_bus
    SOURCES unit/can_bus/can_bus_test.cpp
    LINK driver_can_bus platform_mock)
# 旧 app 的数据就绪邮箱与诊断采集两段随旧 app 归档删除，只测驱动本身。沿用历史的 -O2。
host_test(bmi088_acquisition
    SOURCES unit/imu_acquisition/bmi088_acquisition_test.cpp
    LINK driver_bmi088 platform_mock)
target_compile_options(test_bmi088_acquisition PRIVATE -O2)
# hal 契约 v1 在 platform/mock 上的语义与改用它的驱动。
host_test(hal_gpio_pwm
    SOURCES unit/hal/gpio_pwm_test.cpp
    LINK platform_mock)
host_test(hal_can
    SOURCES unit/hal/can_test.cpp
    LINK platform_mock)
host_test(hal_spi
    SOURCES unit/hal/spi_test.cpp
    LINK platform_mock)
host_test(hal_uart
    SOURCES unit/hal/uart_test.cpp
    LINK platform_mock)
host_test(hal_usb_cdc
    SOURCES unit/hal/usb_cdc_test.cpp
    LINK platform_mock)
host_test(hal_nvs
    SOURCES unit/hal/nvs_test.cpp
    LINK platform_mock)
host_test(ws2812
    SOURCES unit/ws2812/ws2812_test.cpp
    LINK driver_ws2812 platform_mock)
host_test(buzzer
    SOURCES unit/buzzer/buzzer_test.cpp
    LINK driver_buzzer platform_mock)
host_test(hal_os_mock
    SOURCES unit/hal_os/mock_os_test.cpp
    LINK platform_mock)
host_test(signal
    SOURCES unit/hal_os/signal_test.cpp
    LINK platform_mock)
# OS 契约的四个新头在 platform_mock 上的语义：线程、互斥、队列、定时器
host_test(hal_os_thread
    SOURCES unit/hal_os/thread_test.cpp
    LINK platform_mock)
host_test(hal_os_mutex
    SOURCES unit/hal_os/mutex_test.cpp
    LINK platform_mock)
host_test(hal_os_queue
    SOURCES unit/hal_os/queue_test.cpp
    LINK platform_mock)
host_test(hal_os_timer
    SOURCES unit/hal_os/timer_test.cpp
    LINK platform_mock)
# 裸机实现（platform/os/baremetal）：不链接 platform_mock—两边都实现 hal::os，会重复定义；
# 时基、临界区与两个板级钩子由 fake_port.cpp 提供。
host_test(os_baremetal
    SOURCES unit/os_baremetal/os_baremetal_test.cpp unit/os_baremetal/fake_port.cpp
    LINK os_baremetal hal_os)
# fake_port.cpp 实现板级钩子，要 include platform/os 的私有头 os_port.hpp
target_include_directories(test_os_baremetal PRIVATE "${PROJECT_SOURCE_DIR}/platform/os")
# 误用检查：每个场景都应打印 mock 的报错并 abort()，按输出判定（PASS_REGULAR_EXPRESSION 不看退出状态）。
host_test(signal_misuse NO_TEST
    SOURCES unit/hal_os/signal_misuse_test.cpp
    LINK platform_mock)
set(SIGNAL_MISUSE_SCENARIOS
    "notify_in_critical|notify\\(\\) 不能在 CriticalSection 内调用"
    "wait_in_critical|wait\\(\\) 不能在 CriticalSection 内调用"
    "two_waiters|两个线程同时等同一个 Signal")
foreach(entry IN LISTS SIGNAL_MISUSE_SCENARIOS)
    string(FIND "${entry}" "|" split)
    string(SUBSTRING "${entry}" 0 ${split} scenario)
    math(EXPR split "${split} + 1")
    string(SUBSTRING "${entry}" ${split} -1 message)
    add_test(NAME signal_misuse_${scenario} COMMAND test_signal_misuse ${scenario})
    set_tests_properties(signal_misuse_${scenario} PROPERTIES PASS_REGULAR_EXPRESSION "platform_mock: .*${message}")
endforeach()
# OS 对象的误用：互斥重入、非持有者放锁、临界区内取互斥、临界区内接收队列。
host_test(os_misuse NO_TEST
    SOURCES unit/hal_os/os_misuse_test.cpp
    LINK platform_mock)
set(OS_MISUSE_SCENARIOS
    "mutex_relock|Mutex 不能重入：同一个线程锁了两次"
    "mutex_unlock_not_owner|Mutex::unlock\\(\\) 不是持有者在调用"
    "mutex_in_critical|Mutex::lock\\(\\) 不能在 CriticalSection 内调用"
    "queue_receive_in_critical|QueueCore::receive\\(\\) 不能在 CriticalSection 内调用")
foreach(entry IN LISTS OS_MISUSE_SCENARIOS)
    string(FIND "${entry}" "|" split)
    string(SUBSTRING "${entry}" 0 ${split} scenario)
    math(EXPR split "${split} + 1")
    string(SUBSTRING "${entry}" ${split} -1 message)
    add_test(NAME os_misuse_${scenario} COMMAND test_os_misuse ${scenario})
    set_tests_properties(os_misuse_${scenario} PROPERTIES PASS_REGULAR_EXPRESSION "platform_mock: .*${message}")
endforeach()
host_test(heater_control
    SOURCES unit/control/heater_control_test.cpp
    LINK lib_control)
# 状态反馈：手算、与朴素矩阵乘法对账、符号、无效 K 与输入、离散双积分器的闭环
host_test(state_feedback
    SOURCES unit/control/state_feedback_test.cpp
    LINK lib_control)
host_test(gyro_bias_calibration
    SOURCES unit/estimate/gyro_bias_calibration_test.cpp
    LINK lib_estimate)
# 零偏-温度记录：存储后端用测试自己的假块设备（不经过 hal）。
host_test(bias_store
    SOURCES unit/estimate/bias_store_test.cpp
    LINK lib_estimate)
# 线性扩张状态观测器：增益对应的极点、收敛、b₀ 偏差、复位与断档、参数检查
host_test(eso
    SOURCES unit/estimate/eso_test.cpp
    LINK lib_estimate)
# 姿态解算：已知真值的合成轨迹（两个采样率、静止与运动）、快照续算、参数检查
host_test(vqf
    SOURCES unit/estimate/vqf_test.cpp
    LINK lib_estimate)
# 二阶低通：单精度实现与双精度差分方程对照、小阶跃没有死区、初始化平均、直通、快照
host_test(butterworth_low_pass
    SOURCES unit/filter/butterworth_low_pass_test.cpp
    LINK lib_filter)
# IMU 能力：每个 topic 只能有一个发布者，场景按参数分进程运行。
host_test(imu NO_TEST
    SOURCES unit/imu/imu_test.cpp
    LINK app_imu platform_mock)
foreach(scenario ready degraded stored stored_moving heater busy_runtime busy_boot busy_boot_timeout bare reject)
    add_test(NAME imu_${scenario} COMMAND test_imu ${scenario})
endforeach()
# 上位机链路能力：USB 替身扮演主机。
host_test(pc_link
    SOURCES unit/pc_link/pc_link_test.cpp
    LINK app_pc_link platform_mock)
host_test(axis_mapping
    SOURCES unit/estimate/axis_mapping_test.cpp
    LINK lib_estimate)
host_test(crc16
    SOURCES unit/crc/crc16_test.cpp
    LINK utils_crc)
# 并发原语：含多线程压力与计数器回绕，用 -O2（编译器重排更激进，回绕测试也快得多）。
host_test(spsc_queue
    SOURCES unit/concurrency/spsc_queue_test.cpp
    LINK utils_concurrency Threads::Threads)
host_test(latest_value
    SOURCES unit/concurrency/latest_value_test.cpp
    LINK utils_concurrency Threads::Threads)
target_compile_options(test_spsc_queue PRIVATE -O2)
target_compile_options(test_latest_value PRIVATE -O2)
# topic：含一个发布线程对三个订阅线程的压力测试，同样用 -O2。
host_test(topic
    SOURCES unit/topic/topic_test.cpp
    LINK middleware_topic platform_mock Threads::Threads)
target_compile_options(test_topic PRIVATE -O2)
# RoboLink v0.2 编解码：对照 tool/robolink/make_golden.py 独立生成的标准帧。
foreach(name wire messages session)
    host_test(robolink_${name}
        SOURCES unit/robolink/${name}_test.cpp
        LINK middleware_robolink utils_crc)
    target_compile_definitions(test_robolink_${name} PRIVATE
        ROBOLINK_GOLDEN_PATH="${PROJECT_SOURCE_DIR}/test/data/robolink/golden_v0_2.txt")
endforeach()
# 裁判系统 V1.0.0：帧层与消息解码对照 tool/referee/make_golden.py 独立生成的标准帧。
foreach(name frame messages)
    host_test(referee_${name}
        SOURCES unit/referee/${name}_test.cpp
        LINK driver_protocol_referee utils_crc)
    target_compile_definitions(test_referee_${name} PRIVATE
        REFEREE_GOLDEN_PATH="${PROJECT_SOURCE_DIR}/test/data/referee/golden_v1_0_0.txt")
endforeach()
# 裁判系统能力：UART 替身注入标准帧。topic 只能有一个发布者，场景按参数分进程运行。
host_test(referee NO_TEST
    SOURCES unit/referee/referee_test.cpp
    LINK app_referee platform_mock utils_crc utils_math)
target_compile_definitions(test_referee PRIVATE
    REFEREE_GOLDEN_PATH="${PROJECT_SOURCE_DIR}/test/data/referee/golden_v1_0_0.txt")
foreach(scenario receive timeout dedup reject partial fixed_id)
    add_test(NAME referee_${scenario} COMMAND test_referee ${scenario})
endforeach()
# 电流计分电板：AA 55 帧、状态 + V/I/P、CRC-8；文档帧、实抓帧、半帧/噪声/CRC 错误/粘包
host_test(power_meter_frame
    SOURCES unit/protocol/power_meter_test.cpp
    LINK driver_protocol_power_meter utils_crc)
# 分电板能力：通道映射 → power.measurement；半帧、CRC 错误、粘包
host_test(power_meter
    SOURCES unit/power_meter/power_meter_test.cpp
    LINK app_power_meter platform_mock)
# bringup 能力：直接链接 app_bringup。
host_test(bringup
    SOURCES unit/bringup/bringup_test.cpp
    LINK app_bringup platform_mock)
# bringup 的外设检查：BMI088 由 SPI 替身扮演，中断由 GPIO 替身触发
host_test(bringup_imu
    SOURCES unit/bringup/imu_check_test.cpp
    LINK app_bringup platform_mock)
host_test(bringup_io
    SOURCES unit/bringup/io_checks_test.cpp
    LINK app_bringup platform_mock)
# 外部 Flash 自检：mock 的 4 KB 区，能模拟后台编程（写返回后仍忙）与读回不一致
host_test(flash_check
    SOURCES unit/bringup/flash_check_test.cpp
    LINK app_bringup platform_mock)
# 安全门：关节由测试经 JointLink 扮演驱动
host_test(safety_gate
    SOURCES unit/actuator/safety_gate_test.cpp
    LINK app_actuator platform_mock)
# 电源输出：引脚由 GPIO 替身扮演
host_test(power_outputs
    SOURCES unit/actuator/power_outputs_test.cpp
    LINK app_actuator platform_mock)
# 达妙电机检查：电机由 unit/motor/dm_fake_motor.hpp 扮演
host_test(bringup_dm
    SOURCES unit/bringup/dm_check_test.cpp
    LINK app_bringup platform_mock)
# 板间 RS485 自检：两个 LinkCheck 经替身 UART 一问一答（回声、坏帧、丢帧、角色切换）
host_test(bringup_link
    SOURCES unit/bringup/link_check_test.cpp
    LINK app_bringup platform_mock)
# 外挂陀螺仪链路：消息检查与独立标准帧。
host_test(imu_link_messages
    SOURCES unit/imu_link/messages_test.cpp
    LINK driver_protocol_imu_link)
target_compile_definitions(test_imu_link_messages PRIVATE
    IMU_LINK_GOLDEN_PATH="${PROJECT_SOURCE_DIR}/test/data/imu_link/golden_v1.txt")

host_test(imu_link_capability NO_TEST
    SOURCES unit/imu_link/imu_link_test.cpp
    LINK app_imu_link platform_mock)
target_compile_definitions(test_imu_link_capability PRIVATE
    IMU_LINK_GOLDEN_PATH="${PROJECT_SOURCE_DIR}/test/data/imu_link/golden_v1.txt")
foreach(scenario IN ITEMS stream split batch noise checks lost duplicate wrap timeout restart state
                          mounting half_turn timestamp status wrong_type silent init)
    add_test(NAME imu_link_capability_${scenario} COMMAND test_imu_link_capability ${scenario})
endforeach()

# 板间链路 L2：帧层对照 tool/board_link/make_golden.py 独立生成的标准帧。
host_test(board_link_frame
    SOURCES unit/board_link/frame_test.cpp
    LINK driver_protocol_board_link utils_crc)
target_compile_definitions(test_board_link_frame PRIVATE
    BOARD_LINK_GOLDEN_PATH="${PROJECT_SOURCE_DIR}/test/data/board_link/golden_v1.txt")
# 板间链路的消息与附加组：指令、状态、四个状态组、未知组号、组里的浮点不合格、组轮换。
host_test(board_link_messages
    SOURCES unit/board_link/messages_test.cpp
    LINK app_board_link driver_protocol_board_link utils_crc)
target_compile_definitions(test_board_link_messages PRIVATE
    BOARD_LINK_GOLDEN_PATH="${PROJECT_SOURCE_DIR}/test/data/board_link/golden_v1.txt")
# 板间链路的两端：云台端与底盘端经替身 UART 对接（往返、超时、丢帧、迟到的应答、回声、版本不符、序号回绕）。
host_test(board_link_ends
    SOURCES unit/board_link/ends_test.cpp
    LINK app_board_link platform_mock utils_crc)
# 板间链路 L3：接 topic 的两端，对面用 L2 的类扮另一块板。topic 只能有一个发布者，场景按参数分进程运行。
host_test(board_link_nodes NO_TEST
    SOURCES unit/board_link/nodes_test.cpp
    LINK app_board_link platform_mock)
foreach(scenario
        gimbal_power_on gimbal_forward gimbal_input_timeout gimbal_clamp gimbal_injection gimbal_mirror
        chassis_forward chassis_silent chassis_state chassis_groups reject)
    add_test(NAME board_link_nodes_${scenario} COMMAND test_board_link_nodes ${scenario})
endforeach()
# 遥控最小版：SBUS → safety.stop。topic 只能有一个发布者，场景按参数分进程运行。
host_test(remote NO_TEST
    SOURCES unit/remote/remote_test.cpp
    LINK app_remote platform_mock)
target_compile_definitions(test_remote PRIVATE
    SBUS_CAPTURE_PATH="${PROJECT_SOURCE_DIR}/test/data/sbus/static_20261221.txt")
foreach(scenario input reject frame_lost lost_burst out_of_range capture_burst capture_bytes stale_wrap)
    add_test(NAME remote_${scenario} COMMAND test_remote ${scenario})
endforeach()
# 仲裁：remote.input、pc_link.control 与 gimbal.state 由测试发布，订阅 safety.stop、command.gimbal 与 command.chassis。
# topic 只能有一个发布者，场景按参数分进程运行。
host_test(arbiter NO_TEST
    SOURCES unit/command/arbiter_test.cpp
    LINK app_command platform_mock)
foreach(scenario
        run_baseline pc_direct_arm pc_direct_engage pc_direct_estop failsafe input_timeout auto_aim no_engage
        pc_invalid manual engage_range engage_wrap engage_jump toggle toggle_initial manual_clamp idle extrapolate
        chassis_drive chassis_modes spin_interlock spin_latch chassis_clamp chassis_disabled chassis_pc_direct chassis_lock heading_hold
        engage_without_fire arm_confirm pc_stale_wrap reject)
    add_test(NAME arbiter_${scenario} COMMAND test_arbiter ${scenario})
endforeach()
# PC 直控（调试）：没有遥控输入时仲裁也能在 100 ms 后放开安全门，关节随即可使能；关节由测试经 JointLink 扮演驱动。
host_test(arbiter_pc_direct
    SOURCES unit/command/pc_direct_test.cpp
    LINK app_command app_actuator platform_mock)
# 云台能力：两台达妙电机、CanBus、DmMotor、安全门都是真的，IMU 与 PC 目标由测试发布。
# topic 只能有一个发布者，场景按参数分进程运行。
host_test(fold_posture
    SOURCES unit/gimbal/fold_posture_test.cpp
    LINK app_gimbal)
# 云台单关节 LQR + ESO：接关节被控对象（摩擦、负载、一拍延迟、量化），按 FoldGimbal 的顺序 update → 限幅 → apply。
host_test(joint_lqr_eso NO_TEST
    SOURCES unit/gimbal/joint_lqr_eso_test.cpp
    LINK app_gimbal)
foreach(scenario step mismatch disturbance saturation retune friction invalid reset)
    add_test(NAME joint_lqr_eso_${scenario} COMMAND test_joint_lqr_eso ${scenario})
endforeach()
# 折叠云台能力：四个关节用 JointLink 直接接到假电机上，场景按参数分进程运行
host_test(fold_gimbal NO_TEST
    SOURCES unit/gimbal/fold_gimbal_test.cpp
    LINK app_gimbal driver_motor_dji platform_mock)
foreach(scenario enable gravity tilt spin_permitted stowed rate_limits tuning reject lqr feedback_loss uncalibrated
        excitation excitation_posture excitation_fold stall)
    add_test(NAME fold_gimbal_${scenario} COMMAND test_fold_gimbal ${scenario})
endforeach()
# 双 yaw 云台能力（哨兵）：三个关节用 JointLink 直接接到假电机上，场景按参数分进程运行
host_test(dual_yaw_gimbal NO_TEST
    SOURCES unit/gimbal/dual_yaw_gimbal_test.cpp
    LINK app_gimbal driver_motor_dji platform_mock)
foreach(scenario enable gravity tilt follow spin_permitted rate_limits approach_range tuning reject lqr
        feedback_loss uncalibrated excitation stall)
    add_test(NAME dual_yaw_gimbal_${scenario} COMMAND test_dual_yaw_gimbal ${scenario})
endforeach()
# 步兵整车的软件在环：协议回归只需 Python 标准库，完整物理仿真由 demo_infantry.py 驱动。
host_test(infantry_sil NO_TEST
    SOURCES sil/infantry_sil.cpp
    LINK app_command app_remote app_gimbal app_chassis app_board_link app_actuator lib_estimate driver_motor_dji
         platform_mock)
host_test(infantry_force SOURCES sil/force_test.cpp LINK app_chassis lib_estimate platform_mock)
find_package(Python3 QUIET COMPONENTS Interpreter)
if(Python3_Interpreter_FOUND)
    add_test(NAME infantry_sil_chassis COMMAND "${Python3_EXECUTABLE}"
        "${CMAKE_CURRENT_SOURCE_DIR}/sil/chassis_test.py" "$<TARGET_FILE:test_infantry_sil>")
    add_test(NAME infantry_sil_params COMMAND "${Python3_EXECUTABLE}"
        "${PROJECT_SOURCE_DIR}/tool/robot_model/export_chassis.py" --check)
    add_test(NAME infantry_sil_remote COMMAND "${Python3_EXECUTABLE}"
        "${CMAKE_CURRENT_SOURCE_DIR}/sil/infantry_remote_test.py" "$<TARGET_FILE:test_infantry_sil>")
    add_test(NAME infantry_sil_link COMMAND "${Python3_EXECUTABLE}"
        "${CMAKE_CURRENT_SOURCE_DIR}/sil/infantry_link_test.py" "$<TARGET_FILE:test_infantry_sil>")
endif()
# 哨兵整车的软件在环：协议回归只需 Python 标准库，完整物理仿真由 demo_sentry.py 驱动。
host_test(sentry_sil NO_TEST
    SOURCES sil/sentry_sil.cpp
    LINK app_command app_remote app_gimbal app_chassis app_board_link app_actuator driver_motor_dji platform_mock)
if(Python3_Interpreter_FOUND)
    add_test(NAME sentry_sil_protocol COMMAND "${Python3_EXECUTABLE}"
        "${CMAKE_CURRENT_SOURCE_DIR}/sil/sentry_sil_test.py" "$<TARGET_FILE:test_sentry_sil>")
    add_test(NAME sentry_sil_remote COMMAND "${Python3_EXECUTABLE}"
        "${CMAKE_CURRENT_SOURCE_DIR}/sil/sentry_remote_test.py" "$<TARGET_FILE:test_sentry_sil>")
    add_test(NAME sentry_sil_link COMMAND "${Python3_EXECUTABLE}"
        "${CMAKE_CURRENT_SOURCE_DIR}/sil/sentry_link_test.py" "$<TARGET_FILE:test_sentry_sil>")
endif()
host_test(gimbal NO_TEST
    SOURCES unit/gimbal/gimbal_test.cpp
    LINK app_gimbal app_actuator driver_motor_dm platform_mock)
foreach(scenario
        settling locked enable track estop fault attitude_timeout command_timeout pitch_limit yaw_limit
        yaw_limit_wide pitch_feedforward enable_timeout attitude_ahead attitude_gap yaw_cross_pi
        manual_rate manual_clamp manual_drop fault_beats_drop absolute_rate_limit state mode_switch reject
        capture capture_off tuning tuning_reject tuning_idle acceleration_smoothing acceleration_clamp)
    add_test(NAME gimbal_${scenario} COMMAND test_gimbal ${scenario})
endforeach()
# 通用数学：角度回绕与连续角度
host_test(basic_math
    SOURCES unit/math/basic_math_test.cpp
    LINK utils_math)
# 云台的单轴串级：被控对象写在测试里（J·ω̇ = τ − b·ω − 摩擦 − 重力），不碰关节与 topic
host_test(axis_loop
    SOURCES unit/gimbal/axis_loop_test.cpp
    LINK app_gimbal)

# ---- 参数服务（middleware_param）：字段表、组、登记表、Flash 存储 ----
host_test(param_fields
    SOURCES unit/param/field_test.cpp
    LINK middleware_param)
host_test(param_group
    SOURCES unit/param/group_test.cpp
    LINK middleware_param platform_mock)
host_test(param_registry
    SOURCES unit/param/registry_test.cpp
    LINK middleware_param platform_mock)
# 保存、掉电重启、写满压缩、不认识的键、遇忙、作废、载入被拒（mock 的 4 KB 区）
host_test(param_store
    SOURCES unit/param/store_test.cpp
    LINK middleware_param platform_mock)
# CRC-32/ISO-HDLC：标准 check 值与分段计算
host_test(crc32
    SOURCES unit/crc/crc32_test.cpp
    LINK utils_crc)
# 组合流程：登记表 + 云台能力 + mock 的区（改参数 → 生效 → 保存 → 模拟重启 → 载入 → 第一拍生效）
host_test(param_gimbal
    SOURCES unit/param/param_gimbal_test.cpp
    LINK app_gimbal platform_mock)
# 同上，底盘：103 项字段表、真的 chassis::SwerveChassis、录制缓冲照旧
host_test(param_chassis
    SOURCES unit/param/param_chassis_test.cpp
    LINK app_chassis platform_mock)

# 录制缓冲：开始、抽样、录满、中途重来、没有缓冲时不录
host_test(record
    SOURCES unit/record/recorder_test.cpp
    LINK middleware_record)

# ---- 新能力加在这一行之前（tool/scaffold/new_capability.py 按它定位） ----

# ---- 架构断言：通用电机头不得引用具体电机协议或驱动 ----
# 能力只用关节 Joint，所以 joint.hpp 不能知道品牌。清单显式列出，
# 任一文件缺失即报错，提醒搬迁时同步更新；文件改动后会自动重新配置。
# 阶段 A 重建底盘、云台等能力时，把只用关节的能力头也加进来。
set(MOTOR_BOUNDARY_FILES
    "${PROJECT_SOURCE_DIR}/src/driver/motor/joint.hpp"
    "${PROJECT_SOURCE_DIR}/app/gimbal/gimbal.hpp"
    "${PROJECT_SOURCE_DIR}/app/chassis/chassis.hpp")
foreach(source IN LISTS MOTOR_BOUNDARY_FILES)
    if(NOT EXISTS "${source}")
        message(FATAL_ERROR "边界检查清单中的文件不存在：${source}")
    endif()
    file(READ "${source}" body)
    # 类名与文件名都要拦：DjiEsc、DjiMotor、dji_esc.hpp、dji_motor.hpp、达妙的 DmEsc、DmMotor 等。
    if(body MATCHES "DjiEsc|DjiMotorAdapter|DjiMotorBackend|dji_esc|dji_motor\\.(hpp|cpp)|dji_motor_adapter|DmEsc|DmMotor|dm_esc|dm_motor")
        message(FATAL_ERROR "具体电机实现泄漏到 ${source}")
    endif()
endforeach()
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${MOTOR_BOUNDARY_FILES})

# ---- 编译期断言 ----
# 预期编译失败是验收内容，不是工程错误。每次配置都重新检查，不沿用缓存结果。
include(CheckCXXSourceCompiles)
set(CMAKE_REQUIRED_INCLUDES "${PROJECT_SOURCE_DIR}/src")

# check_compiles(<结果变量> <应能编译：TRUE|FALSE> <源码>)
function(check_compiles result should_compile code)
    unset(${result} CACHE)
    check_cxx_source_compiles("${code}" ${result})
    if(should_compile AND NOT ${result})
        message(FATAL_ERROR "应能编译却失败：${result}")
    elseif(NOT should_compile AND ${result})
        message(FATAL_ERROR "应被编译期拒绝却通过：${result}")
    endif()
endfunction()

# ---- 编译期断言：topic 的消息约束（规则 17） ----
# 消息必须可平凡拷贝，且不超过 MAX_MESSAGE_SIZE 字节；对照检查保证"被拒绝"来自这两条约束。
set(TOPIC_INCLUDE "#include <middleware/topic/topic.hpp>\n#include <array>\n#include <cstdint>")
function(check_topic_message result should_compile message_type)
    check_compiles(${result} ${should_compile}
        "${TOPIC_INCLUDE}
${message_type}
topic::Topic<Message> g_topic{\"check\"};
int main() {}")
endfunction()
check_topic_message(TOPIC_MAX_SIZE_COMPILES TRUE
    "struct Message { std::array<std::uint8_t, topic::MAX_MESSAGE_SIZE> bytes; };")
check_topic_message(TOPIC_OVERSIZED_COMPILES FALSE
    "struct Message { std::array<std::uint8_t, topic::MAX_MESSAGE_SIZE + 1U> bytes; };")
check_topic_message(TOPIC_NON_TRIVIAL_COMPILES FALSE
    "struct Message { Message() = default; Message(const Message &) {} std::uint32_t value; };")

# ---- 编译期断言：参数字段表（src/middleware/param/field.hpp） ----
# 每一项都应该是"编不过"：漏字段、两项同偏移、偏移不对齐、名字重复、名字带大写。
set(PARAM_FIELD_INCLUDE
    "#include <middleware/param/field.hpp>\n#include <array>\n#include <cstddef>\n#include <cstdint>")
set(PARAM_FIELD_SAMPLE
    "struct Sample { float first; float second; };")
check_compiles(PARAM_FIELDS_MISSING_COMPILES FALSE
    "${PARAM_FIELD_INCLUDE}
${PARAM_FIELD_SAMPLE}
constexpr std::array<param::Field, 1> FIELDS{{
    {\"first\", param::FieldType::FLOAT, offsetof(Sample, first)},
}};
static_assert(param::check_fields<Sample>(FIELDS), \"字段表要覆盖每个字段\");
int main() {}")
check_compiles(PARAM_FIELDS_SAME_OFFSET_COMPILES FALSE
    "${PARAM_FIELD_INCLUDE}
${PARAM_FIELD_SAMPLE}
constexpr std::array<param::Field, 2> FIELDS{{
    {\"first\", param::FieldType::FLOAT, offsetof(Sample, first)},
    {\"second\", param::FieldType::FLOAT, offsetof(Sample, first)},
}};
static_assert(param::check_fields<Sample>(FIELDS), \"偏移不能重复\");
int main() {}")
check_compiles(PARAM_FIELDS_UNALIGNED_COMPILES FALSE
    "${PARAM_FIELD_INCLUDE}
${PARAM_FIELD_SAMPLE}
constexpr std::array<param::Field, 2> FIELDS{{
    {\"first\", param::FieldType::FLOAT, 0U},
    {\"second\", param::FieldType::FLOAT, 2U},
}};
static_assert(param::check_fields<Sample>(FIELDS), \"偏移要按 4 字节对齐\");
int main() {}")
check_compiles(PARAM_FIELDS_DUPLICATE_NAME_COMPILES FALSE
    "${PARAM_FIELD_INCLUDE}
${PARAM_FIELD_SAMPLE}
constexpr std::array<param::Field, 2> FIELDS{{
    {\"first\", param::FieldType::FLOAT, offsetof(Sample, first)},
    {\"first\", param::FieldType::FLOAT, offsetof(Sample, second)},
}};
static_assert(param::check_fields<Sample>(FIELDS), \"名字不能重复\");
int main() {}")
check_compiles(PARAM_FIELDS_UPPERCASE_COMPILES FALSE
    "${PARAM_FIELD_INCLUDE}
${PARAM_FIELD_SAMPLE}
constexpr std::array<param::Field, 2> FIELDS{{
    {\"First\", param::FieldType::FLOAT, offsetof(Sample, first)},
    {\"second\", param::FieldType::FLOAT, offsetof(Sample, second)},
}};
static_assert(param::check_fields<Sample>(FIELDS), \"名字只能用小写字母、数字与 _ . [ ]\");
int main() {}")
