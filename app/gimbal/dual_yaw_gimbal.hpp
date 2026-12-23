#ifndef GIMBAL_DUAL_YAW_GIMBAL_HPP
#define GIMBAL_DUAL_YAW_GIMBAL_HPP

#include "driver/motor/joint.hpp"
#include "gimbal/axis_loop.hpp"
#include "gimbal/joint_excitation.hpp"
#include "gimbal/joint_lqr_eso.hpp"
#include "gimbal/stall_guard.hpp"
#include "gimbal/yaw_split.hpp"
#include "hal/os/clock.hpp"
#include "lib/kinematics/serial_chain.hpp"
#include "middleware/param/field.hpp"
#include "middleware/param/group.hpp"
#include "middleware/record/recorder.hpp"
#include "middleware/topic/topic.hpp"
#include "topics/command.hpp"
#include "topics/gimbal.hpp"
#include "topics/imu.hpp"
#include "utils/math/vector3.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

namespace gimbal
{

/**
 * @brief 双 yaw 云台能力：大 yaw、小 yaw、pitch 三个关节，按世界系瞄准（哨兵；折叠云台去掉折叠）。
 *
 * - 输入：`imu.attitude`（板载 IMU，与大 yaw 固连：当作大 yaw 系 → 世界系的姿态）、`command.gimbal`（仲裁给的
 *   瞄准）、`command.chassis`（仲裁批准的底盘模式）；输出：三个关节的力矩（`JointMode::TORQUE`）。
 * - 状态机：DISABLED → ENABLING → RUNNING。姿态无效、还在 SETTLING 或过期、关节不可用或故障、出力中掉了一路，
 *   三个一起撤销；进入 RUNNING 时大小 yaw 的分配按当时的测量复位，控制律清零，瞄准目标取当前枪管指向，
 *   所以一使能不会甩。ENABLING 超时回 DISABLED 并计数。
 * - 换算（外挂陀螺仪接入前，枪管指向由 IMU 加编码器推出）：
 *   - 底盘世界系 yaw = 大 yaw 系 yaw − 大 yaw 关节角，角速度 = 世界系 z 角速度 − 大 yaw 关节角速度；
 *   - 重力前馈的重力方向：世界系重力转到大 yaw 系，再绕 z 转大 yaw 关节角回到底盘系；
 *   - 枪管世界系 yaw ≈ 大 yaw 系 yaw + 小 yaw；俯仰（低头为正）= 大 yaw 系沿枪管水平方向的倾角 + pitch；
 *   - pitch 关节目标 = 世界系俯仰目标 − 倾角，钳到 `pitch_range`，底盘倾斜时仍按世界系瞄。
 * - 大小 yaw 的分配（跟随窗口、大 yaw 目标曲线、小 yaw 补偿）由 `YawSplit` 算；小 yaw 钳到 `small_yaw_range`。
 * - 目标：世界系 yaw、pitch。HOLD 不变；RATE 每份新姿态积分，yaw 目标离枪管当前指向不超过 `maximum_yaw_lead_rad`
 *  （大 yaw 等底盘时不越积越多）；ABSOLUTE 朝指令目标平滑，每拍最多走 `maximum_target_rate × dt`。
 *   pitch 被范围钳住时把钳完的值写回（摇杆一直推也不积分饱和），这一拍不加 pitch 前馈。pitch 目标往范围端点走时
 *   按剩余距离与 `pitch_deceleration_rad_per_second2` 提前减速（`approach_range`），被限速时同样写回。
 * - 出力：每个关节一个控制律（关节空间，按编码器与电机的角速度反馈），加 `SerialChain` 算的重力前馈，
 *   钳到 `torque_limit_newton_meter`（不超过关节能力）。控制律按 `law[i]` 选：0 是 `AxisLoop`（串级 PID），
 *   1 是 `JointLqrEso`（LQR + ESO，b₀ 取 `inertia` 里这个关节的等效惯量）。在线切换的那一拍清掉新控制律的状态。
 *   这一轮没有新姿态时不重复积分，重发上一拍的力矩。
 * - 卡滞：每个关节一个 `StallGuard`（判据见那里）。判为卡滞后目标停在卡住的位置、不再顶着力矩上限，
 *   pitch 的世界系目标同时写回；往回推就解除，重新使能、激励结束时也解除。`Report::stalled` 与 `stall_count` 可看。
 * - 观测：每轮发布 `gimbal.state`：yaw 关节是大 yaw（底盘跟随把它拉向 0）；`spin_permitted` 与 `follow_permitted`
 *   在正在出力时为真（没有折叠，不用等形态）。
 * - 调试接口：三个控制律的参数是 `param::Group<Tunable>`，下一份新姿态时统一检查、统一生效，无效时整块拒绝。
 *
 * @note 在拥有这条 CAN 总线的任务里使用（收 → 仲裁 → 算 → 安全门 → 发）。能力零 RTOS。
 * @note `init()` 要用到关节的最大力矩，组合根里品牌驱动的 `init()`（把关节接上）必须排在前面。
 */
class DualYawGimbal final
{
  public:
    /** 关节下标：参数、测量与诊断都按这个顺序。 */
    enum Joint : std::size_t
    {
        BIG_YAW = 0U,
        SMALL_YAW = 1U,
        PITCH = 2U
    };
    static constexpr std::size_t JOINT_COUNT{3U};
    using Chain = kinematics::SerialChain<JOINT_COUNT>;

    enum class Mode : std::uint8_t
    {
        DISABLED = 0U, // 三个环清零，不请求出力
        ENABLING = 1U, // 已请求出力，等三个关节都确认
        RUNNING = 2U   // 出力
    };

    /** 最近一次回 DISABLED 的原因，调试器里看。 */
    enum class DisableReason : std::uint8_t
    {
        NONE = 0U,
        IMU_INVALID = 1U,         // 还没有姿态，或姿态解算无效
        IMU_SETTLING = 2U,        // 上电取零偏中（yaw 零点未定）
        IMU_STALE = 3U,           // 姿态超过 attitude_timeout_us 没更新
        JOINT_UNAVAILABLE = 4U,   // 关节不可用：安全门锁住、驱动没就绪
        JOINT_FAULT = 5U,         // 关节报故障
        JOINT_DROPPED = 6U,       // 出力中有一路掉了
        ENABLE_TIMEOUT = 7U,      // ENABLING 超时没确认
        COMMAND_REJECTED = 8U,    // 力矩指令被关节拒绝
        MEASUREMENT_INVALID = 9U, // 换算出来的测量非有限
        JOINT_OFFLINE = 10U,      // 有关节没收到过反馈，或反馈断了：角度不可信，不能闭环
        UNCALIBRATED = 11U        // 参数里关节的方向与零点还没标定（Parameters::joints_calibrated）
    };

    /** 每个关节用哪种控制律（Tunable::law 的取值）。 */
    enum class Law : std::uint32_t
    {
        PID = 0U,    // AxisLoop：角度 P → 角速度 PI
        LQR_ESO = 1U // JointLqrEso
    };

    struct Range
    {
        float minimum_rad;
        float maximum_rad;
    };

    /**
     * 可在线调的部分（全部 32 位）：三个关节两种控制律的参数与选择，关节顺序是 大 yaw、小 yaw、pitch。
     * PID 的参数按关节名分开，LQR + ESO 的参数与选择按下标。
     */
    struct Tunable
    {
        AxisLoop::Parameters big_yaw;
        AxisLoop::Parameters small_yaw;
        AxisLoop::Parameters pitch;
        std::array<std::uint32_t, JOINT_COUNT> law; // Law 的数值
        std::array<JointLqrEso::Parameters, JOINT_COUNT> lqr;
    };

    /** 可调字段表：偏移用 offsetof，数组下标与嵌套成员可以直接写进 offsetof。 */
    static constexpr std::array<param::Field, JOINT_COUNT * 18U> TUNABLE_FIELDS{{
        {"big_yaw.angle.kp", param::FieldType::FLOAT, offsetof(Tunable, big_yaw.angle.kp)},
        {"big_yaw.angle.ki", param::FieldType::FLOAT, offsetof(Tunable, big_yaw.angle.ki)},
        {"big_yaw.angle.integral_limit", param::FieldType::FLOAT, offsetof(Tunable, big_yaw.angle.integral_limit)},
        {"big_yaw.angle.output_limit", param::FieldType::FLOAT, offsetof(Tunable, big_yaw.angle.output_limit)},
        {"big_yaw.rate.kp", param::FieldType::FLOAT, offsetof(Tunable, big_yaw.rate.kp)},
        {"big_yaw.rate.ki", param::FieldType::FLOAT, offsetof(Tunable, big_yaw.rate.ki)},
        {"big_yaw.rate.integral_limit", param::FieldType::FLOAT, offsetof(Tunable, big_yaw.rate.integral_limit)},
        {"big_yaw.rate.output_limit", param::FieldType::FLOAT, offsetof(Tunable, big_yaw.rate.output_limit)},
        {"small_yaw.angle.kp", param::FieldType::FLOAT, offsetof(Tunable, small_yaw.angle.kp)},
        {"small_yaw.angle.ki", param::FieldType::FLOAT, offsetof(Tunable, small_yaw.angle.ki)},
        {"small_yaw.angle.integral_limit", param::FieldType::FLOAT, offsetof(Tunable, small_yaw.angle.integral_limit)},
        {"small_yaw.angle.output_limit", param::FieldType::FLOAT, offsetof(Tunable, small_yaw.angle.output_limit)},
        {"small_yaw.rate.kp", param::FieldType::FLOAT, offsetof(Tunable, small_yaw.rate.kp)},
        {"small_yaw.rate.ki", param::FieldType::FLOAT, offsetof(Tunable, small_yaw.rate.ki)},
        {"small_yaw.rate.integral_limit", param::FieldType::FLOAT, offsetof(Tunable, small_yaw.rate.integral_limit)},
        {"small_yaw.rate.output_limit", param::FieldType::FLOAT, offsetof(Tunable, small_yaw.rate.output_limit)},
        {"pitch.angle.kp", param::FieldType::FLOAT, offsetof(Tunable, pitch.angle.kp)},
        {"pitch.angle.ki", param::FieldType::FLOAT, offsetof(Tunable, pitch.angle.ki)},
        {"pitch.angle.integral_limit", param::FieldType::FLOAT, offsetof(Tunable, pitch.angle.integral_limit)},
        {"pitch.angle.output_limit", param::FieldType::FLOAT, offsetof(Tunable, pitch.angle.output_limit)},
        {"pitch.rate.kp", param::FieldType::FLOAT, offsetof(Tunable, pitch.rate.kp)},
        {"pitch.rate.ki", param::FieldType::FLOAT, offsetof(Tunable, pitch.rate.ki)},
        {"pitch.rate.integral_limit", param::FieldType::FLOAT, offsetof(Tunable, pitch.rate.integral_limit)},
        {"pitch.rate.output_limit", param::FieldType::FLOAT, offsetof(Tunable, pitch.rate.output_limit)},
        {"big_yaw.law", param::FieldType::UINT32, offsetof(Tunable, law) + 0U * sizeof(std::uint32_t)},
        {"small_yaw.law", param::FieldType::UINT32, offsetof(Tunable, law) + 1U * sizeof(std::uint32_t)},
        {"pitch.law", param::FieldType::UINT32, offsetof(Tunable, law) + 2U * sizeof(std::uint32_t)},
        {"big_yaw.lqr.angle_gain",
         param::FieldType::FLOAT,
         offsetof(Tunable, lqr) + 0U * sizeof(JointLqrEso::Parameters) + offsetof(JointLqrEso::Parameters, angle_gain)},
        {"big_yaw.lqr.rate_gain",
         param::FieldType::FLOAT,
         offsetof(Tunable, lqr) + 0U * sizeof(JointLqrEso::Parameters) + offsetof(JointLqrEso::Parameters, rate_gain)},
        {"big_yaw.lqr.maximum_rate",
         param::FieldType::FLOAT,
         offsetof(Tunable, lqr) + 0U * sizeof(JointLqrEso::Parameters) +
             offsetof(JointLqrEso::Parameters, maximum_rate)},
        {"big_yaw.lqr.observer_bandwidth",
         param::FieldType::FLOAT,
         offsetof(Tunable, lqr) + 0U * sizeof(JointLqrEso::Parameters) +
             offsetof(JointLqrEso::Parameters, observer_bandwidth)},
        {"big_yaw.lqr.inertia_scale",
         param::FieldType::FLOAT,
         offsetof(Tunable, lqr) + 0U * sizeof(JointLqrEso::Parameters) +
             offsetof(JointLqrEso::Parameters, inertia_scale)},
        {"big_yaw.lqr.compensation_gain",
         param::FieldType::FLOAT,
         offsetof(Tunable, lqr) + 0U * sizeof(JointLqrEso::Parameters) +
             offsetof(JointLqrEso::Parameters, compensation_gain)},
        {"big_yaw.lqr.compensation_limit",
         param::FieldType::FLOAT,
         offsetof(Tunable, lqr) + 0U * sizeof(JointLqrEso::Parameters) +
             offsetof(JointLqrEso::Parameters, compensation_limit)},
        {"big_yaw.lqr.friction_newton_meter",
         param::FieldType::FLOAT,
         offsetof(Tunable, lqr) + 0U * sizeof(JointLqrEso::Parameters) +
             offsetof(JointLqrEso::Parameters, friction_newton_meter)},
        {"big_yaw.lqr.friction_speed",
         param::FieldType::FLOAT,
         offsetof(Tunable, lqr) + 0U * sizeof(JointLqrEso::Parameters) +
             offsetof(JointLqrEso::Parameters, friction_speed)},
        {"small_yaw.lqr.angle_gain",
         param::FieldType::FLOAT,
         offsetof(Tunable, lqr) + 1U * sizeof(JointLqrEso::Parameters) + offsetof(JointLqrEso::Parameters, angle_gain)},
        {"small_yaw.lqr.rate_gain",
         param::FieldType::FLOAT,
         offsetof(Tunable, lqr) + 1U * sizeof(JointLqrEso::Parameters) + offsetof(JointLqrEso::Parameters, rate_gain)},
        {"small_yaw.lqr.maximum_rate",
         param::FieldType::FLOAT,
         offsetof(Tunable, lqr) + 1U * sizeof(JointLqrEso::Parameters) +
             offsetof(JointLqrEso::Parameters, maximum_rate)},
        {"small_yaw.lqr.observer_bandwidth",
         param::FieldType::FLOAT,
         offsetof(Tunable, lqr) + 1U * sizeof(JointLqrEso::Parameters) +
             offsetof(JointLqrEso::Parameters, observer_bandwidth)},
        {"small_yaw.lqr.inertia_scale",
         param::FieldType::FLOAT,
         offsetof(Tunable, lqr) + 1U * sizeof(JointLqrEso::Parameters) +
             offsetof(JointLqrEso::Parameters, inertia_scale)},
        {"small_yaw.lqr.compensation_gain",
         param::FieldType::FLOAT,
         offsetof(Tunable, lqr) + 1U * sizeof(JointLqrEso::Parameters) +
             offsetof(JointLqrEso::Parameters, compensation_gain)},
        {"small_yaw.lqr.compensation_limit",
         param::FieldType::FLOAT,
         offsetof(Tunable, lqr) + 1U * sizeof(JointLqrEso::Parameters) +
             offsetof(JointLqrEso::Parameters, compensation_limit)},
        {"small_yaw.lqr.friction_newton_meter",
         param::FieldType::FLOAT,
         offsetof(Tunable, lqr) + 1U * sizeof(JointLqrEso::Parameters) +
             offsetof(JointLqrEso::Parameters, friction_newton_meter)},
        {"small_yaw.lqr.friction_speed",
         param::FieldType::FLOAT,
         offsetof(Tunable, lqr) + 1U * sizeof(JointLqrEso::Parameters) +
             offsetof(JointLqrEso::Parameters, friction_speed)},
        {"pitch.lqr.angle_gain",
         param::FieldType::FLOAT,
         offsetof(Tunable, lqr) + 2U * sizeof(JointLqrEso::Parameters) + offsetof(JointLqrEso::Parameters, angle_gain)},
        {"pitch.lqr.rate_gain",
         param::FieldType::FLOAT,
         offsetof(Tunable, lqr) + 2U * sizeof(JointLqrEso::Parameters) + offsetof(JointLqrEso::Parameters, rate_gain)},
        {"pitch.lqr.maximum_rate",
         param::FieldType::FLOAT,
         offsetof(Tunable, lqr) + 2U * sizeof(JointLqrEso::Parameters) +
             offsetof(JointLqrEso::Parameters, maximum_rate)},
        {"pitch.lqr.observer_bandwidth",
         param::FieldType::FLOAT,
         offsetof(Tunable, lqr) + 2U * sizeof(JointLqrEso::Parameters) +
             offsetof(JointLqrEso::Parameters, observer_bandwidth)},
        {"pitch.lqr.inertia_scale",
         param::FieldType::FLOAT,
         offsetof(Tunable, lqr) + 2U * sizeof(JointLqrEso::Parameters) +
             offsetof(JointLqrEso::Parameters, inertia_scale)},
        {"pitch.lqr.compensation_gain",
         param::FieldType::FLOAT,
         offsetof(Tunable, lqr) + 2U * sizeof(JointLqrEso::Parameters) +
             offsetof(JointLqrEso::Parameters, compensation_gain)},
        {"pitch.lqr.compensation_limit",
         param::FieldType::FLOAT,
         offsetof(Tunable, lqr) + 2U * sizeof(JointLqrEso::Parameters) +
             offsetof(JointLqrEso::Parameters, compensation_limit)},
        {"pitch.lqr.friction_newton_meter",
         param::FieldType::FLOAT,
         offsetof(Tunable, lqr) + 2U * sizeof(JointLqrEso::Parameters) +
             offsetof(JointLqrEso::Parameters, friction_newton_meter)},
        {"pitch.lqr.friction_speed",
         param::FieldType::FLOAT,
         offsetof(Tunable, lqr) + 2U * sizeof(JointLqrEso::Parameters) +
             offsetof(JointLqrEso::Parameters, friction_speed)},
    }};

    /** 来自 profile 的参数（params.hpp）。 */
    struct Parameters
    {
        Tunable tunable;
        std::array<float, JOINT_COUNT> inertia; // 等效惯量（kg·m²，含转子），LQR + ESO 的 b₀ = 1/(修正系数 × J)
        YawSplit::Parameters yaw_split;
        Range small_yaw_range; // 小 yaw 行程（关节角），要含 0
        Range pitch_range;     // pitch 关节范围，低头为正
        float pitch_deceleration_rad_per_second2; // pitch 目标往范围端点走时按这个减速度提前减速，到端点速度为零
        StallGuard::Parameters stall;                             // 关节卡滞判定，三个关节共用
        Chain::Config chain;                                      // 关节顺序同上；基座是底盘系
        std::array<float, JOINT_COUNT> torque_limit_newton_meter; // 关节侧，不超过关节的 maximum_torque_newton_meter()
        float maximum_target_rate;                                // rad/s，ABSOLUTE 平滑与 RATE 的角速度上限
        float maximum_yaw_lead_rad;                // RATE：yaw 目标最多领先枪管当前指向这么多
        hal::os::Microseconds attitude_timeout_us; // 姿态这么久没更新就停
        hal::os::Microseconds enable_timeout_us;   // ENABLING 这么久没确认就回 DISABLED
        hal::os::Microseconds command_timeout_us;  // 这么久收不到 command.gimbal 就按 HOLD
        // 关节的方向与零点已按实车标定（tool/debug/joint_calibrate.py）。false 时一直不出力，报 UNCALIBRATED：
        // 占位的零点下关节角是错的，一放开安全门，各关节就会被拉向错误的目标、撞限位
        bool joints_calibrated;
    };

    /** 辨识与调参用的录制：一条对应一份新姿态。 */
    using CaptureSample = JointCaptureSample<JOINT_COUNT>;

    /** 组合根注入：三个关节（顺序同上）与参数。 */
    struct Config
    {
        std::array<device::Joint *, JOINT_COUNT> joints;
        Parameters parameters;
        CaptureSample *capture_buffer{nullptr}; // 辨识用的录制缓冲；nullptr 或容量 0 表示不录
        std::size_t capture_capacity{0U};       // 缓冲能放多少条
    };

    /** 统计与诊断，调试器可读（只有运行 step() 的任务写）。 */
    struct Report
    {
        Mode mode;
        DisableReason last_disable_reason;
        DisableReason output_stop_reason; // 从出力状态掉出来那一刻的原因，保留到下次使能
        topics::imu::State imu_state;
        bool attitude_valid;
        hal::os::Microseconds last_attitude_us;
        topics::command::GimbalMode command;
        topics::command::ChassisMode chassis; // 仲裁批准的底盘模式（交给大小 yaw 分配的那一份）
        // 换算出来的量
        float chassis_yaw_rad;  // 底盘世界系 yaw
        float chassis_yaw_rate; // rad/s
        float tilt_rad;         // 大 yaw 系沿枪管水平方向的倾角，低头为正
        float barrel_yaw_rad;   // 枪管世界系 yaw，回绕在 (−π, π]
        float barrel_pitch_rad; // 枪管世界系俯仰，低头为正
        float yaw_target_rad;   // 世界系瞄准目标
        float pitch_target_rad;
        float follow_bound_rad;
        bool spin_permitted;
        // 关节（顺序同上）
        std::array<float, JOINT_COUNT> joint_rad;
        std::array<float, JOINT_COUNT> joint_target_rad;
        std::array<float, JOINT_COUNT> torque_newton_meter;  // 实际下发的力矩
        std::array<float, JOINT_COUNT> gravity_newton_meter; // 其中的重力前馈
        std::array<float, JOINT_COUNT> compensation_newton_meter; // 控制律抵消扰动多给的力矩（PID 是积分项）
        std::array<float, JOINT_COUNT> disturbance; // LQR + ESO 的总扰动估计 f̂（rad/s²），PID 时为 0
        std::array<std::uint32_t, JOINT_COUNT> law; // 生效的控制律
        std::array<bool, JOINT_COUNT> available;
        std::array<bool, JOINT_COUNT> online;
        std::array<bool, JOINT_COUNT> fault;
        std::array<bool, JOINT_COUNT> enabled;
        std::array<bool, JOINT_COUNT> stalled;              // 判为卡滞、目标停在卡住的位置
        std::array<std::uint32_t, JOINT_COUNT> stall_count; // 判为卡滞的次数
        std::uint32_t enable_failure_count;
    };

    [[nodiscard]] bool init(const Config &config) noexcept;
    void step(hal::os::Microseconds now) noexcept;

    [[nodiscard]] const Report &report() const noexcept
    {
        return report_;
    }

    /** 单关节激励与录制：调试器直接写它们的控制块，测试与软件在环经这里。 */
    [[nodiscard]] JointExcitation &excitation() noexcept
    {
        return excitation_;
    }
    [[nodiscard]] record::Recorder<CaptureSample> &capture() noexcept
    {
        return capture_;
    }

    /** 可调参数组：组合根登记用，测试也经它改参数。 */
    [[nodiscard]] param::Group<Tunable> &parameters() noexcept
    {
        return parameters_;
    }

  private:
    /** 按关节下标取 Tunable 里那一份控制律参数。 */
    [[nodiscard]] static const AxisLoop::Parameters &loop_parameters(const Tunable &tunable,
                                                                     std::size_t joint) noexcept;
    /** 配一个关节的 LQR + ESO：没配过就 init()，配过就 retune()。required 为假时无效参数不算错。 */
    [[nodiscard]] static bool
    tune_lqr(JointLqrEso &loop, const JointLqrEso::Parameters &parameters, bool required) noexcept;

    /** 从姿态与关节换算出来的一份测量。 */
    struct Derived
    {
        std::array<float, JOINT_COUNT> angle_rad;
        std::array<float, JOINT_COUNT> rate;
        float chassis_yaw_rad;
        float chassis_yaw_rate;
        math::Vector3 gravity; // 底盘系，m/s²
        float tilt_rad;
        float barrel_yaw_rad;
        float barrel_pitch_rad;
        float barrel_yaw_rate;
        float barrel_pitch_rate;
        bool valid;
    };

    [[nodiscard]] bool read_inputs(hal::os::Microseconds now) noexcept;
    [[nodiscard]] Derived derive() const noexcept;
    [[nodiscard]] topics::command::GimbalMode current_command_mode(hal::os::Microseconds now) const noexcept;
    void apply_target(topics::command::GimbalMode command_mode, const Derived &derived) noexcept;
    [[nodiscard]] DisableReason stop_reason(hal::os::Microseconds now) const noexcept;
    [[nodiscard]] bool all_joints_enabled() const noexcept;
    [[nodiscard]] bool command_torque() noexcept;
    void enter_running(const Derived &derived) noexcept;
    void run(hal::os::Microseconds now, const Derived &derived) noexcept;
    /** 单关节激励：返回 true 表示这一拍由它接管（力矩已经写下去）。 */
    [[nodiscard]] bool run_excitation(const Derived &derived) noexcept;
    /** 三个关节闭环到给定的关节目标，加重力前馈与总限幅，写给关节。 */
    void drive(const std::array<float, JOINT_COUNT> &target_angle,
               const std::array<float, JOINT_COUNT> &target_rate,
               const Derived &derived) noexcept;
    void capture_sample(const Derived &derived) noexcept;
    void disable(DisableReason reason) noexcept;
    void finish(hal::os::Microseconds now, const Derived &derived) noexcept;
    void apply_parameters() noexcept;

    Config config_{};
    Report report_{};
    JointExcitation excitation_{};
    record::Recorder<CaptureSample> capture_{};
    std::array<AxisLoop, JOINT_COUNT> loops_{};
    std::array<StallGuard, JOINT_COUNT> stall_{};
    std::array<JointLqrEso, JOINT_COUNT> lqr_{};
    std::array<float, JOINT_COUNT> compensation_{};
    std::array<float, JOINT_COUNT> joint_target_rad_{};
    YawSplit yaw_split_{};
    float follow_bound_rad_{0.0F};
    Chain chain_{};

    topic::Subscriber<topics::imu::Attitude> attitude_{topics::imu::attitude};
    topic::Subscriber<topics::command::Gimbal> command_{topics::command::gimbal};
    topic::Subscriber<topics::command::Chassis> chassis_{topics::command::chassis};
    topic::Publisher<topics::gimbal::State> state_publisher_{};

    topics::imu::Attitude attitude_message_{};
    topics::command::Gimbal command_message_{};
    topics::command::ChassisMode chassis_mode_{topics::command::ChassisMode::DISABLED};
    hal::os::Microseconds attitude_received_us_{0U};
    hal::os::Microseconds attitude_timestamp_us_{0U};
    hal::os::Freshness command_fresh_{};  // 指令的新鲜度，超时锁存
    hal::os::Freshness attitude_fresh_{}; // 姿态的新鲜度，超时锁存
    float dt_seconds_{0.001F};
    bool has_attitude_{false};
    bool new_attitude_{false};
    bool excited_{false}; // 上一拍由单关节激励接管

    Mode mode_{Mode::DISABLED};
    DisableReason reason_{DisableReason::NONE};
    DisableReason output_stop_reason_{DisableReason::NONE};
    hal::os::Microseconds enable_start_us_{0U};
    float yaw_target_rad_{0.0F};
    float pitch_target_rad_{0.0F};
    float yaw_rate_feedforward_{0.0F};
    float pitch_rate_feedforward_{0.0F};
    std::array<float, JOINT_COUNT> torque_{};
    std::array<float, JOINT_COUNT> gravity_{};
    bool spin_permitted_{false};
    std::uint32_t enable_failure_count_{0U};
    bool initialized_{false};

    param::Group<Tunable> parameters_{TUNABLE_FIELDS};
};

// 字段表要覆盖 Tunable 的每个字段：漏一项、两项同偏移、偏移不对齐、名字重复都在编译期报出来
static_assert(param::check_fields<DualYawGimbal::Tunable>(DualYawGimbal::TUNABLE_FIELDS),
              "双 yaw 云台的字段表要覆盖 Tunable 的每个字段");

} // namespace gimbal

#endif // GIMBAL_DUAL_YAW_GIMBAL_HPP
