#ifndef CHASSIS_CHASSIS_HPP
#define CHASSIS_CHASSIS_HPP

#include "chassis/drive.hpp"
#include "driver/motor/joint.hpp"
#include "hal/os/clock.hpp"
#include "lib/control/pid.hpp"
#include "lib/kinematics/kinematics.hpp"
#include "middleware/topic/topic.hpp"
#include "topics/command.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

// 底盘能力：4 个车轮（M3508，CAN1）+ 4 个舵（GM6020，CAN2），两种出力方式。
//
// - 整车速度模式：读 command.chassis（云台系的 vx、vy、wz 与 θ、θ̇）→ Drive 换算与舵轮逆解 →
//   轮速度环、舵角度环；状态机 DISABLED → ALIGN → RUN，任何关节出问题都整车停。
// - 逐关节手动模式：调试器写 command_（力矩/转速/位置），整车模式让路（S1 标定用）。
//
// - 关节索引：0–3 车轮、4–7 舵，两个组都按 左上、左下、右下、右上（逆时针）排列，
//   与两条总线上的电调 ID 1–4 一一对应。
// - 能力零 RTOS，只提供 init()/step()；关节由组合根注入，能力不认识电机品牌与型号。
// - 上电默认不使能；整车模式还要参数里的 vehicle.enabled。安全门由组合根管。

namespace chassis
{

/**
 * @brief 底盘电机组。
 *
 * 每个关节三种模式：
 * - TORQUE：目标力矩（N·m）直通，按最大力矩钳位；
 * - SPEED：转速环（rad/s → N·m），目标按最大转速钳位；
 * - POSITION：角度环（rad → rad/s）串转速环，角度目标不钳位；
 * - 调试接口：在线调参块 `Tuning`，改完把 `sequence` 加 1，下一拍统一检查、统一生效。
 *
 * 失败与降级：未使能、反馈无效/离线、关节不可用、PID 拒绝计算、下发失败时该关节输出 0 并复位它的 PID，
 * 原因写在 report_ 的 status 里。非有限的目标或非法模式整条指令被拒，立即回不使能。
 */
class Chassis final
{
  public:
    static constexpr std::size_t WHEEL_COUNT{4U}; // 左上、左下、右下、右上
    static constexpr std::size_t STEER_COUNT{4U}; // 顺序与车轮一致
    static constexpr std::size_t JOINT_COUNT{WHEEL_COUNT + STEER_COUNT};

    enum class Mode : std::uint32_t
    {
        TORQUE = 0U,
        SPEED = 1U,
        POSITION = 2U
    };

    /** 底盘这一拍处于什么阶段。前三个取值与 topics::chassis::Phase 相同。 */
    enum class Phase : std::uint32_t
    {
        DISABLED = 0U, // 不出力
        ALIGN = 1U,    // 舵在对位，轮力矩 0
        RUN = 2U,
        MANUAL = 3U // 逐关节手动（调试器写 command_），整车模式让路
    };

    /** 一拍的录制，全是 32 位，导出成 CSV 给电脑上的工具。 */
    struct CaptureSample
    {
        hal::os::Microseconds time_us; // 这一拍的时刻
        std::uint32_t phase;           // Phase 的数值
        float vx;                      // 这一拍交给逆解的车体系速度（手动、DISABLED 时为 0）
        float vy;
        float wz;
        std::array<float, JOINT_COUNT> target;   // 同 report_.axes[i].target
        std::array<float, JOINT_COUNT> position; // 关节位置原值（舵是连续角，工具自己回绕）
        std::array<float, JOINT_COUNT> velocity;
        std::array<float, JOINT_COUNT> output; // 这一拍下发的力矩
    };
    static_assert(sizeof(CaptureSample) == 148U, "录制的一条必须是 37 个 32 位量");

    /** 录制的状态：调试器先写 decimation，再把 request 写成要录的条数。 */
    struct Capture
    {
        volatile std::uint32_t request{0U};    // 调试器写；开始录时清零
        volatile std::uint32_t decimation{0U}; // 每几拍录一条；0 按 1
        std::uint32_t count{0U};               // 这一次已录的条数
        std::uint32_t target{0U};              // 这一次要录的条数（不超过容量）
        std::uint32_t every{0U};               // 这一次实际的间隔（开始时锁存）
        std::uint32_t sequence{0U};            // 每开始一次加 1
    };

    /** 这个关节为什么在输出 0（或为什么在开环）。 */
    enum class AxisStatus : std::uint32_t
    {
        DISABLED = 0U,         // 未使能
        ACTIVE = 1U,           // 闭环正常
        FEEDBACK_INVALID = 2U, // 没有反馈、反馈无效或离线
        COMMAND_REJECTED = 3U, // 模式非法
        UNAVAILABLE = 4U,      // 关节不可用（没接驱动、被安全门禁止、没使能上）
        OUTPUT_FAILED = 5U,    // set_torque() 返回 false
        LOOP_FAILED = 6U       // PID 拒绝计算（内部数值问题）
    };

    /** 一个环的增益；output_limit 是该环输出的上限（转速环是 N·m，角度环是 rad/s）。 */
    struct Gains
    {
        float kp;
        float ki;
        float kd;
        float integral_limit;
        float output_limit;
    };

    /** 为什么整车模式不出力。取值与顺序都固定（调试器与测试按数值认）。 */
    enum class DisableReason : std::uint32_t
    {
        NONE = 0U,
        VEHICLE_OFF = 1U, // 参数里整车模式关着
        MANUAL = 2U,      // 手动模式占用
        NO_COMMAND = 3U,  // 还没收到过 command.chassis
        COMMAND_TIMEOUT = 4U,
        COMMAND_DISABLED = 5U,  // 指令模式是 DISABLED
        GATE_LOCKED = 6U,       // 有关节被安全门禁止
        JOINT_FAULT = 7U,       // 有关节离线、反馈无效或报故障
        JOINT_UNAVAILABLE = 8U, // 有关节不能使能（驱动没就绪）
        ENABLE_FAILED = 9U,
        DRIVE_FAILED = 10U, // Drive::update 返回 false
        OUTPUT_FAILED = 11U // set_torque 返回 false（驱动撤销了出力）
    };

    /** 整车模式的参数。 */
    struct VehicleParameters
    {
        std::uint32_t enabled;                    // 0：整车模式关着，1：开
        float align_tolerance_rad;                // 四个舵误差都不超过它，就从 ALIGN 进 RUN
        float steer_rate_feedforward;             // 舵速前馈系数，0 = 关
        hal::os::Microseconds command_timeout_us; // 这么久收不到 command.chassis 就停
    };

    /** 底盘参数；全部 32 位量，EmberProbe 可在线改。每个关节一组：轮与舵的电机、传动和负载不同。 */
    struct Parameters
    {
        std::array<Gains, JOINT_COUNT> speed;    // rad/s → N·m
        std::array<Gains, JOINT_COUNT> position; // rad → rad/s
        std::array<float, JOINT_COUNT> maximum_torque_newton_meter;
        std::array<float, JOINT_COUNT> maximum_speed_rad_per_second;
        float default_dt_seconds;
        Drive::Parameters drive;
        VehicleParameters vehicle;
    };

    /** 调试器写：改完字段把 sequence 加 1。 */
    struct Command
    {
        std::uint32_t sequence{0U};
        std::uint32_t enable{0U}; // 0/1
        std::array<std::uint32_t, JOINT_COUNT> mode{};
        std::array<float, JOINT_COUNT> target{}; // N·m / rad/s / rad
    };

    /** 调试器写：换参数，sequence 加 1；无效时 rejected_count 加 1，旧参数继续用。 */
    struct Tuning
    {
        std::uint32_t sequence{0U};
        std::uint32_t applied_sequence{0U};
        std::uint32_t rejected_count{0U};
        Parameters parameters{};
    };

    /**
     * @brief 功率钳位：每个关节的力矩上限（N·m）。改完把 sequence 加 1，下一拍生效。
     * 默认 1e6 = 不限制；以后功率模块按预算写这里（每拍或低频更新都可以）。
     * 无效值（非有限、<= 0）整块拒绝，rejected_count 加 1，旧值继续用。
     */
    struct Limit
    {
        std::uint32_t sequence{0U};
        std::uint32_t applied_sequence{0U};
        std::uint32_t rejected_count{0U};
        float torque_limit_newton_meter{1.0e6F};
    };

    struct AxisReport
    {
        AxisStatus status{AxisStatus::DISABLED};
        Mode mode{Mode::TORQUE};
        float target{0.0F};
        float position_rad{0.0F};
        float velocity_rad_per_second{0.0F};
        float torque_newton_meter{0.0F};
        float output_newton_meter{0.0F};
        float temperature_celsius{0.0F};
        std::uint32_t feedback_count{0U};
        bool online{false};
        bool feedback_valid{false};
        bool enabled{false};
    };

    /** 整车模式的报告（调试器可读）。不出力时，θ、目标、指令、舵误差与轮速清零。 */
    struct VehicleReport
    {
        DisableReason reason{DisableReason::VEHICLE_OFF}; // 这一拍为什么不出力（出力时 NONE）
        DisableReason stop_reason{DisableReason::NONE}; // 上次从 ALIGN/RUN 掉下来的原因，到下次进 ALIGN 前保留
        topics::command::ChassisMode mode{topics::command::ChassisMode::DISABLED}; // 最近收到的指令模式
        float yaw_joint_rad{0.0F};                                                 // 外推后的 θ
        kinematics::ChassisVelocity target{};                                      // 车体系，钳位后
        kinematics::ChassisVelocity command{};                                     // 车体系，交给逆解的
        std::array<float, STEER_COUNT> steer_error_rad{};                          // 回绕后的舵误差
        std::array<float, WHEEL_COUNT> wheel_rad_per_second{}; // 逆解给的轮速（乘 cos 之前）
        hal::os::Microseconds command_age_us{0U};              // 现在离收到最近一条指令（按收到时刻）
        hal::os::Microseconds align_duration_us{0U};           // 最近一次 ALIGN 用了多久
        std::uint32_t commands{0U};                            // 收到的 command.chassis 条数
        std::uint32_t enable_count{0U};                        // 进 ALIGN 的次数
        std::uint32_t drive_failures{0U};                      // Drive::update 失败的拍数
    };

    struct Report
    {
        Phase phase{Phase::DISABLED};
        kinematics::ChassisVelocity odometry{}; // 轮速里程计，车体系；任何关节反馈无效时为 0
        VehicleReport vehicle{};
        std::uint32_t applied_sequence{0U}; // 最近一条被接受的指令
        std::uint32_t rejected_count{0U};
        float torque_limit_newton_meter{0.0F};      // 这一拍生效的每关节力矩上限
        std::array<AxisReport, JOINT_COUNT> axes{}; // 0–3 车轮、4–7 舵
    };

    struct Config
    {
        std::array<device::Joint *, WHEEL_COUNT> wheels{};
        std::array<device::Joint *, STEER_COUNT> steers{};
        Parameters parameters{};
        CaptureSample *capture_buffer{nullptr}; // 录制缓冲；nullptr 或容量 0 表示不录
        std::size_t capture_capacity{0U};       // 缓冲能放多少条
    };

    [[nodiscard]] bool init(const Config &config) noexcept;

    /** 推进一个控制周期；dt 由相邻两次 step 的时刻差得到，非法时用 default_dt。 */
    void step(hal::os::Microseconds now) noexcept;

    /** 测试用：直接给一份指令（调试器走 command_ + sequence）。 */
    void request_command(const Command &command) noexcept;

    /** 测试用：直接换参数（调试器走 tuning_ + sequence）。 */
    [[nodiscard]] bool request_tuning(const Parameters &parameters) noexcept;

    /** 测试/功率模块用：设置每关节的力矩上限（调试器走 limit_ + sequence）。 */
    [[nodiscard]] bool request_limit(float torque_limit_newton_meter) noexcept;

    /** 请求录 count 条、每 decimation 拍一条（给测试用；板上是调试器直接写 capture()）。没有存储时无效。 */
    void request_capture(std::uint32_t count, std::uint32_t decimation) noexcept;

    [[nodiscard]] const Capture &capture() const noexcept
    {
        return capture_;
    }

    [[nodiscard]] const Limit &limit() const noexcept
    {
        return limit_;
    }

    [[nodiscard]] const Report &report() const noexcept
    {
        return report_;
    }

    [[nodiscard]] const Command &command() const noexcept
    {
        return command_;
    }

    [[nodiscard]] const Tuning &tuning() const noexcept
    {
        return tuning_;
    }

  private:
    struct AxisState
    {
        std::uint32_t feedback_count{0U};
        hal::os::Microseconds last_stamp_us{0U};
    };

    [[nodiscard]] device::Joint *joint_at(std::size_t index) const noexcept;
    [[nodiscard]] bool parameters_valid(const Parameters &parameters) const noexcept;
    [[nodiscard]] bool command_valid(const Command &command) const noexcept;
    [[nodiscard]] control::PID::Config pid_config(const Gains &gains, float default_dt) const noexcept;
    [[nodiscard]] bool init_pids(const Parameters &parameters) noexcept;
    [[nodiscard]] bool retune_pids(const Parameters &parameters) noexcept;
    [[nodiscard]] bool apply_tuning() noexcept;
    [[nodiscard]] bool apply_limit() noexcept;
    void disable_joints() noexcept;
    void record(hal::os::Microseconds now) noexcept;
    void manual_step(float dt) noexcept;
    void vehicle_step(hal::os::Microseconds now, float dt) noexcept;
    void update_odometry() noexcept;
    void stop(DisableReason reason) noexcept;
    [[nodiscard]] DisableReason blocked_reason(hal::os::Microseconds now) const noexcept;
    [[nodiscard]] float axis_output(std::size_t index, Mode mode, float target, float dt) noexcept;
    [[nodiscard]] float steer_output(std::size_t index, float error_rad, float feedforward, float dt) noexcept;

    std::array<device::Joint *, WHEEL_COUNT> wheels_{};
    std::array<device::Joint *, STEER_COUNT> steers_{};
    std::array<device::Joint *, JOINT_COUNT> joints_{};
    Parameters parameters_{};
    Command command_{};
    Command applied_{};
    Tuning tuning_{};
    Limit limit_{};
    Report report_{};
    float torque_limit_newton_meter_{1.0e6F};
    std::array<control::PID, JOINT_COUNT> speed_pid_{};
    std::array<control::PID, JOINT_COUNT> position_pid_{};
    std::array<AxisState, JOINT_COUNT> axes_{};
    std::array<std::uint32_t, JOINT_COUNT> applied_mode_{};
    std::uint32_t applied_sequence_{0U};
    Capture capture_{};
    CaptureSample *capture_buffer_{nullptr};
    std::size_t capture_capacity_{0U};
    std::uint32_t capture_skip_{0U}; // 还要空过几拍才录下一条
    // 整车模式
    topic::Subscriber<topics::command::Chassis> command_sub_{topics::command::chassis};
    topics::command::Chassis command_message_{};
    hal::os::Microseconds command_received_us_{0U};
    bool has_command_{false};
    Drive drive_{};
    Phase phase_{Phase::DISABLED};
    std::array<float, STEER_COUNT> steer_reference_{}; // 上一拍的舵目标（逆解的"当前角"）
    bool steer_reference_valid_{false};
    hal::os::Microseconds align_start_us_{0U};
    VehicleReport vehicle_{};
    float capture_vx_{0.0F}; // 这一拍交给逆解的车体系速度，录到 CSV 里
    float capture_vy_{0.0F};
    float capture_wz_{0.0F};
    bool enabled_{false};
    bool initialized_{false};
    hal::os::Microseconds last_step_us_{0U};
};

} // namespace chassis

#endif // CHASSIS_CHASSIS_HPP
