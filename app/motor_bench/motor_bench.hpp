#ifndef MOTOR_BENCH_MOTOR_BENCH_HPP
#define MOTOR_BENCH_MOTOR_BENCH_HPP

#include "driver/motor/joint.hpp"
#include "hal/os/clock.hpp"
#include "lib/control/pid.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

// 电机台架：两轴（M3508 + GM6020）的力矩 / 转速 / 位置闭环，用来验证驱动、方向、零点和控制参数。
// 2026-11-28 起不再进固件：底盘节点改用 app/chassis 的 4 轮 + 4 舵电机组；台架保留作宿主回归。
//
// - 能力零 RTOS，只提供 init()/step()；关节由组合根注入，台架不认识电机品牌。
// - 指令与增益都是 32 位量：EmberProbe 写 command_、tuning_，读 report_；改完把对应的 sequence 加 1。
// - 上电默认不使能；enable 置 1 才出力。台架是有人值守的测试模式，没有仲裁与安全门，靠关节的指令超时兜底。

namespace motor_bench
{

/**
 * @brief 两轴电机台架。
 *
 * 每个轴三种模式：
 * - TORQUE：目标力矩（N·m）直通，按最大力矩钳位；
 * - SPEED：转速环（rad/s → N·m），目标按最大转速钳位；
 * - POSITION：角度环（rad → rad/s）串转速环，角度目标不钳位（车轮/测试轴没有机械限位）；
 * - 调试接口：每拍往 `CaptureSample` 录一条（调试器写 `Capture::axis/stride/request` 开始录），在线调参块 `Tuning`。
 *
 * 失败与降级：未使能、反馈无效/离线、关节不可用、PID 拒绝计算、下发失败时该轴输出 0 并复位该轴 PID，
 * 原因写在 report_ 的 status 里。非有限的目标或非法模式整条指令被拒，台架立即回不使能。
 */
class MotorBench final
{
  public:
    static constexpr std::size_t AXIS_COUNT{2U};

    enum class Mode : std::uint32_t
    {
        TORQUE = 0U,
        SPEED = 1U,
        POSITION = 2U
    };

    /** 这一轴为什么在输出 0（或为什么在开环）。 */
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

    /** 台架参数；全部 32 位量，EmberProbe 可在线改。每轴一组：两轴的电机、传动和负载不同。 */
    struct Parameters
    {
        std::array<Gains, AXIS_COUNT> speed;    // rad/s → N·m
        std::array<Gains, AXIS_COUNT> position; // rad → rad/s
        std::array<float, AXIS_COUNT> maximum_torque_newton_meter;
        std::array<float, AXIS_COUNT> maximum_speed_rad_per_second;
        float default_dt_seconds;
    };

    /** 调试器写：改完字段把 sequence 加 1。 */
    struct Command
    {
        std::uint32_t sequence{0U};
        std::uint32_t enable{0U}; // 0/1
        std::array<std::uint32_t, AXIS_COUNT> mode{};
        std::array<float, AXIS_COUNT> target{}; // N·m / rad/s / rad
    };

    /** 调试器写：换参数，sequence 加 1；无效时 rejected_count 加 1，旧参数继续用。 */
    struct Tuning
    {
        std::uint32_t sequence{0U};
        std::uint32_t applied_sequence{0U};
        std::uint32_t rejected_count{0U};
        Parameters parameters{};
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

    struct Report
    {
        std::uint32_t applied_sequence{0U}; // 最近一条被接受的指令
        std::uint32_t rejected_count{0U};
        std::array<AxisReport, AXIS_COUNT> axes{};
    };

    /** 调试接口的录制：一拍一条，字段只给电脑上的工具看，全是 32 位。 */
    struct CaptureSample
    {
        hal::os::Microseconds time_us; // 这一拍的 now
        std::uint32_t mode;            // 这一轴的模式（Mode 的数值）
        float target;                  // 这一轴的目标
        float position_rad;
        float velocity_rad_per_second;
        float output_newton_meter; // 这一拍下发的力矩
        float feedback_torque_newton_meter;
        float temperature_celsius;
    };

    /** 一次录制完成后的统计；录满时台架自己算好，扫速时只读这几个 float，不用搬整段缓冲。 */
    struct CaptureStats
    {
        float velocity_mean{0.0F};
        float velocity_std{0.0F};
        float velocity_min{0.0F};
        float velocity_max{0.0F};
        float output_mean{0.0F};
        float position_min{0.0F};
        float position_max{0.0F};
        std::uint32_t count{0U};
    };

    /** 调试器写：先填 `axis`、`stride`，再把 `request` 写成要录的条数；录满后 `count == target`，`stats` 就绪。 */
    struct Capture
    {
        volatile std::uint32_t request{0U}; // 调试器写；台架开始录时清零
        std::uint32_t count{0U};            // 这一次已录的条数
        std::uint32_t target{0U};           // 这一次要录的条数（不超过容量）
        std::uint32_t sequence{0U};         // 每开始一次加 1，工具据此认出新的一份
        std::uint32_t axis{0U};             // 录哪一轴（0/1）
        std::uint32_t stride{1U};           // 每 stride 拍录一条；1 = 1 kHz
        CaptureStats stats{};
    };

    struct Config
    {
        std::array<device::Joint *, AXIS_COUNT> joints{};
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

    /** 测试用：请求录 count 条（板上是调试器直接写 `capture().request`）。没有存储时无效。 */
    void request_capture(std::uint32_t count) noexcept;

    [[nodiscard]] Capture &capture() noexcept
    {
        return capture_;
    }

    [[nodiscard]] const Capture &capture() const noexcept
    {
        return capture_;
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

    [[nodiscard]] bool parameters_valid(const Parameters &parameters) const noexcept;
    [[nodiscard]] bool command_valid(const Command &command) const noexcept;
    [[nodiscard]] control::PID::Config pid_config(const Gains &gains, float default_dt) const noexcept;
    [[nodiscard]] bool init_pids(const Parameters &parameters) noexcept;
    [[nodiscard]] bool retune_pids(const Parameters &parameters) noexcept;
    [[nodiscard]] bool apply_tuning() noexcept;
    void disable_axes() noexcept;
    [[nodiscard]] float axis_output(std::size_t index, Mode mode, float target, float dt) noexcept;
    void record() noexcept;
    void compute_stats() noexcept;

    std::array<device::Joint *, AXIS_COUNT> joints_{};
    Parameters parameters_{};
    Command command_{};
    Command applied_{};
    Tuning tuning_{};
    Report report_{};
    Capture capture_{};
    CaptureSample *capture_buffer_{nullptr};
    std::size_t capture_capacity_{0U};
    std::uint32_t capture_divider_{0U};
    std::array<control::PID, AXIS_COUNT> speed_pid_{};
    std::array<control::PID, AXIS_COUNT> position_pid_{};
    std::array<AxisState, AXIS_COUNT> axes_{};
    std::array<std::uint32_t, AXIS_COUNT> applied_mode_{};
    std::uint32_t applied_sequence_{0U};
    bool enabled_{false};
    bool initialized_{false};
    hal::os::Microseconds last_step_us_{0U};
};

} // namespace motor_bench

#endif // MOTOR_BENCH_MOTOR_BENCH_HPP
