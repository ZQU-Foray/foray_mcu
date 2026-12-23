#ifndef CHASSIS_CHASSIS_HPP
#define CHASSIS_CHASSIS_HPP

#include "chassis/fields.hpp"
#include "chassis/omni_drive.hpp"
#include "chassis/swerve_drive.hpp"
#include "chassis/types.hpp"
#include "driver/motor/joint.hpp"
#include "hal/os/clock.hpp"
#include "lib/control/pid.hpp"
#include "lib/estimate/eso.hpp"
#include "lib/kinematics/kinematics.hpp"
#include "middleware/param/field.hpp"
#include "middleware/param/group.hpp"
#include "middleware/record/recorder.hpp"
#include "middleware/topic/topic.hpp"
#include "topics/command.hpp"
#include "topics/safety.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

// 轮式底盘能力：若干车轮，加上（舵轮底盘才有的）舵；运动学是编译期选定的策略。两种出力方式：
//
// - 整车速度模式：读 command.chassis（云台系的 vx、vy、wz 与 θ、θ̇）→ 策略换算成各轮轮速（与舵角）→
//   轮速度环、舵角度环；状态机 DISABLED → ALIGN → RUN，任何关节出问题都整车停。出力中因关节或策略故障停过，
//   或者关节掉线、出错（不管当时在不在出力），故障消失后也不自己恢复：要等 safety.stop 的 arm_sequence 变
//   （操作手停够再拨上运行拨杆），免得还拨着的小陀螺突然转起来。
//   ALIGN 超过 vehicle.align_timeout_us 就直接进 RUN（轮速照样按 cos 舵误差缩）。
// - 逐关节手动模式：调试器写 command_（力矩/转速/位置），整车模式让路（装车标定用）。安全门锁住时、
//   有关节新出现掉线或出错时、要动的关节（转速、位置模式，或力矩不为 0）反馈无效时、
//   或者超过 manual_lease_us 没有新的 sequence 时作废（command_.enable 也清成 0），要调试器重新写 enable = 1、
//   sequence 加 1 才重新生效。
//
// - 关节索引：车轮在前、舵在后，两个组都按 左上、左下、右下、右上（逆时针）排列，与总线上的电调 ID 1–4 一一对应。
// - 能力零 RTOS，只提供 init()/step()；关节由组合根注入，能力不认识电机品牌与型号。
// - 上电默认不使能；整车模式还要参数里的 vehicle.enabled。安全门由组合根管。

namespace chassis
{

namespace detail
{

/** 可在线调的部分（全部 32 位）：两组增益、每轮与每舵一组 LADRC、默认 dt、整车换算参数、整车模式参数。 */
template <std::size_t JointCount, std::size_t SteerCount, typename DriveParameters, typename VehicleParameters>
struct Tunable
{
    std::array<Gains, JointCount> speed;    // rad/s → N·m
    std::array<Gains, JointCount> position; // rad → rad/s
    std::array<WheelLadrc, JointCount - SteerCount> wheel;
    std::array<SteerLadrc, SteerCount> steer;
    float default_dt_seconds;
    DriveParameters drive;
    VehicleParameters vehicle;
};

/** 没有舵的构型：不带 LADRC 参数（零长数组也占地方，字段表就对不上了）。 */
template <std::size_t JointCount, typename DriveParameters, typename VehicleParameters>
struct Tunable<JointCount, 0U, DriveParameters, VehicleParameters>
{
    std::array<Gains, JointCount> speed;
    std::array<Gains, JointCount> position;
    std::array<WheelLadrc, JointCount> wheel;
    float default_dt_seconds;
    DriveParameters drive;
    VehicleParameters vehicle;
};

/** 一拍的录制，全是 32 位，导出成 CSV 给电脑上的工具。 */
template <std::size_t JointCount, std::size_t SteerCount>
struct CaptureSample
{
    hal::os::Microseconds time_us; // 这一拍的时刻
    std::uint32_t phase;           // Phase 的数值
    float vx;                      // 这一拍交给逆解的车体系速度（手动、DISABLED 时为 0）
    float vy;
    float wz;
    std::array<float, JointCount> target;   // 同 report_.axes[i].target
    std::array<float, JointCount> position; // 关节位置原值（舵是连续角，工具自己回绕）
    std::array<float, JointCount> velocity;
    std::array<float, JointCount> output;                         // 这一拍下发的力矩
    std::array<float, JointCount - SteerCount> wheel_disturbance; // 轮 ESO 的总扰动估计 f̂（rad/s²），PID 时为 0
    std::array<float, SteerCount> steer_disturbance; // 舵 ESO 的总扰动估计 f̂（rad/s²），PID 时为 0
};

/** 没有舵的构型：录制里没有舵的扰动估计。 */
template <std::size_t JointCount>
struct CaptureSample<JointCount, 0U>
{
    hal::os::Microseconds time_us;
    std::uint32_t phase;
    float vx;
    float vy;
    float wz;
    std::array<float, JointCount> target;
    std::array<float, JointCount> position;
    std::array<float, JointCount> velocity;
    std::array<float, JointCount> output;
    std::array<float, JointCount> wheel_disturbance;
};

} // namespace detail

/**
 * @brief 轮式底盘，运动学由策略 DriveType 给。
 *
 * 策略提供（见 SwerveDrive、OmniDrive）：
 * - 常量 WHEEL_COUNT、STEER_COUNT（没有舵时为 0，舵的代码与参数都不编进来）；
 * - 类型 Parameters、VehicleParameters（至少有 enabled、command_timeout_us）、Output，
 *   字段表 PARAMETER_FIELDS、VEHICLE_FIELDS；
 * - init()、retune()、reset()、update()、odometry() 与静态的 parameters_valid()、vehicle_valid()。
 *
 * 每个关节三种模式：
 * - TORQUE：目标力矩（N·m）直通，按最大力矩钳位；
 * - SPEED：转速环（rad/s → N·m），目标按最大转速钳位；
 * - POSITION：角度环（rad → rad/s）串转速环，角度目标不钳位；舵可以按 `steer[i].law` 改用二阶 LADRC
 *   （整车模式与手动的 POSITION 都用它；手动的角度目标按回绕后的误差走最近的方向）；
 * - 调试接口：可调的 `Tunable` 是一个参数组（调试器改 `parameters_.pending_.…` 再把 `sequence_` 加 1，
 *   下一拍统一检查、统一生效）；录制是 `record::Recorder<CaptureSample>`。
 *
 * 失败与降级：未使能、反馈无效/离线、关节不可用、PID 或 ESO 拒绝计算、下发失败时该关节输出 0 并复位它的
 * PID 与 ESO（ESO 复位后下一拍用测量初始化），
 * 原因写在 report_ 的 status 里。非有限的目标或非法模式整条指令被拒，立即回不使能。
 */
template <typename DriveType>
class BasicChassis final
{
  public:
    using Drive = DriveType;
    static constexpr std::size_t WHEEL_COUNT{Drive::WHEEL_COUNT}; // 左上、左下、右下、右上
    static constexpr std::size_t STEER_COUNT{Drive::STEER_COUNT}; // 顺序与车轮一致；没有舵时为 0
    static constexpr std::size_t JOINT_COUNT{WHEEL_COUNT + STEER_COUNT};
    static constexpr bool HAS_STEER{STEER_COUNT > 0U};

    using Mode = chassis::Mode;
    using Phase = chassis::Phase;
    using AxisStatus = chassis::AxisStatus;
    using DisableReason = chassis::DisableReason;
    using Gains = chassis::Gains;
    using VehicleParameters = typename Drive::VehicleParameters;

    using CaptureSample = detail::CaptureSample<JOINT_COUNT, STEER_COUNT>;
    static_assert(sizeof(CaptureSample) == 4U * (5U + 4U * JOINT_COUNT + WHEEL_COUNT + STEER_COUNT),
                  "录制的一条只能是 32 位量");

    using Tunable = detail::Tunable<JOINT_COUNT, STEER_COUNT, typename Drive::Parameters, VehicleParameters>;

    /** 可调字段表：每关节两组共 10 个增益、每轮 10 项与每舵 8 项 LADRC、默认 dt、策略的整车换算与整车模式参数。 */
    static constexpr auto TUNABLE_FIELDS =
        fields::compose<Tunable, JOINT_COUNT, STEER_COUNT>(Drive::PARAMETER_FIELDS, Drive::VEHICLE_FIELDS);

    /** 底盘参数：可调的 `Tunable` 与不在线开的关节限制（安全参数只从 params.hpp 来）。 */
    struct Parameters
    {
        Tunable tunable;
        std::array<float, JOINT_COUNT> maximum_torque_newton_meter;
        std::array<float, JOINT_COUNT> maximum_speed_rad_per_second;
        // 手动指令的租期：这么久没有新的 sequence（调试器停写、断开）就作废。调试器要周期地把 sequence
        // 加 1 续租（内容不变时不复位控制环）。0 = 不限
        hal::os::Microseconds manual_lease_us{0U};
    };

    /** 调试器写：改完字段把 sequence 加 1。 */
    struct Command
    {
        std::uint32_t sequence{0U};
        std::uint32_t enable{0U}; // 0/1
        std::array<std::uint32_t, JOINT_COUNT> mode{};
        std::array<float, JOINT_COUNT> target{}; // N·m / rad/s / rad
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
        float disturbance{0.0F}; // ESO 的总扰动估计 f̂（rad/s²）；用 PID 的关节为 0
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
        std::uint32_t drive_failures{0U};                      // 策略的 update() 失败的拍数
        std::uint32_t align_timeouts{0U};                      // ALIGN 超时、直接进 RUN 的次数
    };

    struct Report : Summary // 开头是与构型无关的 phase 与 odometry
    {
        VehicleReport vehicle{};
        std::uint32_t applied_sequence{0U}; // 最近一条被接受的指令
        std::uint32_t rejected_count{0U};
        float torque_limit_newton_meter{0.0F};      // 这一拍生效的每关节力矩上限
        std::array<AxisReport, JOINT_COUNT> axes{}; // 0–3 车轮、4–7 舵
        std::uint32_t manual_revoked_count{0U}; // 手动指令因安全门锁住、关节故障或租期到了被作废的次数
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

    /** 测试/功率模块用：设置每关节的力矩上限（调试器走 limit_ + sequence）。 */
    [[nodiscard]] bool request_limit(float torque_limit_newton_meter) noexcept;

    /** 可调参数组：组合根登记用，测试也经它改参数。 */
    [[nodiscard]] param::Group<Tunable> &parameters() noexcept
    {
        return parameters_;
    }

    /** 录制缓冲：组合根给缓冲，调试器读控制块。 */
    [[nodiscard]] record::Recorder<CaptureSample> &capture() noexcept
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
    [[nodiscard]] bool steer_parameters_valid(const Parameters &parameters) const noexcept;
    [[nodiscard]] bool wheel_parameters_valid(const Parameters &parameters) const noexcept;
    [[nodiscard]] bool tune_observers(const Parameters &parameters) noexcept;
    void reset_loops(std::size_t index) noexcept;
    [[nodiscard]] bool uses_ladrc(std::size_t index) const noexcept;
    [[nodiscard]] bool uses_wheel_ladrc(std::size_t index) const noexcept;
    [[nodiscard]] bool apply_parameters() noexcept;
    [[nodiscard]] bool apply_limit() noexcept;
    void disable_joints() noexcept;
    void record(hal::os::Microseconds now) noexcept;
    void manual_step(float dt) noexcept;
    void vehicle_step(hal::os::Microseconds now, float dt) noexcept;
    void update_odometry() noexcept;
    void stop(DisableReason reason) noexcept;
    [[nodiscard]] DisableReason blocked_reason(hal::os::Microseconds now) const noexcept;
    [[nodiscard]] float axis_output(std::size_t index, Mode mode, float target, float dt) noexcept;
    [[nodiscard]] float
    steer_output(std::size_t index, float target_rad, float error_rad, float feedforward, float dt) noexcept;
    [[nodiscard]] float
    ladrc_output(std::size_t index, float target_rad, float rate_reference, float maximum_torque, float dt) noexcept;
    [[nodiscard]] float
    wheel_ladrc_output(std::size_t index, float rate_reference, float maximum_torque, float dt) noexcept;

    std::array<device::Joint *, WHEEL_COUNT> wheels_{};
    std::array<device::Joint *, STEER_COUNT> steers_{};
    std::array<device::Joint *, JOINT_COUNT> joints_{};
    Parameters active_{}; // 当前生效的整份参数（Tunable 之外的两组限制由 params.hpp 给）
    param::Group<Tunable> parameters_{TUNABLE_FIELDS};
    record::Recorder<CaptureSample> capture_{};
    Command command_{};
    Command applied_{};
    Limit limit_{};
    Report report_{};
    float torque_limit_newton_meter_{1.0e6F};
    std::array<control::PID, JOINT_COUNT> speed_pid_{};
    std::array<control::PID, JOINT_COUNT> position_pid_{};
    std::array<estimate::Eso<2>, STEER_COUNT> steer_eso_{};
    std::array<float, STEER_COUNT> steer_input_{}; // 上一拍送进 ESO 的力矩（钳位后，去掉摩擦前馈）
    std::array<float, STEER_COUNT> steer_disturbance_{};
    std::array<estimate::Eso<1>, WHEEL_COUNT> wheel_eso_{};
    std::array<float, WHEEL_COUNT> wheel_input_{}; // 上一拍送进 ESO 的力矩（钳位后，去掉摩擦前馈）
    std::array<AxisState, JOINT_COUNT> axes_{};
    std::array<std::uint32_t, JOINT_COUNT> applied_mode_{};
    std::uint32_t applied_sequence_{0U};
    // 整车模式
    topic::Subscriber<topics::command::Chassis> command_sub_{topics::command::chassis};
    topics::command::Chassis command_message_{};
    hal::os::Freshness command_fresh_{}; // 整车指令的新鲜度，超时锁存
    Drive drive_{};
    Phase phase_{Phase::DISABLED};
    std::array<float, STEER_COUNT> steer_reference_{}; // 上一拍的舵目标（逆解的"当前角"）
    bool steer_reference_valid_{false};
    // 出力中因故障停过：等操作手重新确认（safety.stop 的 arm_sequence 比停下时变了）。
    // 不看 DISABLED 指令：仲裁在大 yaw 不可信、底盘锁住时也发 DISABLED，那不是人确认过
    bool rearm_required_{false};
    topic::Subscriber<topics::safety::Stop> stop_sub_{topics::safety::stop};
    std::uint32_t arm_sequence_{0U};
    bool has_arm_sequence_{false};
    std::uint32_t rearm_baseline_{0U};
    bool rearm_baseline_known_{false}; // 停下时还没收到过 safety.stop：以之后收到的第一个值为基线
    // 上一拍掉线或出错的关节（按位）：只在有关节新出现时作废手动、要求重新确认。上电时全当已出过（不算新出现），
    // 按位记是为了台架上有关节一直没接时，被测关节再掉线也认得出
    std::uint32_t joint_fault_seen_{~0U};
    hal::os::Microseconds manual_stamp_us_{0U}; // 最近一次收下手动指令（sequence 变了且合格）的时刻
    hal::os::Microseconds align_start_us_{0U};
    VehicleReport vehicle_{};
    float capture_vx_{0.0F}; // 这一拍交给逆解的车体系速度，录到 CSV 里
    float capture_vy_{0.0F};
    float capture_wz_{0.0F};
    void require_rearm() noexcept;
    [[nodiscard]] bool joint_faulted() const noexcept;
    [[nodiscard]] std::uint32_t joint_fault_mask() const noexcept;
    [[nodiscard]] std::uint32_t manual_active_mask() const noexcept; // 手动指令里要动的关节（按位）
    [[nodiscard]] bool joint_inhibited() const noexcept;
    bool initialized_{false};
    hal::os::Microseconds last_step_us_{0U};
};

/** 舵轮底盘：4 轮 + 4 舵。 */
using SwerveChassis = BasicChassis<SwerveDrive>;
/** 全向轮底盘：4 轮，没有舵。 */
using OmniChassis = BasicChassis<OmniDrive>;

// 成员函数只在 chassis.cpp 里实例化一次；新增构型时在两处各加一行
extern template class BasicChassis<SwerveDrive>;
extern template class BasicChassis<OmniDrive>;

// 字段表要覆盖 Tunable 的每个字段：漏一项、两项同偏移、偏移不对齐、名字重复都在编译期报出来
static_assert(param::check_fields<SwerveChassis::Tunable>(SwerveChassis::TUNABLE_FIELDS),
              "舵轮底盘的字段表要覆盖 Tunable 的每个字段");
static_assert(param::check_fields<OmniChassis::Tunable>(OmniChassis::TUNABLE_FIELDS),
              "全向轮底盘的字段表要覆盖 Tunable 的每个字段");

} // namespace chassis

#endif // CHASSIS_CHASSIS_HPP
