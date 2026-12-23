#ifndef GIMBAL_JOINT_EXCITATION_HPP
#define GIMBAL_JOINT_EXCITATION_HPP

#include "hal/os/clock.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

namespace gimbal
{

/** 一个关节允许的角度范围，rad。没有限位的关节给一个很大的范围。 */
struct JointRange
{
    float minimum_rad;
    float maximum_rad;
};

/**
 * @brief 云台单关节激励：装车标定与辨识用，调试器写 command_ 发起，波形在板上生成，走完自己停。
 *
 * 两种用法：
 * - **松开**（`limp` = 1）：全部关节 0 力矩，云台照常使能。用来手转关节核对方向、量零点；这时可以给一个关节
 *   发力矩脉冲（TORQUE_PULSE，开环），核对力矩与角度同号——合闸之前先做，符号反了闭环会直接冲到限位。
 * - **摆动**（`limp` = 0，POSITION_SWING）：被测关节的目标在"起点"与"起点 + 幅度"之间按 (1 − cos)/2 来回，
 *   其余关节锁在开始时的角度，都用现行控制律闭环。起止速度为 0；整数个周期后回到起点。
 * - **匀速往返**（`limp` = 0，CONSTANT_SPEED）：同样在"起点"与"起点 + 幅度"之间来回，每半个周期按梯形速度走：
 *   先加速 `RAMP_FRACTION` 的时间，匀速，再减速同样久。匀速段的转速 = |幅度| / ((1 − RAMP_FRACTION) × 半周期)。
 *   辨识摩擦用：两档转速各走一段，粘性与库仑摩擦才分得开。
 *
 * 范围：起点的测量值带 0.05 rad 的容差（停在端点上的静差不算越界）；摆动的基点是起点收进范围的值，
 * 往返两端（基点、基点 + 幅度）都不许越过范围的端点。起点在端点外时开头有一个不超过容差的小跳变。
 * 自动停下的条件：波形走完、角速度或行程超过上限、角度出了允许范围（带容差）、收到新的指令（包括 NONE）、
 * 云台退出出力状态、被测关节被姿态挡住、随它一起动的关节跟不上（`coupled_lost`）。
 * 云台按姿态每拍给 `swing_blocked`、`pulse_blocked`：被挡住的关节发来摆动或脉冲指令当场拒绝，进行中的当拍停下，
 * 都报 POSTURE_BLOCKED。松开本身不受影响。
 * 跟踪丢失时锁存，保持中止点，允许松开。松开后由云台确认恢复条件，再收一次明确的恢复命令。
 * 其他停止由云台从当时的角度接着保持；没在出力时发来的指令直接拒绝，不会等到使能后才动。
 * @note 只算目标，不碰关节；在云台的 step() 里每份新姿态调一次。
 */
class JointExcitation final
{
  public:
    static constexpr std::size_t MAXIMUM_JOINTS{4U};
    static constexpr float MAXIMUM_PULSE_S{0.5F};
    static constexpr float MINIMUM_SWING_PERIOD_S{0.1F};
    static constexpr float MAXIMUM_SWING_PERIOD_S{30.0F};
    static constexpr std::uint32_t MAXIMUM_CYCLES{100U};
    static constexpr float CHASSIS_WAIT_S{0.2F}; // 等底盘指令变成 DISABLED 的时间
    static constexpr float RAMP_FRACTION{0.2F};  // 匀速往返：每半个周期里加速、减速各占这么多

    enum class Waveform : std::uint32_t
    {
        NONE = 0U, // 停止
        TORQUE_PULSE = 1U,
        POSITION_SWING = 2U,
        CONSTANT_SPEED = 3U
    };

    enum class Result : std::uint32_t
    {
        NONE = 0U,
        WAITING = 1U,         // 收下了，等底盘停止出力
        ACTIVE = 2U,          // 正在走波形
        COMPLETED = 3U,       // 走完
        STOPPED = 4U,         // 收到停止指令或 limp 变了
        REJECTED = 5U,        // 指令无效（关节号、非有限值、超出范围、与 limp 不配）
        NOT_RUNNING = 6U,     // 发来时云台没在出力
        CHASSIS_ACTIVE = 7U,  // 底盘一直没停
        RATE_EXCEEDED = 8U,   // 超过 abort_rate
        TRAVEL_EXCEEDED = 9U, // 离起点超过 abort_travel，或出了允许范围
        INTERRUPTED = 10U,    // 云台中途退出出力状态
        POSTURE_BLOCKED = 11U, // 当前姿态不许激励这个关节（如步兵的 pitch 只在展开位激励），开始时或途中
        TRACKING_LOST = 12U // 随被测关节一起动的关节跟不上（如步兵折叠激励时 pitch 偏离补偿目标）
    };

    /** 调试器写：改完字段把 sequence 加 1。limp 随时生效，不看 sequence。 */
    struct Command
    {
        std::uint32_t sequence{0U};
        std::uint32_t limp{0U};     // 0/1
        std::uint32_t joint{0U};    // 关节下标
        std::uint32_t waveform{0U}; // Waveform 的数值
        float amplitude{0.0F};      // TORQUE_PULSE：N·m；POSITION_SWING、CONSTANT_SPEED：rad。符号是方向
        float period_s{0.0F};       // TORQUE_PULSE：脉宽；POSITION_SWING、CONSTANT_SPEED：一个来回
        std::uint32_t cycles{1U};   // POSITION_SWING、CONSTANT_SPEED 的来回数
        float abort_rate{0.0F};     // 被测关节的角速度上限，rad/s
        float abort_travel{0.0F};   // 被测关节离起点的最大角度，rad
    };

    struct Report
    {
        std::uint32_t applied_sequence;
        Result result;
        std::uint32_t joint;
        std::uint32_t limp;
        float elapsed_s;
        float start_rad;
        float peak_rate;   // 到现在为止的最大 |ω|
        float peak_travel; // 到现在为止离起点的最大角度
    };

    /** 云台每拍给的测量；数组的前 joint_count 个有效。 */
    struct Input
    {
        std::array<float, MAXIMUM_JOINTS> angle_rad;
        std::array<float, MAXIMUM_JOINTS> rate;
        std::array<JointRange, MAXIMUM_JOINTS> range;
        std::array<float, MAXIMUM_JOINTS> torque_limit_newton_meter;
        std::size_t joint_count;
        bool chassis_disabled; // 收到的底盘指令是 DISABLED
        float dt_seconds;
        std::array<bool, MAXIMUM_JOINTS> swing_blocked; // 当前姿态不许摆的关节：摆动指令拒绝，进行中的停
        std::array<bool, MAXIMUM_JOINTS> pulse_blocked; // 当前姿态不许给力矩脉冲的关节：脉冲指令拒绝，进行中的停
        bool coupled_lost;   // 随被测关节一起动的关节跟不上（云台判）：进行中的当拍停
        bool recovery_ready; // 松开后已确认机构可以恢复闭环
    };

    enum class Action : std::uint8_t
    {
        PASS = 0U,  // 没有激励，云台照常
        LIMP = 1U,  // 各关节直接给 torque，不闭环
        DRIVE = 2U, // 各关节闭环到 angle_rad、rate
    };

    struct Output
    {
        Action action;
        std::array<float, MAXIMUM_JOINTS> torque_newton_meter;
        std::array<float, MAXIMUM_JOINTS> angle_rad;
        std::array<float, MAXIMUM_JOINTS> rate;
    };

    /** 云台在出力时每份新姿态调一次。 */
    [[nodiscard]] Output step(const Input &input) noexcept;

    /** 云台没在出力时每拍调：打断进行中的波形，拒绝新来的指令。 */
    void idle() noexcept;

    void reset() noexcept;

    [[nodiscard]] bool tracking_lost() const noexcept
    {
        return report_.result == Result::TRACKING_LOST;
    }

    /** 松开、等待、走波形或跟踪丢失：底盘这时不许出力。 */
    [[nodiscard]] bool engaged() const noexcept
    {
        return command_.limp != 0U || busy() || tracking_lost();
    }

    [[nodiscard]] const Report &report() const noexcept
    {
        return report_;
    }

    /** 测试与软件在环用，等同于调试器写 command_。sequence 由这里加。 */
    void request(Command command) noexcept;

  private:
    [[nodiscard]] bool busy() const noexcept
    {
        return report_.result == Result::WAITING || report_.result == Result::ACTIVE;
    }
    [[nodiscard]] static bool valid(const Command &command, const Input &input) noexcept;
    [[nodiscard]] static bool blocked(const Command &command, const Input &input) noexcept;
    void start(const Input &input) noexcept;
    [[nodiscard]] Result supervise(const Input &input) noexcept;

    Command command_{}; // 调试器写
    Command active_{};  // 开始时抄下来的一份，途中改 command_ 的其他字段不影响
    std::array<float, MAXIMUM_JOINTS> hold_rad_{};
    float waited_s_{0.0F};
    Report report_{};
};

/** 云台辨识用的录制：每份新姿态一条，全是 32 位量。数组顺序同云台的关节顺序。 */
template <std::size_t JointCount>
struct JointCaptureSample
{
    hal::os::Microseconds time_us; // 这份姿态的采样时刻
    std::uint32_t mode;            // 云台 Mode 的数值
    std::uint32_t excitation;      // JointExcitation::Result 的数值
    float barrel_pitch_rad;        // 枪管世界系俯仰，低头为正
    float tilt_rad;                // 大 yaw 系沿枪管方向的倾角
    float chassis_yaw_rate;        // rad/s，底盘被反作用力带动时不为 0
    std::array<float, JointCount> angle_rad;
    std::array<float, JointCount> rate; // 电机反馈的角速度
    std::array<float, JointCount> target_rad;
    std::array<float, JointCount> torque;          // 下发的总力矩（含重力前馈），N·m
    std::array<float, JointCount> gravity;         // 其中的重力前馈（模型算的）
    std::array<float, JointCount> feedback_torque; // 电机反馈的力矩
};

} // namespace gimbal

#endif // GIMBAL_JOINT_EXCITATION_HPP
