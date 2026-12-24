#ifndef COMMAND_ARBITER_HPP
#define COMMAND_ARBITER_HPP

#include "hal/os/clock.hpp"
#include "middleware/topic/topic.hpp"
#include "topics/command.hpp"
#include "topics/gimbal.hpp"
#include "topics/operator_input.hpp"
#include "topics/pc_link.hpp"
#include "topics/remote.hpp"
#include "topics/safety.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

namespace command
{

/** 操作输入的来源。第二部分加 VIDEO_LINK。 */
enum class Source : std::uint8_t
{
    REMOTE = 0U
};

/**
 * @brief 操作输入策略。默认 REMOTE；PC_DIRECT 只给无遥控的台架调试，比赛与交付一律 REMOTE。
 *
 * PC_DIRECT 时遥控被忽略：仲裁始终认为输入连着，上电 100 ms 后 RUN / AUTO_AIM / FIRE 一起成立，
 * 借 RUN 的上升沿产生一次 arm_sequence 变化（相当于人工确认一次），PC 目标直接驱动云台。
 */
enum class InputPolicy : std::uint8_t
{
    REMOTE = 0U,   // 遥控在线 + 拨杆绑定（生产行为）
    PC_DIRECT = 1U // 遥控短路，上位机直控（调试）
};

/** 绑定里用的控件。 */
enum class Control : std::uint8_t
{
    NONE = 0U,
    SWITCH = 1U,       // 拨杆到某一档
    KEYS = 2U,         // 键盘组合键
    MOUSE_BUTTONS = 3U // 鼠标键组合
};

/** 按下之后怎么算。 */
enum class Trigger : std::uint8_t
{
    HOLD = 0U,  // 按住生效
    TOGGLE = 1U // 按一下切换；来源断开时清零
};

/** 一条绑定：来源 + 控件 + 触发方式。功能成立 = 它的任一条绑定成立。 */
struct Binding
{
    Source source;
    Control control;
    std::uint8_t index;              // SWITCH：第几个拨杆
    topics::SwitchPosition position; // SWITCH：哪一档
    std::uint16_t mask;              // KEYS / MOUSE_BUTTONS：这些位都按下才算
    Trigger trigger;
};

using Bindings = std::array<Binding, 2>;

/** 不用的那一条。 */
constexpr Binding unbound() noexcept
{
    return Binding{Source::REMOTE, Control::NONE, 0U, topics::SwitchPosition::NONE, 0U, Trigger::HOLD};
}

/** 拨杆到某一档。 */
constexpr Binding
on_switch(Source source, std::uint8_t index, topics::SwitchPosition position, Trigger trigger = Trigger::HOLD) noexcept
{
    return Binding{source, Control::SWITCH, index, position, 0U, trigger};
}

/** 键盘组合键：mask 里的位都按下才算。 */
constexpr Binding on_keys(Source source, std::uint16_t mask, Trigger trigger = Trigger::HOLD) noexcept
{
    return Binding{source, Control::KEYS, 0U, topics::SwitchPosition::NONE, mask, trigger};
}

/** 鼠标键组合：mask 里的位都按下才算。 */
constexpr Binding on_mouse(Source source, std::uint8_t mask, Trigger trigger = Trigger::HOLD) noexcept
{
    return Binding{source, Control::MOUSE_BUTTONS, 0U, topics::SwitchPosition::NONE, mask, trigger};
}

/** 功能：顺序即 Parameters::functions 的下标。 */
enum class Function : std::uint8_t
{
    RUN = 0U,         // 放开安全门
    AUTO_AIM = 1U,    // 自瞄开关
    FIRE = 2U,        // 开火
    SPIN = 3U,        // 底盘小陀螺（优先于 FREE）
    FREE = 4U,        // 底盘不跟随云台
    DEPLOY = 5U,      // 折叠云台展开（不成立是收起）
    CHASSIS_LOCK = 6U // 底盘锁住、云台照常（运行中成立时底盘指令是 DISABLED）
};

inline constexpr std::size_t FUNCTION_COUNT{7U};

/** 手动瞄准：哪根摇杆管 yaw、哪根管 pitch，满量程对应的角速度（带符号），以及角速度上限。 */
struct ManualAim
{
    std::size_t yaw_stick;
    std::size_t pitch_stick;
    float yaw_rate_full_scale;   // rad/s
    float pitch_rate_full_scale; // rad/s
    float maximum_rate;          // rad/s，正数
};

/**
 * 底盘：哪根摇杆管前后、哪根管左右，满量程对应的速度（带符号，云台系），合速度上限，小陀螺的自转速度，
 * 以及收纳转向时 yaw 摇杆（`ManualAim::yaw_stick`）满量程对应的 wz。合速度超过上限时 vx、vy 等比例缩，方向不变。
 */
struct ChassisDrive
{
    std::size_t vx_stick;
    std::size_t vy_stick;
    float vx_full_scale; // m/s，向前为正
    float vy_full_scale; // m/s，向左为正
    float maximum_speed; // m/s，正数
    float spin_rate;     // rad/s，SPIN 时的 wz，逆时针为正
    // rad/s，带符号：云台报 steer_permitted 时 yaw 摇杆满量程对应的 wz（FREE），逆时针为正。0 表示不用这个功能
    float steer_rate_full_scale{0.0F};
};

/** 来自 profile 的参数（params.hpp）。 */
struct Parameters
{
    std::array<Bindings, FUNCTION_COUNT> functions;
    ManualAim manual;
    ChassisDrive chassis;
    float engage_range_rad;                        // 自瞄接管范围，0 表示不限制
    hal::os::Microseconds input_timeout_us;        // 这么久收不到操作输入就当来源断了
    hal::os::Microseconds target_timeout_us;       // PC 目标的默认有效期
    InputPolicy input_policy{InputPolicy::REMOTE}; // 调试用；PC_DIRECT 时不要求遥控
    // 自瞄接管还要开火成立（按住开火才吸过去）。遥控只有拨杆、没有自复位按键时设 false：自瞄档就接管
    bool engage_requires_fire{true};
    // 拨上确认（REMOTE）：拨上之前 RUN 连续不成立至少 arm_stop_hold_us、拨上之后连续成立至少 arm_run_hold_us、
    // 这时每根摇杆都在 ±arm_stick_deadband 以内，arm_sequence 才加 1。接收机一帧异常的拨杆值因此放不开安全门，
    // 摇杆偏着也不会一放开就走。停止不受影响，RUN 一不成立当拍就停。0、0、1 表示不要求（只给单元测试用）
    hal::os::Microseconds arm_stop_hold_us{300000U};
    hal::os::Microseconds arm_run_hold_us{100000U};
    float arm_stick_deadband{0.1F};
};

/** 统计与诊断，调试器可读（只有运行 step() 的任务写）。 */
struct Report
{
    bool input_connected; // 操作输入连着
    bool input_bypassed;  // PC_DIRECT：遥控被短路，input_connected 是强制出来的
    bool run;             // 运行功能成立（安全门放开）
    std::uint32_t arm_sequence;
    bool auto_aim; // 自瞄开关成立
    bool fire;     // 开火成立
    bool pc_target_valid;
    bool engaged;           // 自瞄接管中（发出的模式是 ABSOLUTE）
    float engage_error_rad; // PC 目标离当前瞄准方向多远（yaw 回绕后的绝对值与 pitch 的较大者）
    topics::command::GimbalMode mode;
    topics::command::ChassisMode chassis_mode;
    bool chassis_locked;            // CHASSIS_LOCK 成立
    bool steering;                  // 收纳转向：yaw 摇杆给底盘的 wz（云台报 steer_permitted）
    bool yaw_joint_valid;           // 收到过 gimbal.state 且关节角可信；为假时底盘指令是 DISABLED
    std::uint32_t release_count;    // 从"没运行"变成"运行"的次数
    std::uint32_t stop_count;       // 从"运行"变成"没运行"的次数
    std::uint32_t engage_count;     // 进入自瞄接管的次数
    bool arm_pending;               // 拨上了、停止档也停够了，在等运行档稳定或摇杆回中
    std::uint32_t short_stop_count; // 停止档没停够就拨上、这次拨上不算的次数
    hal::os::Microseconds last_input_us;
};

/**
 * @brief 仲裁：把操作输入翻译成功能，发布 `safety.stop`、`command.gimbal` 与 `command.chassis`。
 *
 * - 功能（RUN、AUTO_AIM、FIRE、SPIN、FREE、DEPLOY、CHASSIS_LOCK）各有最多两条绑定，任一条成立即成立；`TOGGLE` 在控件上升沿翻转，
 *   来源断开时清零。
 * - 安全：`stop = !(连着 && RUN)`；`arm_sequence` 只在确认过的拨上时加 1：拨上之前 RUN 连续不成立
 *   `arm_stop_hold_us`，拨上之后连续成立 `arm_run_hold_us`，且摇杆都回中（PC_DIRECT 不要求）。上电后的第一条消息与
 *   断开后重连都取基线（不算上升沿，要拨回去停够再拨上）。每轮都发布，安全门靠超时判断发布者挂了。
 * - 连着：收到过消息、最近一次**收到**的时刻在 `input_timeout_us` 内、消息里的 `connected` 为真。
 *   不用消息里的时间戳：别的任务填的时刻可能晚于本轮的 now，而且发布任务挂掉时最后一条消息还写着"连着"。
 * - 云台指令：不在运行 → HOLD；自瞄开着、按住开火（`engage_requires_fire` 为 false 时不要求）、PC 目标有效、
 *   目标在接管范围内 → ABSOLUTE；
 *   其余 → RATE（手动角速度）。接管范围用云台发布的 `gimbal.state` 里的实际目标算（yaw 取回绕后的差），
 *   没收到过 `gimbal.state` 时按超出范围处理（不接管）。
 *   ABSOLUTE 的目标按 PC 给的角速度外推到本轮：目标 + 角速度 × 距收到那一帧的时间，最多外推 20 ms。
 *   PC 两帧之间（视觉约 100 Hz）目标因此是连续的，和前馈的速度对得上；帧晚到再补上时目标也不会跳。
 * - 底盘指令：不在运行、CHASSIS_LOCK 成立（只开云台）、PC 直控（只给云台台架用）、没收到过 `gimbal.state`
 *   或关节角不可信 → DISABLED；云台报 `follow_permitted` 为假（撤力、折叠在收展）时 FOLLOW 降成 FREE
 *   （不知道云台朝哪，就不知道"前"是哪个方向）；其余按 SPIN → FREE → FOLLOW 的顺序取模式（SPIN 还要
 *   `gimbal.state.spin_permitted`：折叠云台收起时不许小陀螺；被拒绝或撤回过的请求要拨开再拨回来，
 *   云台报 `spin_pending`（正在展开）期间的请求不算被拒绝，等展开完就批准），
 *   速度来自 `ChassisDrive` 的两根摇杆，SPIN 的 wz 是 `spin_rate`，FOLLOW 与 FREE 的 wz 为 0。
 * - 收纳转向：云台报 `steer_permitted`（折叠云台收起、大小 yaw 稳在零位）且 `steer_rate_full_scale` 不为 0 时，
 *   底盘指令是 FREE，wz = yaw 摇杆 × `steer_rate_full_scale`（优先于 FREE、FOLLOW，SPIN 这时本来就不许可）；
 *   云台指令是 RATE 且 yaw 角速度为 0，不进入自瞄接管。云台撤销许可的下一轮就回到原来的规则（过渡中 wz = 0）。
 *   θ、θ̇ 取 `gimbal.state` 的 yaw 关节（θ 回绕到 (−π, π]），DISABLED 时也照填。
 *
 * @note 在 gimbal 任务里、云台之前调用：急停当轮生效，自瞄目标不走长周期。
 */
class Arbiter final
{
  public:
    [[nodiscard]] bool init(const Parameters &parameters) noexcept;

    void step(hal::os::Microseconds now) noexcept;

    [[nodiscard]] const Report &report() const noexcept
    {
        return report_;
    }

  private:
    void read_inputs(hal::os::Microseconds now) noexcept;
    [[nodiscard]] bool input_connected(hal::os::Microseconds now) const noexcept;
    [[nodiscard]] bool binding_active(const Binding &binding, std::size_t function, std::size_t slot) noexcept;
    [[nodiscard]] bool pc_target_valid(hal::os::Microseconds now) const noexcept;
    [[nodiscard]] hal::os::Microseconds control_validity() const noexcept;
    [[nodiscard]] float engage_error() const noexcept;
    [[nodiscard]] float manual_rate(std::size_t stick, float full_scale) const noexcept;
    [[nodiscard]] bool sticks_centered() const noexcept;
    [[nodiscard]] bool steering() const noexcept;
    void update_arm(hal::os::Microseconds now, bool pc_direct) noexcept;
    void publish_stop(hal::os::Microseconds now) noexcept;
    void publish_command(hal::os::Microseconds now) noexcept;
    void publish_chassis(hal::os::Microseconds now) noexcept;

    Parameters parameters_{};
    topic::Subscriber<topics::OperatorInput> remote_{topics::remote::input};
    topic::Subscriber<topics::pc_link::Control> control_{topics::pc_link::control};
    topic::Subscriber<topics::gimbal::State> gimbal_state_{topics::gimbal::state};
    topic::Publisher<topics::safety::Stop> stop_publisher_{};
    topic::Publisher<topics::command::Gimbal> command_publisher_{};
    topic::Publisher<topics::command::Chassis> chassis_publisher_{};

    topics::OperatorInput input_{};
    topics::pc_link::Control control_message_{};
    topics::gimbal::State gimbal_state_message_{};
    hal::os::Microseconds input_received_us_{0U};
    hal::os::Microseconds control_received_us_{0U};
    bool has_input_{false};
    bool has_control_{false};
    hal::os::Freshness input_fresh_{};   // 操作输入的新鲜度，超时锁存
    hal::os::Freshness control_fresh_{}; // PC 目标的新鲜度，超时锁存
    bool has_gimbal_state_{false};
    bool connected_{false};
    bool run_{false};
    bool run_known_{false};
    bool run_last_{false};
    bool stop_started_{false}; // RUN 连续不成立的计时开始了
    bool arm_pending_{false};  // 这次拨上之前停够了，等运行档稳定、摇杆回中
    hal::os::Microseconds stop_since_{0U};
    hal::os::Microseconds run_since_{0U};
    bool engaged_{false};
    bool spin_blocked_{false}; // 小陀螺请求被拒绝或撤回过，要先松开
    bool was_running_{false};
    bool resync_bindings_{false}; // 刚上电或刚重连：这一拍只记下各绑定按没按，不让 TOGGLE 翻转
    hal::os::Microseconds init_us_{0U}; // PC_DIRECT 从这个时刻起算自动确认的延迟
    std::uint32_t arm_sequence_{0U};
    std::array<std::array<bool, 2>, FUNCTION_COUNT> binding_level_{};  // 控件上一拍的按下状态（TOGGLE 用）
    std::array<std::array<bool, 2>, FUNCTION_COUNT> binding_toggle_{}; // TOGGLE 出来的状态
    std::array<bool, FUNCTION_COUNT> function_active_{};
    Report report_{};
    bool initialized_{false};
};

} // namespace command

#endif
