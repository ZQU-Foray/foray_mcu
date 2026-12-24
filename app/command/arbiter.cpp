#include "command/arbiter.hpp"

#include "utils/math/basic_math.hpp"

#include <cmath>

namespace command
{

namespace
{

// pc_link.control.flags 的 bit1：云台子系统的字段有效
constexpr std::uint16_t GIMBAL_FLAG{0x0002U};
// flags 的 bit3：PC 请求急停。只当"PC 目标无效"处理，不当急停：急停走遥控 → 安全门
constexpr std::uint16_t ESTOP_REQUEST_FLAG{0x0008U};
// PC 目标有效期的上限：协议的 validity_hint_ms 不超过 50 ms，参数给大了也按这个上限
constexpr hal::os::Microseconds TARGET_AGE_LIMIT_US{200000U};
// PC 目标最多外推这么久（视觉 100 Hz 时两帧之间 10 ms，留一帧余量）：PC 停发时目标不会被推得太远，
// 过期另有有效期管
constexpr hal::os::Microseconds TARGET_EXTRAPOLATION_LIMIT_US{20000U};
// PC_DIRECT：上电先保持"没运行"这么久。安全门要看到 arm_sequence 变化才放开，而上电第一条消息只取基线；
// 过了这段时间再让 RUN 成立，借现有上升沿逻辑产生一次自动确认（相当于人工拨上运行档）。
constexpr hal::os::Microseconds PC_DIRECT_ARM_DELAY_US{100000U};
constexpr float SECONDS_PER_MICROSECOND{1.0e-6F};

/** 收到 PC 目标到这一轮过了多久（s），钳在 [0, TARGET_EXTRAPOLATION_LIMIT_US]。 */
float extrapolation_seconds(hal::os::Microseconds received_us, hal::os::Microseconds now) noexcept
{
    // 有符号差：收到的时刻不会晚于本轮的 now，但计时回绕时无符号相减会得到很大的数
    const std::int32_t age = static_cast<std::int32_t>(now - received_us);
    if (age <= 0)
    {
        return 0.0F;
    }
    const auto limit = static_cast<std::int32_t>(TARGET_EXTRAPOLATION_LIMIT_US);
    return static_cast<float>(age < limit ? age : limit) * SECONDS_PER_MICROSECOND;
}

bool binding_valid(const Binding &binding) noexcept
{
    if (binding.source != Source::REMOTE)
    {
        return false;
    }
    switch (binding.control)
    {
    case Control::NONE:
        return true;
    case Control::SWITCH:
        return binding.index < topics::SWITCH_COUNT && binding.position != topics::SwitchPosition::NONE;
    case Control::KEYS:
        return binding.mask != 0U;
    case Control::MOUSE_BUTTONS:
        return binding.mask != 0U && binding.mask <= 0xFFU;
    }
    return false;
}

bool parameters_valid(const Parameters &parameters) noexcept
{
    for (const Bindings &bindings : parameters.functions)
    {
        for (const Binding &binding : bindings)
        {
            if (!binding_valid(binding))
            {
                return false;
            }
        }
    }
    const ManualAim &manual = parameters.manual;
    if (manual.yaw_stick >= topics::STICK_COUNT || manual.pitch_stick >= topics::STICK_COUNT)
    {
        return false;
    }
    if (!std::isfinite(manual.yaw_rate_full_scale) || !std::isfinite(manual.pitch_rate_full_scale) ||
        !std::isfinite(manual.maximum_rate) || manual.maximum_rate <= 0.0F)
    {
        return false;
    }
    const ChassisDrive &chassis = parameters.chassis;
    if (chassis.vx_stick >= topics::STICK_COUNT || chassis.vy_stick >= topics::STICK_COUNT)
    {
        return false;
    }
    if (!std::isfinite(chassis.vx_full_scale) || !std::isfinite(chassis.vy_full_scale) ||
        !std::isfinite(chassis.maximum_speed) || chassis.maximum_speed <= 0.0F || !std::isfinite(chassis.spin_rate) ||
        !std::isfinite(chassis.steer_rate_full_scale))
    {
        return false;
    }
    if (!std::isfinite(parameters.engage_range_rad) || parameters.engage_range_rad < 0.0F)
    {
        return false;
    }
    if (parameters.input_policy != InputPolicy::REMOTE && parameters.input_policy != InputPolicy::PC_DIRECT)
    {
        return false;
    }
    if (!std::isfinite(parameters.arm_stick_deadband) || parameters.arm_stick_deadband < 0.0F ||
        parameters.arm_stick_deadband > 1.0F)
    {
        return false;
    }
    return parameters.input_timeout_us != 0U && parameters.target_timeout_us != 0U;
}

} // namespace

bool Arbiter::init(const Parameters &parameters) noexcept
{
    initialized_ = false;
    if (!parameters_valid(parameters))
    {
        return false;
    }
    parameters_ = parameters;
    init_us_ = hal::os::now_us();
    report_ = Report{};
    input_ = {};
    control_message_ = {};
    gimbal_state_message_ = {};
    input_received_us_ = 0U;
    control_received_us_ = 0U;
    has_input_ = false;
    has_control_ = false;
    input_fresh_.reset();
    control_fresh_.reset();
    has_gimbal_state_ = false;
    connected_ = false;
    run_ = false;
    run_known_ = false;
    run_last_ = false;
    stop_started_ = false;
    arm_pending_ = false;
    stop_since_ = 0U;
    run_since_ = 0U;
    spin_blocked_ = false;
    engaged_ = false;
    was_running_ = false;
    resync_bindings_ = true; // 上电后第一条消息可能已经是"连着"：第一拍也只记状态、不翻转
    arm_sequence_ = 0U;
    binding_level_ = {};
    binding_toggle_ = {};
    function_active_ = {};
    stop_publisher_ = topics::safety::stop.claim_publisher();
    command_publisher_ = topics::command::gimbal.claim_publisher();
    chassis_publisher_ = topics::command::chassis.claim_publisher();
    if (!stop_publisher_ || !command_publisher_ || !chassis_publisher_)
    {
        return false;
    }
    initialized_ = true;
    return true;
}

void Arbiter::step(hal::os::Microseconds now) noexcept
{
    if (!initialized_)
    {
        return;
    }
    read_inputs(now);
    const bool pc_direct = parameters_.input_policy == InputPolicy::PC_DIRECT;
    connected_ = pc_direct || input_connected(now);
    if (!connected_)
    {
        // 断开：切换出来的状态清零、控件上一拍的状态清掉，重连时重新取基线
        for (auto &levels : binding_level_)
        {
            levels.fill(false);
        }
        for (auto &toggles : binding_toggle_)
        {
            toggles.fill(false);
        }
        run_known_ = false;
        resync_bindings_ = true; // 重连后的第一拍只记状态，不让按着的控件被当成一次按下
    }

    for (std::size_t function = 0U; function < FUNCTION_COUNT; ++function)
    {
        bool active = false;
        for (std::size_t slot = 0U; slot < parameters_.functions[function].size(); ++slot)
        {
            active = binding_active(parameters_.functions[function][slot], function, slot) || active;
        }
        function_active_[function] = active;
    }
    if (pc_direct)
    {
        // 遥控被短路：上电先保持"没运行"，让安全门取到 arm_sequence 的基线；之后三个功能一起成立，
        // RUN 的上升沿由下面的现有逻辑产生一次 arm_sequence 变化（相当于人工确认一次）。
        // PC 的 flags bit3 在这个模式下当急停：RUN 掉线、安全门锁住；清除后重新产生上升沿再放开。
        // 底盘的 SPIN、FREE 也跟着成立，但这个模式下底盘指令总是 DISABLED（见 publish_chassis）。
        const bool armed = hal::os::has_elapsed(init_us_, PC_DIRECT_ARM_DELAY_US, now);
        const bool estop = has_control_ && (control_message_.flags & ESTOP_REQUEST_FLAG) != 0U;
        function_active_.fill(armed && !estop);
    }
    if (connected_)
    {
        resync_bindings_ = false; // 这一拍各绑定都已经记过状态了
    }

    run_ = connected_ && function_active_[static_cast<std::size_t>(Function::RUN)];
    update_arm(now, pc_direct);
    if (was_running_ && !run_)
    {
        ++report_.stop_count;
    }
    was_running_ = run_;

    publish_stop(now);
    publish_command(now);
    publish_chassis(now);

    report_.input_connected = connected_;
    report_.input_bypassed = pc_direct;
    report_.run = run_;
    report_.arm_sequence = arm_sequence_;
    report_.auto_aim = function_active_[static_cast<std::size_t>(Function::AUTO_AIM)];
    report_.fire = function_active_[static_cast<std::size_t>(Function::FIRE)];
    report_.pc_target_valid = pc_target_valid(now);
    report_.arm_pending = arm_pending_;
    report_.last_input_us = input_received_us_;
}

void Arbiter::update_arm(hal::os::Microseconds now, bool pc_direct) noexcept
{
    if (!connected_)
    {
        // 断开期间不取基线：等重新连上来的第一轮再取（这时看到的才是恢复时的状态）。停止档的计时也作废：
        // 断开时看不到拨杆，重连后要重新停够
        run_last_ = false;
        stop_started_ = false;
        arm_pending_ = false;
        return;
    }
    if (!run_)
    {
        if (!stop_started_)
        {
            stop_started_ = true;
            stop_since_ = now;
        }
        arm_pending_ = false;
    }
    if (!run_known_)
    {
        run_known_ = true; // 上电第一条消息、断开后重连：取基线，不算上升沿
        run_last_ = run_;
        return;
    }
    if (run_ && !run_last_)
    {
        // 拨上：之前的停止档要连续停够，不然这次不算（接收机一帧异常的下档、上电就在上档时一帧抖动）
        arm_pending_ =
            pc_direct || (stop_started_ && hal::os::has_elapsed(stop_since_, parameters_.arm_stop_hold_us, now));
        report_.short_stop_count += arm_pending_ ? 0U : 1U;
        run_since_ = now;
        stop_started_ = false;
    }
    run_last_ = run_;
    if (run_ && arm_pending_ &&
        (pc_direct || (hal::os::has_elapsed(run_since_, parameters_.arm_run_hold_us, now) && sticks_centered())))
    {
        arm_pending_ = false;
        ++arm_sequence_;
        ++report_.release_count;
    }
}

bool Arbiter::sticks_centered() const noexcept
{
    for (const float stick : input_.sticks)
    {
        if (!(std::fabs(stick) <= parameters_.arm_stick_deadband))
        {
            return false;
        }
    }
    return true;
}

void Arbiter::read_inputs(hal::os::Microseconds now) noexcept
{
    topics::OperatorInput input{};
    if (remote_.update(input))
    {
        input_ = input;
        input_received_us_ = now; // 新鲜度按"这一轮收到的时刻"算，不用消息里的时间戳
        has_input_ = true;
        input_fresh_.mark(now);
    }
    topics::pc_link::Control control{};
    if (control_.update(control))
    {
        control_message_ = control;
        control_received_us_ = now;
        has_control_ = true;
        control_fresh_.mark(now);
    }
    // 每轮都锁存一次：过期过的输入与目标，断更多久都不会因为时刻回绕又算新鲜
    (void)input_fresh_.update(parameters_.input_timeout_us, now);
    (void)control_fresh_.update(control_validity(), now);
    topics::gimbal::State state{};
    if (gimbal_state_.update(state))
    {
        gimbal_state_message_ = state;
        has_gimbal_state_ = true;
    }
}

bool Arbiter::input_connected(hal::os::Microseconds now) const noexcept
{
    return input_fresh_.fresh(parameters_.input_timeout_us, now) && input_.connected;
}

bool Arbiter::binding_active(const Binding &binding, std::size_t function, std::size_t slot) noexcept
{
    bool pressed = false;
    switch (binding.control)
    {
    case Control::NONE:
        return false;
    case Control::SWITCH:
        pressed =
            connected_ && binding.index < topics::SWITCH_COUNT && input_.switches[binding.index] == binding.position;
        break;
    case Control::KEYS:
        pressed = connected_ && (input_.keys & binding.mask) == binding.mask;
        break;
    case Control::MOUSE_BUTTONS:
        pressed = connected_ && (input_.mouse_buttons & binding.mask) == binding.mask;
        break;
    }
    if (binding.trigger == Trigger::HOLD)
    {
        return pressed;
    }
    bool &level = binding_level_[function][slot];
    bool &toggled = binding_toggle_[function][slot];
    if (resync_bindings_)
    {
        level = pressed; // 刚上电、刚重连：只记下当时按没按，不算一次按下
        return toggled;
    }
    if (pressed && !level)
    {
        toggled = !toggled; // 上升沿翻转
    }
    level = pressed;
    return toggled;
}

bool Arbiter::pc_target_valid(hal::os::Microseconds now) const noexcept
{
    if (!has_control_ || (control_message_.flags & GIMBAL_FLAG) == 0U ||
        (control_message_.flags & ESTOP_REQUEST_FLAG) != 0U)
    {
        return false;
    }
    return control_fresh_.fresh(control_validity(), now);
}

hal::os::Microseconds Arbiter::control_validity() const noexcept
{
    hal::os::Microseconds validity = parameters_.target_timeout_us;
    if (control_message_.validity_hint_ms != 0U)
    {
        validity = static_cast<hal::os::Microseconds>(control_message_.validity_hint_ms) *
                   hal::os::MICROSECONDS_PER_MILLISECOND;
    }
    return validity < TARGET_AGE_LIMIT_US ? validity : TARGET_AGE_LIMIT_US;
}

float Arbiter::engage_error() const noexcept
{
    if (!has_gimbal_state_)
    {
        return 0.0F;
    }
    const float yaw_error =
        std::fabs(math::wrap_pi(control_message_.gimbal_yaw - gimbal_state_message_.yaw_target_rad));
    const float pitch_error = std::fabs(control_message_.gimbal_pitch - gimbal_state_message_.pitch_target_rad);
    return yaw_error > pitch_error ? yaw_error : pitch_error;
}

float Arbiter::manual_rate(std::size_t stick, float full_scale) const noexcept
{
    if (!connected_ || stick >= topics::STICK_COUNT)
    {
        return 0.0F;
    }
    return math::limit(
        input_.sticks[stick] * full_scale, -parameters_.manual.maximum_rate, parameters_.manual.maximum_rate);
}

bool Arbiter::steering() const noexcept
{
    // PC 直控只给云台台架用，底盘不出力，不转向
    return run_ && parameters_.input_policy == InputPolicy::REMOTE && has_gimbal_state_ &&
           gimbal_state_message_.steer_permitted && parameters_.chassis.steer_rate_full_scale != 0.0F;
}

void Arbiter::publish_stop(hal::os::Microseconds now) noexcept
{
    topics::safety::Stop message{};
    message.stop = !run_;
    message.arm_sequence = arm_sequence_;
    message.timestamp_us = now;
    stop_publisher_.publish(message);
}

void Arbiter::publish_command(hal::os::Microseconds now) noexcept
{
    topics::command::Gimbal command{};
    command.mode = topics::command::GimbalMode::HOLD;
    command.yaw_rad = 0.0F;
    command.pitch_rad = 0.0F;
    command.yaw_rate = 0.0F;
    command.pitch_rate = 0.0F;
    command.yaw_accel = 0.0F;
    command.pitch_accel = 0.0F;
    command.deploy = function_active_[static_cast<std::size_t>(Function::DEPLOY)];
    command.timestamp_us = now;

    bool engaged = false;
    const bool pc_direct = parameters_.input_policy == InputPolicy::PC_DIRECT;
    if (steering())
    {
        // 收纳转向：yaw 摇杆给底盘，云台锁在零位，不接管自瞄
        command.mode = topics::command::GimbalMode::RATE;
        command.pitch_rate = manual_rate(parameters_.manual.pitch_stick, parameters_.manual.pitch_rate_full_scale);
    }
    else if (run_)
    {
        const float distance = engage_error();
        const bool in_range =
            parameters_.engage_range_rad <= 0.0F || (has_gimbal_state_ && distance <= parameters_.engage_range_rad);
        if (pc_direct)
        {
            // 遥控短路：不要求 AUTO_AIM / FIRE 的绑定，PC 目标有效且在接管范围内就接管
            engaged = pc_target_valid(now) && in_range;
        }
        else
        {
            const bool fire =
                !parameters_.engage_requires_fire || function_active_[static_cast<std::size_t>(Function::FIRE)];
            engaged = function_active_[static_cast<std::size_t>(Function::AUTO_AIM)] && fire && pc_target_valid(now) &&
                      in_range;
        }
        if (engaged)
        {
            command.mode = topics::command::GimbalMode::ABSOLUTE;
            // 按 PC 给的角速度外推到本轮（见类注释）
            const float age_s = extrapolation_seconds(control_received_us_, now);
            command.yaw_rad = math::wrap_pi(control_message_.gimbal_yaw + control_message_.gimbal_yaw_rate * age_s);
            command.pitch_rad = control_message_.gimbal_pitch + control_message_.gimbal_pitch_rate * age_s;
            command.yaw_rate = control_message_.gimbal_yaw_rate;
            command.pitch_rate = control_message_.gimbal_pitch_rate;
            // 角加速度只做前馈，不参与本类的目标外推（外推仍是一阶 θ + ω·age）
            command.yaw_accel = control_message_.gimbal_yaw_accel;
            command.pitch_accel = control_message_.gimbal_pitch_accel;
        }
        else if (!pc_direct)
        {
            command.mode = topics::command::GimbalMode::RATE;
            command.yaw_rate = manual_rate(parameters_.manual.yaw_stick, parameters_.manual.yaw_rate_full_scale);
            command.pitch_rate = manual_rate(parameters_.manual.pitch_stick, parameters_.manual.pitch_rate_full_scale);
        }
        // PC_DIRECT 不接管时保持默认的 HOLD（没有摇杆可读，发 RATE 0 没有意义）
    }
    if (engaged && !engaged_)
    {
        ++report_.engage_count;
    }
    engaged_ = engaged;
    report_.engaged = engaged;
    report_.engage_error_rad = engage_error();
    report_.mode = command.mode;
    command_publisher_.publish(command);
}

void Arbiter::publish_chassis(hal::os::Microseconds now) noexcept
{
    topics::command::Chassis command{};
    command.mode = topics::command::ChassisMode::DISABLED;
    command.vx = 0.0F;
    command.vy = 0.0F;
    command.wz = 0.0F;
    command.yaw_joint_rad = 0.0F;
    command.yaw_joint_rate = 0.0F;
    command.timestamp_us = now;

    const bool joint_valid = has_gimbal_state_ && gimbal_state_message_.yaw_joint_valid;
    if (joint_valid)
    {
        command.yaw_joint_rad = math::wrap_pi(gimbal_state_message_.yaw_joint_rad);
        command.yaw_joint_rate = gimbal_state_message_.yaw_joint_rate;
    }
    const bool pc_direct = parameters_.input_policy == InputPolicy::PC_DIRECT;
    const bool locked = function_active_[static_cast<std::size_t>(Function::CHASSIS_LOCK)];
    const bool driving = run_ && !locked && !pc_direct && joint_valid && !gimbal_state_message_.chassis_inhibited;
    // 小陀螺被拒绝或被撤回（没在运行、云台不许可）之后，要拨开再拨回来才重新批准：
    // 不然云台一恢复许可（例如折叠重新锁止、重新使能），还拨着的小陀螺会突然自己转起来。
    // 例外是云台报"正在展开、展开完就许可"：这期间的请求等着，展开完直接转
    const bool spin_request = function_active_[static_cast<std::size_t>(Function::SPIN)];
    const bool spin_allowed = driving && gimbal_state_message_.spin_permitted;
    const bool spin_waiting = driving && gimbal_state_message_.spin_pending;
    spin_blocked_ = spin_request && (spin_blocked_ || (!spin_allowed && !spin_waiting));
    if (driving)
    {
        const ChassisDrive &drive = parameters_.chassis;
        // 小陀螺要云台许可（折叠云台只在展开锁止后许可），不许可时按 FREE、FOLLOW 的顺序取
        if (spin_request && spin_allowed && !spin_blocked_)
        {
            command.mode = topics::command::ChassisMode::SPIN;
            command.wz = drive.spin_rate;
        }
        else if (steering())
        {
            // 收纳转向：yaw 摇杆给 wz，底盘侧再限速、限角加速度
            command.mode = topics::command::ChassisMode::FREE;
            const float full_scale = std::fabs(drive.steer_rate_full_scale);
            command.wz = math::limit(
                input_.sticks[parameters_.manual.yaw_stick] * drive.steer_rate_full_scale, -full_scale, full_scale);
        }
        else if (function_active_[static_cast<std::size_t>(Function::FREE)] || !gimbal_state_message_.follow_permitted)
        {
            // 云台撤力或折叠在收展：只平移、不转
            command.mode = topics::command::ChassisMode::FREE;
        }
        else
        {
            command.mode = topics::command::ChassisMode::FOLLOW;
        }
        // run_ 为真时一定连着，摇杆可读
        float vx = input_.sticks[drive.vx_stick] * drive.vx_full_scale;
        float vy = input_.sticks[drive.vy_stick] * drive.vy_full_scale;
        const float speed = std::sqrt(vx * vx + vy * vy);
        if (speed > drive.maximum_speed)
        {
            // 合速度等比例缩：按轴各自钳位的话，斜着推满会偏向 45°
            const float scale = drive.maximum_speed / speed;
            vx *= scale;
            vy *= scale;
        }
        command.vx = vx;
        command.vy = vy;
    }
    report_.chassis_mode = command.mode;
    report_.chassis_locked = locked;
    report_.steering = driving && command.mode == topics::command::ChassisMode::FREE && steering();
    report_.yaw_joint_valid = joint_valid;
    chassis_publisher_.publish(command);
}

} // namespace command
