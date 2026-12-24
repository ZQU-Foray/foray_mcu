#include "gimbal/dual_yaw_gimbal.hpp"

#include "utils/math/basic_math.hpp"
#include "utils/math/quaternion.hpp"

#include <algorithm>
#include <cmath>

namespace gimbal
{

namespace
{

constexpr float DEFAULT_DT_SECONDS{0.001F};
constexpr float MAXIMUM_DT_US{100000.0F}; // 相邻两份姿态相差超过 100 ms 就不当 dt 用
constexpr float GRAVITY_M_PER_S2{9.80665F};
constexpr float UNLIMITED_RAD{1.0e6F}; // 大 yaw 没有限位
// pitch 被范围钳住的判据：钳完的目标与请求差这么多以上
constexpr float CLAMP_TOLERANCE_RAD{1.0e-4F};

bool positive(float value) noexcept
{
    return std::isfinite(value) && value > 0.0F;
}

bool valid(const DualYawGimbal::Range &range) noexcept
{
    return std::isfinite(range.minimum_rad) && std::isfinite(range.maximum_rad) &&
           range.minimum_rad < range.maximum_rad;
}

} // namespace

const AxisLoop::Parameters &DualYawGimbal::loop_parameters(const Tunable &tunable, std::size_t joint) noexcept
{
    switch (joint)
    {
    case BIG_YAW:
        return tunable.big_yaw;
    case SMALL_YAW:
        return tunable.small_yaw;
    default:
        return tunable.pitch;
    }
}

bool DualYawGimbal::tune_lqr(JointLqrEso &loop, const JointLqrEso::Parameters &parameters, bool required) noexcept
{
    const bool tuned = loop.initialized() ? loop.retune(parameters) : loop.init(parameters);
    return tuned || !required;
}

bool DualYawGimbal::init(const Config &config) noexcept
{
    initialized_ = false;
    const Parameters &p = config.parameters;
    for (const device::Joint *joint : config.joints)
    {
        if (joint == nullptr)
        {
            return false;
        }
    }
    if (!positive(p.maximum_target_rate) || !positive(p.maximum_yaw_lead_rad) ||
        !positive(p.pitch_deceleration_rad_per_second2) || !StallGuard::valid(p.stall) || p.attitude_timeout_us == 0U ||
        p.enable_timeout_us == 0U || p.command_timeout_us == 0U || !valid(p.small_yaw_range) || !valid(p.pitch_range) ||
        p.small_yaw_range.minimum_rad > 0.0F || p.small_yaw_range.maximum_rad < 0.0F)
    {
        return false;
    }
    for (const float inertia : p.inertia)
    {
        if (!positive(inertia))
        {
            return false;
        }
    }
    // 驱动在品牌驱动的 init() 里把关节接上：没接上时最大力矩为 0，组合根的初始化顺序错了在这里挡住
    for (std::size_t joint = 0U; joint < JOINT_COUNT; ++joint)
    {
        const float maximum = config.joints[joint]->maximum_torque_newton_meter();
        const float limit = p.torque_limit_newton_meter[joint];
        if (maximum <= 0.0F || !positive(limit) || limit > maximum)
        {
            return false;
        }
        // 用 PID 的关节不要求 LQR + ESO 的参数有效（切过去时整块重新检查）
        const bool lqr = p.tunable.law[joint] == static_cast<std::uint32_t>(Law::LQR_ESO);
        if (p.tunable.law[joint] > static_cast<std::uint32_t>(Law::LQR_ESO) ||
            !loops_[joint].init(loop_parameters(p.tunable, joint)) || !tune_lqr(lqr_[joint], p.tunable.lqr[joint], lqr))
        {
            return false;
        }
    }
    if (!yaw_split_.init(p.yaw_split) || !chain_.init(p.chain))
    {
        return false;
    }
    config_ = config;
    report_ = Report{};
    attitude_message_ = {};
    command_message_ = {};
    chassis_mode_ = topics::command::ChassisMode::DISABLED;
    attitude_received_us_ = 0U;
    attitude_timestamp_us_ = 0U;
    command_fresh_.reset();
    attitude_fresh_.reset();
    dt_seconds_ = DEFAULT_DT_SECONDS;
    has_attitude_ = false;
    mode_ = Mode::DISABLED;
    reason_ = DisableReason::NONE;
    output_stop_reason_ = DisableReason::NONE;
    enable_start_us_ = 0U;
    yaw_target_rad_ = 0.0F;
    pitch_target_rad_ = 0.0F;
    yaw_rate_feedforward_ = 0.0F;
    pitch_rate_feedforward_ = 0.0F;
    follow_bound_rad_ = math::PI;
    torque_.fill(0.0F);
    gravity_.fill(0.0F);
    compensation_.fill(0.0F);
    joint_target_rad_.fill(0.0F);
    spin_permitted_ = false;
    enable_failure_count_ = 0U;
    // 参数组先填成 params.hpp 的值，调试器一打开就看到当前值
    parameters_.init(p.tunable);
    excitation_.reset();
    capture_.init(config.capture_buffer, config.capture_capacity);
    new_attitude_ = false;
    excited_ = false;
    state_publisher_ = topics::gimbal::state.claim_publisher();
    if (!state_publisher_)
    {
        return false;
    }
    initialized_ = true;
    disable(DisableReason::NONE);
    finish(0U, derive());
    return true;
}

void DualYawGimbal::step(hal::os::Microseconds now) noexcept
{
    if (!initialized_)
    {
        return;
    }
    const bool new_attitude = read_inputs(now);
    new_attitude_ = new_attitude;
    if (new_attitude)
    {
        // 在线调参：每份新姿态都处理一次，不管当前是什么模式（没出力时改最安全，也要当场看到生效或被拒）
        apply_parameters();
    }
    const Derived derived = derive();

    const DisableReason stop = stop_reason(now);
    if (stop != DisableReason::NONE)
    {
        disable(stop);
        finish(now, derived);
        return;
    }

    if (mode_ == Mode::DISABLED)
    {
        if (!device::enable_all(config_.joints.data(), config_.joints.size()))
        {
            reason_ = DisableReason::JOINT_UNAVAILABLE;
            finish(now, derived);
            return; // 下一轮再试
        }
        mode_ = Mode::ENABLING;
        enable_start_us_ = now;
        output_stop_reason_ = DisableReason::NONE;
    }

    if (mode_ == Mode::ENABLING)
    {
        if (all_joints_enabled() && derived.valid)
        {
            enter_running(derived);
        }
        else if (hal::os::has_elapsed(enable_start_us_, config_.parameters.enable_timeout_us, now))
        {
            ++enable_failure_count_;
            disable(DisableReason::ENABLE_TIMEOUT);
            finish(now, derived);
            return;
        }
        else
        {
            // 等确认期间每轮都给 0 力矩：超过指令超时驱动就按 0 力矩发
            torque_.fill(0.0F);
            (void)command_torque();
            finish(now, derived);
            return;
        }
    }

    if (!new_attitude)
    {
        // 没有新姿态：同一个测量值再积一次分等于把积分放大，重发上一拍的力矩
        (void)command_torque();
        finish(now, derived);
        return;
    }
    run(now, derived);
    finish(now, derived);
}

bool DualYawGimbal::read_inputs(hal::os::Microseconds now) noexcept
{
    bool new_attitude = false;
    topics::imu::Attitude attitude{};
    if (attitude_.update(attitude))
    {
        new_attitude = true;
        // 新鲜度按收到的时刻判断（本轮的 now），dt 用相邻两份姿态的采样时刻之差
        attitude_received_us_ = now;
        attitude_fresh_.mark(now);
        if (has_attitude_)
        {
            const std::int32_t delta = static_cast<std::int32_t>(attitude.timestamp_us - attitude_timestamp_us_);
            dt_seconds_ = (static_cast<float>(delta) > 0.0F && static_cast<float>(delta) < MAXIMUM_DT_US)
                              ? hal::os::to_seconds(static_cast<hal::os::Microseconds>(delta))
                              : DEFAULT_DT_SECONDS;
        }
        attitude_message_ = attitude;
        attitude_timestamp_us_ = attitude.timestamp_us;
        has_attitude_ = true;
    }
    topics::command::Gimbal command{};
    if (command_.update(command))
    {
        command_message_ = command;
        command_fresh_.mark(now);
    }
    topics::command::Chassis chassis{};
    if (chassis_.update(chassis))
    {
        chassis_mode_ = chassis.mode;
    }
    // 每轮锁存：过期过的姿态与指令，断更多久都不会因为时刻回绕又算新鲜
    (void)attitude_fresh_.update(config_.parameters.attitude_timeout_us, now);
    (void)command_fresh_.update(config_.parameters.command_timeout_us, now);
    return new_attitude;
}

DualYawGimbal::Derived DualYawGimbal::derive() const noexcept
{
    Derived derived{};
    derived.valid = false;
    for (std::size_t joint = 0U; joint < JOINT_COUNT; ++joint)
    {
        const device::JointState &state = config_.joints[joint]->state();
        derived.angle_rad[joint] = state.position_rad;
        derived.rate[joint] = state.velocity_rad_per_second;
    }
    if (!has_attitude_ || !attitude_message_.valid)
    {
        return derived;
    }
    math::Quaternion orientation{attitude_message_.quaternion[0],
                                 attitude_message_.quaternion[1],
                                 attitude_message_.quaternion[2],
                                 attitude_message_.quaternion[3]};
    if (!math::normalize(orientation))
    {
        return derived;
    }
    const float big_yaw_world = math::to_euler_zyx_radians(orientation).x;
    const math::Vector3 rate_world = math::rotate(orientation,
                                                  math::Vector3{attitude_message_.gyro_rad_per_sec[0],
                                                                attitude_message_.gyro_rad_per_sec[1],
                                                                attitude_message_.gyro_rad_per_sec[2]});
    const float theta = derived.angle_rad[BIG_YAW];
    derived.chassis_yaw_rad = big_yaw_world - theta;
    derived.chassis_yaw_rate = rate_world.z - derived.rate[BIG_YAW];

    // 重力：世界系 → 大 yaw 系 → 底盘系（底盘系 = 大 yaw 系绕 z 转 θ）
    const math::Vector3 gravity_big = math::rotate_inverse(orientation, math::Vector3{0.0F, 0.0F, -GRAVITY_M_PER_S2});
    const float cos_theta = std::cos(theta);
    const float sin_theta = std::sin(theta);
    derived.gravity = math::Vector3{cos_theta * gravity_big.x - sin_theta * gravity_big.y,
                                    sin_theta * gravity_big.x + cos_theta * gravity_big.y,
                                    gravity_big.z};

    // 大 yaw 系沿枪管水平方向（小 yaw 角）的倾角：那个方向往上翘时枪管抬头，低头为正所以取负
    const float small = derived.angle_rad[SMALL_YAW];
    const math::Vector3 heading_world =
        math::rotate(orientation, math::Vector3{std::cos(small), std::sin(small), 0.0F});
    derived.tilt_rad = -std::asin(math::limit(heading_world.z, -1.0F, 1.0F));

    derived.barrel_yaw_rad = math::wrap_pi(big_yaw_world + small);
    derived.barrel_pitch_rad = derived.tilt_rad + derived.angle_rad[PITCH];
    derived.barrel_yaw_rate = rate_world.z + derived.rate[SMALL_YAW];
    derived.barrel_pitch_rate = derived.rate[PITCH];
    bool finite = std::isfinite(derived.chassis_yaw_rad) && std::isfinite(derived.chassis_yaw_rate) &&
                  math::is_finite(derived.gravity) && std::isfinite(derived.tilt_rad) &&
                  std::isfinite(derived.barrel_pitch_rad) && std::isfinite(derived.barrel_yaw_rate) &&
                  std::isfinite(derived.barrel_pitch_rate);
    for (std::size_t joint = 0U; joint < JOINT_COUNT; ++joint)
    {
        finite = finite && std::isfinite(derived.angle_rad[joint]) && std::isfinite(derived.rate[joint]);
    }
    derived.valid = finite;
    return derived;
}

DualYawGimbal::DisableReason DualYawGimbal::stop_reason(hal::os::Microseconds now) const noexcept
{
    if (!config_.parameters.joints_calibrated)
    {
        return DisableReason::UNCALIBRATED;
    }
    if (!has_attitude_ || !attitude_message_.valid)
    {
        return DisableReason::IMU_INVALID;
    }
    if (attitude_message_.state == topics::imu::State::SETTLING)
    {
        return DisableReason::IMU_SETTLING;
    }
    if (!attitude_fresh_.fresh(config_.parameters.attitude_timeout_us, now))
    {
        return DisableReason::IMU_STALE;
    }
    // 按根因的优先级一遍一遍看：一台故障、另一台同时掉了，报故障
    for (const device::Joint *joint : config_.joints)
    {
        if (joint->state().fault)
        {
            return DisableReason::JOINT_FAULT;
        }
    }
    for (const device::Joint *joint : config_.joints)
    {
        if (!joint->available())
        {
            return DisableReason::JOINT_UNAVAILABLE;
        }
    }
    if (mode_ == Mode::RUNNING)
    {
        for (const device::Joint *joint : config_.joints)
        {
            if (!joint->state().enabled)
            {
                return DisableReason::JOINT_DROPPED; // 三个关节串在一起，掉一路就全撤
            }
        }
    }
    // 大疆协议的电调没有使能确认，上面几项在反馈断了时都还成立：没有反馈时关节角是 0 或断之前的旧值，
    // 拿它闭环会一直出力。没反馈就不使能，运行中断了整组撤力
    for (const device::Joint *joint : config_.joints)
    {
        const device::JointState &state = joint->state();
        if (!state.online || !state.feedback_valid)
        {
            return DisableReason::JOINT_OFFLINE;
        }
    }
    return DisableReason::NONE;
}

bool DualYawGimbal::all_joints_enabled() const noexcept
{
    return std::all_of(config_.joints.begin(),
                       config_.joints.end(),
                       [](const device::Joint *joint) noexcept { return joint->state().enabled; });
}

topics::command::GimbalMode DualYawGimbal::current_command_mode(hal::os::Microseconds now) const noexcept
{
    if (!command_fresh_.fresh(config_.parameters.command_timeout_us, now))
    {
        return topics::command::GimbalMode::HOLD;
    }
    return command_message_.mode;
}

void DualYawGimbal::enter_running(const Derived &derived) noexcept
{
    for (AxisLoop &loop : loops_)
    {
        loop.reset();
    }
    for (StallGuard &guard : stall_)
    {
        guard.reset();
    }
    yaw_split_.reset(derived.angle_rad[BIG_YAW]);
    yaw_target_rad_ = derived.barrel_yaw_rad;
    pitch_target_rad_ = derived.barrel_pitch_rad;
    yaw_rate_feedforward_ = 0.0F;
    pitch_rate_feedforward_ = 0.0F;
    mode_ = Mode::RUNNING;
}

void DualYawGimbal::apply_target(topics::command::GimbalMode command_mode, const Derived &derived) noexcept
{
    const float maximum = config_.parameters.maximum_target_rate;
    switch (command_mode)
    {
    case topics::command::GimbalMode::HOLD:
        yaw_rate_feedforward_ = 0.0F;
        pitch_rate_feedforward_ = 0.0F;
        break;

    case topics::command::GimbalMode::RATE:
    {
        yaw_rate_feedforward_ = math::limit(command_message_.yaw_rate, -maximum, maximum);
        pitch_rate_feedforward_ = math::limit(command_message_.pitch_rate, -maximum, maximum);
        yaw_target_rad_ = math::wrap_pi(yaw_target_rad_ + yaw_rate_feedforward_ * dt_seconds_);
        // 大 yaw 被跟随窗口限着、小 yaw 到了行程时枪管追不上：目标最多领先这么多，摇杆一直推也不越积越多
        const float lead_limit = config_.parameters.maximum_yaw_lead_rad;
        const float lead = math::wrap_pi(yaw_target_rad_ - derived.barrel_yaw_rad);
        if (std::fabs(lead) > lead_limit)
        {
            yaw_target_rad_ = math::wrap_pi(derived.barrel_yaw_rad + std::copysign(lead_limit, lead));
            if (yaw_rate_feedforward_ * lead > 0.0F)
            {
                yaw_rate_feedforward_ = 0.0F;
            }
        }
        pitch_target_rad_ += pitch_rate_feedforward_ * dt_seconds_;
        break;
    }

    case topics::command::GimbalMode::ABSOLUTE:
    {
        // 朝指令目标平滑：每拍最多走 maximum × dt。被限速时前馈用实际走过的速度
        const float yaw_step = math::wrap_pi(command_message_.yaw_rad - yaw_target_rad_);
        if (std::fabs(yaw_step) <= maximum * dt_seconds_)
        {
            yaw_target_rad_ = math::wrap_pi(command_message_.yaw_rad);
            yaw_rate_feedforward_ = command_message_.yaw_rate;
        }
        else
        {
            const float direction = yaw_step > 0.0F ? 1.0F : -1.0F;
            yaw_target_rad_ = math::wrap_pi(yaw_target_rad_ + direction * maximum * dt_seconds_);
            yaw_rate_feedforward_ = direction * maximum;
        }
        const float pitch_step = command_message_.pitch_rad - pitch_target_rad_;
        if (std::fabs(pitch_step) <= maximum * dt_seconds_)
        {
            pitch_target_rad_ = command_message_.pitch_rad;
            pitch_rate_feedforward_ = command_message_.pitch_rate;
        }
        else
        {
            const float direction = pitch_step > 0.0F ? 1.0F : -1.0F;
            pitch_target_rad_ += direction * maximum * dt_seconds_;
            pitch_rate_feedforward_ = direction * maximum;
        }
        break;
    }
    }
}

void DualYawGimbal::run(hal::os::Microseconds now, const Derived &derived) noexcept
{
    if (!derived.valid)
    {
        disable(DisableReason::MEASUREMENT_INVALID);
        return;
    }
    if (run_excitation(derived))
    {
        return;
    }
    apply_target(current_command_mode(now), derived);

    // ---- 大小 yaw ----
    const YawSplit::Input yaw_input{chassis_mode_,
                                    math::wrap_pi(yaw_target_rad_ - derived.chassis_yaw_rad),
                                    yaw_rate_feedforward_ - derived.chassis_yaw_rate,
                                    derived.angle_rad[BIG_YAW],
                                    derived.rate[BIG_YAW],
                                    math::PI};
    YawSplit::Output yaw_output{};
    yaw_split_.step_big_yaw(yaw_input, dt_seconds_, yaw_output);
    const Range &small_range = config_.parameters.small_yaw_range;
    YawSplit::small_yaw(yaw_input, small_range.minimum_rad, small_range.maximum_rad, yaw_output);
    follow_bound_rad_ = yaw_output.follow_bound_rad;

    // ---- pitch：相对底盘平面，钳到范围，往端点走时提前减速；被钳住或限速时把结果写回世界系目标
    //      （摇杆一直推也不积分饱和） ----
    const Range &pitch_range = config_.parameters.pitch_range;
    const float pitch_wanted = pitch_target_rad_ - derived.tilt_rad;
    const float pitch_clamped = math::limit(pitch_wanted, pitch_range.minimum_rad, pitch_range.maximum_rad);
    const bool clamped = std::fabs(pitch_clamped - pitch_wanted) > CLAMP_TOLERANCE_RAD;
    const RangeApproach approach = approach_range(joint_target_rad_[PITCH],
                                                  pitch_clamped,
                                                  clamped ? 0.0F : pitch_rate_feedforward_,
                                                  pitch_range.minimum_rad,
                                                  pitch_range.maximum_rad,
                                                  config_.parameters.pitch_deceleration_rad_per_second2,
                                                  dt_seconds_);
    const float pitch_joint = approach.angle_rad;
    const float pitch_rate = approach.rate;
    if (clamped || approach.braked)
    {
        pitch_target_rad_ = pitch_joint + derived.tilt_rad;
        pitch_rate_feedforward_ = pitch_rate;
    }

    std::array<float, JOINT_COUNT> target_angle{yaw_output.big_yaw_rad, yaw_output.small_yaw_rad, pitch_joint};
    std::array<float, JOINT_COUNT> target_rate{yaw_output.big_yaw_rate, yaw_output.small_yaw_rate, pitch_rate};
    // 卡滞：目标停在卡住的位置，不再顶着力矩上限。pitch 还往卡住的方向推时世界系目标写回（摇杆一直推也不累积），
    // 往回推的不写回，攒够解除的距离就照常跟踪
    const bool pitch_pushing_into = stall_[PITCH].pushing_into(target_angle[PITCH]);
    for (std::size_t joint = 0U; joint < JOINT_COUNT; ++joint)
    {
        const StallGuard::Output guarded = stall_[joint].update(config_.parameters.stall,
                                                                dt_seconds_,
                                                                target_angle[joint],
                                                                target_rate[joint],
                                                                derived.angle_rad[joint],
                                                                derived.rate[joint],
                                                                torque_[joint],
                                                                config_.parameters.torque_limit_newton_meter[joint]);
        target_angle[joint] = guarded.angle_rad;
        target_rate[joint] = guarded.rate;
        if (guarded.latched)
        {
            loops_[joint].reset();
            lqr_[joint].reset();
        }
    }
    if (pitch_pushing_into && stall_[PITCH].stalled())
    {
        pitch_target_rad_ = stall_[PITCH].held_rad() + derived.tilt_rad;
        pitch_rate_feedforward_ = 0.0F;
    }
    drive(target_angle, target_rate, derived);
}

void DualYawGimbal::drive(const std::array<float, JOINT_COUNT> &target_angle,
                          const std::array<float, JOINT_COUNT> &target_rate,
                          const Derived &derived) noexcept
{
    joint_target_rad_ = target_angle;

    // ---- 重力前馈 ----
    gravity_.fill(0.0F);
    std::array<float, JOINT_COUNT> holding{};
    if (chain_.update(derived.angle_rad) && chain_.holding_torque(derived.gravity, holding))
    {
        gravity_ = holding;
    }

    for (std::size_t joint = 0U; joint < JOINT_COUNT; ++joint)
    {
        const float angle = derived.angle_rad[joint];
        const float rate = derived.rate[joint];
        const AxisLoop::Measurement measurement{angle, rate, rate};
        const AxisLoop::Reference reference{target_angle[joint], target_rate[joint], 0.0F};
        const bool lqr = config_.parameters.tunable.law[joint] == static_cast<std::uint32_t>(Law::LQR_ESO);
        const AxisLoop::Output output =
            lqr ? lqr_[joint].update(measurement, reference, config_.parameters.inertia[joint], dt_seconds_)
                : loops_[joint].update(measurement, reference, dt_seconds_);
        const float limit = config_.parameters.torque_limit_newton_meter[joint];
        const float total = math::limit(output.torque + gravity_[joint], -limit, limit);
        // apply() 收到的是总限幅之后、去掉重力前馈的那一份
        if (lqr)
        {
            lqr_[joint].apply(total - gravity_[joint]);
        }
        else
        {
            loops_[joint].apply(total - gravity_[joint]);
        }
        torque_[joint] = total;
        compensation_[joint] = output.diagnostics.compensation_newton_meter;
    }
    (void)command_torque();
}

bool DualYawGimbal::run_excitation(const Derived &derived) noexcept
{
    JointExcitation::Input input{};
    for (std::size_t joint = 0U; joint < JOINT_COUNT; ++joint)
    {
        input.angle_rad[joint] = derived.angle_rad[joint];
        input.rate[joint] = derived.rate[joint];
        input.torque_limit_newton_meter[joint] = config_.parameters.torque_limit_newton_meter[joint];
    }
    const auto range = [](const Range &r) { return JointRange{r.minimum_rad, r.maximum_rad}; };
    input.range = {{{-UNLIMITED_RAD, UNLIMITED_RAD},
                    range(config_.parameters.small_yaw_range),
                    range(config_.parameters.pitch_range),
                    {}}};
    input.joint_count = JOINT_COUNT;
    input.chassis_disabled = chassis_mode_ == topics::command::ChassisMode::DISABLED;
    input.dt_seconds = dt_seconds_;
    const JointExcitation::Output output = excitation_.step(input);
    if (output.action == JointExcitation::Action::PASS)
    {
        if (excited_)
        {
            // 激励结束：从当时的角度重新开始，不跳回激励之前的瞄准目标
            excited_ = false;
            enter_running(derived);
        }
        return false;
    }
    excited_ = true;
    // 瞄准目标跟着枪管走，仲裁看到的是当前指向
    yaw_target_rad_ = derived.barrel_yaw_rad;
    pitch_target_rad_ = derived.barrel_pitch_rad;
    yaw_rate_feedforward_ = 0.0F;
    pitch_rate_feedforward_ = 0.0F;
    follow_bound_rad_ = math::PI;
    if (output.action == JointExcitation::Action::LIMP)
    {
        gravity_.fill(0.0F);
        compensation_.fill(0.0F);
        for (std::size_t joint = 0U; joint < JOINT_COUNT; ++joint)
        {
            torque_[joint] = output.torque_newton_meter[joint];
            joint_target_rad_[joint] = derived.angle_rad[joint];
            loops_[joint].reset();
            lqr_[joint].reset();
        }
        (void)command_torque();
        return true;
    }
    std::array<float, JOINT_COUNT> target_angle{};
    std::array<float, JOINT_COUNT> target_rate{};
    for (std::size_t joint = 0U; joint < JOINT_COUNT; ++joint)
    {
        target_angle[joint] = output.angle_rad[joint];
        target_rate[joint] = output.rate[joint];
    }
    drive(target_angle, target_rate, derived);
    return true;
}

bool DualYawGimbal::command_torque() noexcept
{
    bool written = true;
    for (std::size_t joint = 0U; joint < JOINT_COUNT; ++joint)
    {
        written = config_.joints[joint]->set_torque(torque_[joint]) && written;
    }
    if (!written)
    {
        disable(DisableReason::COMMAND_REJECTED); // 关节拒绝了指令（掉线、故障、被撤销出力）
    }
    return written;
}

void DualYawGimbal::disable(DisableReason reason) noexcept
{
    if (mode_ != Mode::DISABLED)
    {
        output_stop_reason_ = reason; // 掉出出力状态的那一刻：保留到下次使能
    }
    device::disable_all(config_.joints.data(), config_.joints.size());
    for (AxisLoop &loop : loops_)
    {
        loop.reset();
    }
    for (JointLqrEso &loop : lqr_)
    {
        loop.reset();
    }
    compensation_.fill(0.0F);
    reason_ = reason;
    mode_ = Mode::DISABLED;
    torque_.fill(0.0F);
    gravity_.fill(0.0F);
    yaw_rate_feedforward_ = 0.0F;
    pitch_rate_feedforward_ = 0.0F;
    follow_bound_rad_ = math::PI;
}

void DualYawGimbal::finish(hal::os::Microseconds now, const Derived &derived) noexcept
{
    const bool running = mode_ == Mode::RUNNING;
    if (!running)
    {
        excitation_.idle();
        excited_ = false;
    }
    const bool engaged = excitation_.engaged();
    if (!running && derived.valid)
    {
        // 不出力时目标跟着测量走：仲裁算接管范围用的是当前指向，一使能也从这里开始
        yaw_target_rad_ = derived.barrel_yaw_rad;
        pitch_target_rad_ = derived.barrel_pitch_rad;
    }
    if (!running)
    {
        joint_target_rad_ = derived.angle_rad;
    }
    // 没有折叠：正在出力就可以小陀螺
    spin_permitted_ = running && !engaged;

    const device::JointState &big_yaw = config_.joints[BIG_YAW]->state();
    topics::gimbal::State state{};
    state.mode = current_command_mode(now);
    state.yaw_rad = derived.barrel_yaw_rad;
    state.pitch_rad = derived.barrel_pitch_rad;
    state.yaw_rate = derived.barrel_yaw_rate;
    state.pitch_rate = derived.barrel_pitch_rate;
    state.yaw_target_rad = math::wrap_pi(yaw_target_rad_);
    state.pitch_target_rad = pitch_target_rad_;
    state.yaw_joint_rad = big_yaw.position_rad;
    state.yaw_joint_rate = big_yaw.velocity_rad_per_second;
    // 零点没标定时关节角是按占位零点算的：底盘拿它跟随会转向错误的"前方"，所以报不可信，底盘保持 DISABLED
    state.yaw_joint_valid =
        config_.parameters.joints_calibrated && big_yaw.online && big_yaw.feedback_valid && big_yaw.position_absolute;
    state.spin_permitted = spin_permitted_;
    state.spin_pending = false; // 没有折叠
    state.chassis_inhibited = engaged;
    // 撤力时不许跟随：大 yaw 会被底盘带着走，跟随一直追
    state.follow_permitted = running;
    state.timestamp_us = now;
    state_publisher_.publish(state);

    report_.mode = mode_;
    report_.last_disable_reason = reason_;
    report_.output_stop_reason = output_stop_reason_;
    report_.imu_state = attitude_message_.state;
    report_.attitude_valid = has_attitude_ && attitude_message_.valid;
    report_.last_attitude_us = attitude_received_us_;
    report_.command = state.mode;
    report_.chassis = chassis_mode_;
    report_.chassis_yaw_rad = derived.chassis_yaw_rad;
    report_.chassis_yaw_rate = derived.chassis_yaw_rate;
    report_.tilt_rad = derived.tilt_rad;
    report_.barrel_yaw_rad = derived.barrel_yaw_rad;
    report_.barrel_pitch_rad = derived.barrel_pitch_rad;
    report_.yaw_target_rad = state.yaw_target_rad;
    report_.pitch_target_rad = pitch_target_rad_;
    report_.follow_bound_rad = follow_bound_rad_;
    report_.spin_permitted = spin_permitted_;
    for (std::size_t joint = 0U; joint < JOINT_COUNT; ++joint)
    {
        const device::Joint &motor = *config_.joints[joint];
        const device::JointState &joint_state = motor.state();
        report_.joint_rad[joint] = joint_state.position_rad;
        report_.joint_target_rad[joint] = joint_target_rad_[joint];
        report_.stalled[joint] = stall_[joint].stalled();
        report_.stall_count[joint] = stall_[joint].count();
        report_.torque_newton_meter[joint] = torque_[joint];
        report_.gravity_newton_meter[joint] = gravity_[joint];
        report_.compensation_newton_meter[joint] = compensation_[joint];
        report_.law[joint] = config_.parameters.tunable.law[joint];
        report_.disturbance[joint] =
            report_.law[joint] == static_cast<std::uint32_t>(Law::LQR_ESO) ? lqr_[joint].disturbance() : 0.0F;
        report_.available[joint] = motor.available();
        report_.online[joint] = joint_state.online;
        report_.fault[joint] = joint_state.fault;
        report_.enabled[joint] = joint_state.enabled;
    }
    report_.enable_failure_count = enable_failure_count_;
    if (new_attitude_)
    {
        capture_sample(derived);
    }
}

void DualYawGimbal::capture_sample(const Derived &derived) noexcept
{
    CaptureSample sample{};
    sample.time_us = attitude_timestamp_us_;
    sample.mode = static_cast<std::uint32_t>(mode_);
    sample.excitation = static_cast<std::uint32_t>(excitation_.report().result);
    sample.barrel_pitch_rad = derived.barrel_pitch_rad;
    sample.tilt_rad = derived.tilt_rad;
    sample.chassis_yaw_rate = derived.chassis_yaw_rate;
    sample.angle_rad = derived.angle_rad;
    sample.rate = derived.rate;
    sample.target_rad = report_.joint_target_rad;
    sample.torque = torque_;
    sample.gravity = gravity_;
    for (std::size_t joint = 0U; joint < JOINT_COUNT; ++joint)
    {
        sample.feedback_torque[joint] = config_.joints[joint]->state().torque_newton_meter;
    }
    capture_.push(sample);
}

void DualYawGimbal::apply_parameters() noexcept
{
    Tunable candidate{};
    if (!parameters_.take(candidate))
    {
        return;
    }
    // 在控制律的副本上各调一次：全部通过才换上去，有一项不行就整块都不生效
    std::array<AxisLoop, JOINT_COUNT> candidates = loops_;
    std::array<JointLqrEso, JOINT_COUNT> lqr_candidates = lqr_;
    for (std::size_t joint = 0U; joint < JOINT_COUNT; ++joint)
    {
        const std::uint32_t law = candidate.law[joint];
        if (law > static_cast<std::uint32_t>(Law::LQR_ESO) ||
            !candidates[joint].retune(loop_parameters(candidate, joint)) ||
            !tune_lqr(lqr_candidates[joint], candidate.lqr[joint], law == static_cast<std::uint32_t>(Law::LQR_ESO)))
        {
            parameters_.reject(config_.parameters.tunable);
            return;
        }
        if (law != config_.parameters.tunable.law[joint])
        {
            // 换控制律的关节：两种控制律的状态都清掉，新的那个从测量开始
            candidates[joint].reset();
            lqr_candidates[joint].reset();
        }
    }
    loops_ = candidates;
    lqr_ = lqr_candidates;
    config_.parameters.tunable = candidate;
    parameters_.accept();
}

} // namespace gimbal
