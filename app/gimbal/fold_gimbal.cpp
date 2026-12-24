#include "gimbal/fold_gimbal.hpp"

#include "gimbal/yaw_split.hpp"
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
// pitch 被形态范围钳住的判据：姿态管理给的目标与请求差这么多以上
constexpr float CLAMP_TOLERANCE_RAD{1.0e-4F};
// 折叠激励时 pitch 偏离补偿目标超过这么多就停（仿真里正常跟踪不到 0.01 rad；模型里枪管相对补偿姿态
// 低头约 4° 碰到软缓冲板、约 8° 碰到硬缓冲板）
constexpr float FOLD_EXCITATION_PITCH_TOLERANCE_RAD{0.05F};

bool positive(float value) noexcept
{
    return std::isfinite(value) && value > 0.0F;
}

} // namespace

const AxisLoop::Parameters &FoldGimbal::loop_parameters(const Tunable &tunable, std::size_t joint) noexcept
{
    switch (joint)
    {
    case FoldPosture::BIG_YAW:
        return tunable.big_yaw;
    case FoldPosture::SMALL_YAW:
        return tunable.small_yaw;
    case FoldPosture::FOLD_MOTOR:
        return tunable.fold;
    default:
        return tunable.pitch;
    }
}

std::array<float, FoldGimbal::JOINT_COUNT> FoldGimbal::inertia(float motor_rad) const noexcept
{
    const InertiaTable &table = config_.parameters.inertia;
    if (!(motor_rad > table.motor_rad[0U])) // 也接住 NaN
    {
        return table.inertia[0U];
    }
    for (std::size_t i = 1U; i < INERTIA_SAMPLES; ++i)
    {
        if (motor_rad <= table.motor_rad[i])
        {
            const float weight = (motor_rad - table.motor_rad[i - 1U]) / (table.motor_rad[i] - table.motor_rad[i - 1U]);
            std::array<float, JOINT_COUNT> value{};
            for (std::size_t joint = 0U; joint < JOINT_COUNT; ++joint)
            {
                const float low = table.inertia[i - 1U][joint];
                value[joint] = low + weight * (table.inertia[i][joint] - low);
            }
            return value;
        }
    }
    return table.inertia[INERTIA_SAMPLES - 1U];
}

bool FoldGimbal::inertia_valid(const InertiaTable &table) noexcept
{
    for (std::size_t i = 0U; i < INERTIA_SAMPLES; ++i)
    {
        if (!std::isfinite(table.motor_rad[i]) || (i > 0U && !(table.motor_rad[i] > table.motor_rad[i - 1U])))
        {
            return false;
        }
        for (const float value : table.inertia[i])
        {
            if (!positive(value))
            {
                return false;
            }
        }
    }
    return true;
}

bool FoldGimbal::tune_lqr(JointLqrEso &loop, const JointLqrEso::Parameters &parameters, bool required) noexcept
{
    const bool tuned = loop.initialized() ? loop.retune(parameters) : loop.init(parameters);
    return tuned || !required;
}

bool FoldGimbal::init(const Config &config) noexcept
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
        !positive(p.stowed_yaw_rate_rad_per_second) || !positive(p.stowed_yaw_acceleration_rad_per_second2) ||
        !positive(p.pitch_deceleration_rad_per_second2) || !StallGuard::valid(p.stall) || p.attitude_timeout_us == 0U ||
        p.enable_timeout_us == 0U || p.command_timeout_us == 0U || !inertia_valid(p.inertia))
    {
        return false;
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
    if (!posture_.init(p.posture) || !four_bar_.init(p.posture.four_bar) || !chain_.init(p.chain))
    {
        return false;
    }
    config_ = config;
    report_ = Report{};
    posture_output_ = FoldPosture::Output{};
    attitude_message_ = {};
    command_message_ = {};
    chassis_mode_ = topics::command::ChassisMode::DISABLED;
    attitude_received_us_ = 0U;
    attitude_timestamp_us_ = 0U;
    command_fresh_.reset();
    attitude_fresh_.reset();
    dt_seconds_ = DEFAULT_DT_SECONDS;
    has_attitude_ = false;
    deploy_ = false;
    mode_ = Mode::DISABLED;
    reason_ = DisableReason::NONE;
    output_stop_reason_ = DisableReason::NONE;
    enable_start_us_ = 0U;
    yaw_target_rad_ = 0.0F;
    pitch_target_rad_ = 0.0F;
    yaw_rate_feedforward_ = 0.0F;
    holding_rate_ = 0.0F;
    pitch_rate_feedforward_ = 0.0F;
    torque_.fill(0.0F);
    gravity_.fill(0.0F);
    compensation_.fill(0.0F);
    inertia_.fill(0.0F);
    spin_permitted_ = false;
    spin_pending_ = false;
    enable_failure_count_ = 0U;
    // 参数组先填成 params.hpp 的值，调试器一打开就看到当前值
    parameters_.init(p.tunable);
    excitation_.reset();
    capture_.init(config.capture_buffer, config.capture_capacity);
    new_attitude_ = false;
    excited_ = false;
    deployed_window_s_ = 0.0F;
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

void FoldGimbal::step(hal::os::Microseconds now) noexcept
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

bool FoldGimbal::read_inputs(hal::os::Microseconds now) noexcept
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
        deploy_ = command.deploy;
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

FoldGimbal::Derived FoldGimbal::derive() const noexcept
{
    Derived derived{};
    derived.valid = false;
    std::array<float, JOINT_COUNT> angle{};
    std::array<float, JOINT_COUNT> rate{};
    for (std::size_t joint = 0U; joint < JOINT_COUNT; ++joint)
    {
        const device::JointState &state = config_.joints[joint]->state();
        angle[joint] = state.position_rad;
        rate[joint] = state.velocity_rad_per_second;
    }
    derived.posture.angle_rad = angle;
    derived.posture.rate = rate;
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
    const float theta = angle[FoldPosture::BIG_YAW];
    derived.posture.chassis_yaw_rad = big_yaw_world - theta;
    derived.posture.chassis_yaw_rate = rate_world.z - rate[FoldPosture::BIG_YAW];

    // 重力：世界系 → 大 yaw 系 → 底盘系（底盘系 = 大 yaw 系绕 z 转 θ）
    const math::Vector3 gravity_big = math::rotate_inverse(orientation, math::Vector3{0.0F, 0.0F, -GRAVITY_M_PER_S2});
    const float cos_theta = std::cos(theta);
    const float sin_theta = std::sin(theta);
    derived.gravity = math::Vector3{cos_theta * gravity_big.x - sin_theta * gravity_big.y,
                                    sin_theta * gravity_big.x + cos_theta * gravity_big.y,
                                    gravity_big.z};

    // 大 yaw 系沿枪管水平方向（小 yaw 角）的倾角：那个方向往上翘时枪管抬头，低头为正所以取负
    const float small = angle[FoldPosture::SMALL_YAW];
    const math::Vector3 heading_world =
        math::rotate(orientation, math::Vector3{std::cos(small), std::sin(small), 0.0F});
    derived.tilt_rad = -std::asin(math::limit(heading_world.z, -1.0F, 1.0F));

    float fold = posture_output_.fold_rad;
    float ratio = posture_output_.fold_ratio;
    float fold_now = 0.0F;
    float ratio_now = 0.0F;
    if (four_bar_.output(angle[FoldPosture::FOLD_MOTOR], fold_now, ratio_now))
    {
        fold = fold_now;
        ratio = ratio_now;
    }
    derived.fold_rad = fold;
    derived.barrel_yaw_rad = math::wrap_pi(big_yaw_world + small);
    derived.barrel_pitch_rad = derived.tilt_rad + fold + angle[FoldPosture::PITCH];
    derived.barrel_yaw_rate = rate_world.z + rate[FoldPosture::SMALL_YAW];
    derived.barrel_pitch_rate = ratio * rate[FoldPosture::FOLD_MOTOR] + rate[FoldPosture::PITCH];
    derived.valid = std::isfinite(derived.posture.chassis_yaw_rad) && std::isfinite(derived.posture.chassis_yaw_rate) &&
                    math::is_finite(derived.gravity) && std::isfinite(derived.tilt_rad) &&
                    std::isfinite(derived.barrel_pitch_rad) && std::isfinite(derived.barrel_yaw_rate) &&
                    std::isfinite(derived.barrel_pitch_rate);
    return derived;
}

FoldGimbal::DisableReason FoldGimbal::stop_reason(hal::os::Microseconds now) const noexcept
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
                return DisableReason::JOINT_DROPPED; // 四个关节串在一起，掉一路就全撤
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

bool FoldGimbal::all_joints_enabled() const noexcept
{
    return std::all_of(config_.joints.begin(),
                       config_.joints.end(),
                       [](const device::Joint *joint) noexcept { return joint->state().enabled; });
}

topics::command::GimbalMode FoldGimbal::current_command_mode(hal::os::Microseconds now) const noexcept
{
    if (!command_fresh_.fresh(config_.parameters.command_timeout_us, now))
    {
        return topics::command::GimbalMode::HOLD;
    }
    return command_message_.mode;
}

void FoldGimbal::enter_running(const Derived &derived) noexcept
{
    for (AxisLoop &loop : loops_)
    {
        loop.reset();
    }
    for (StallGuard &guard : stall_)
    {
        guard.reset();
    }
    posture_.reset(derived.posture);
    yaw_target_rad_ = derived.barrel_yaw_rad;
    pitch_target_rad_ = derived.barrel_pitch_rad;
    yaw_rate_feedforward_ = 0.0F;
    holding_rate_ = 0.0F;
    pitch_rate_feedforward_ = 0.0F;
    mode_ = Mode::RUNNING;
}

float FoldGimbal::holding_rate(float wanted) noexcept
{
    const Parameters &p = config_.parameters;
    const float limited = math::limit(wanted, -p.stowed_yaw_rate_rad_per_second, p.stowed_yaw_rate_rad_per_second);
    const float change = p.stowed_yaw_acceleration_rad_per_second2 * dt_seconds_;
    holding_rate_ = math::limit(limited, holding_rate_ - change, holding_rate_ + change);
    return holding_rate_;
}

void FoldGimbal::apply_target(topics::command::GimbalMode command_mode, const Derived &derived) noexcept
{
    const float maximum = config_.parameters.maximum_target_rate;
    // 收纳航向保持（上一拍姿态管理的结果）：yaw 目标限角速度、角加速度，不跟 ABSOLUTE
    const bool holding = posture_output_.heading_hold;
    if (!holding)
    {
        // 收展时 yaw 目标每拍写回实测，平时的前馈可能是陈旧的限速值：保持从 0 起步，不接着它减速
        holding_rate_ = 0.0F;
    }
    if (holding && command_mode == topics::command::GimbalMode::ABSOLUTE)
    {
        yaw_rate_feedforward_ = holding_rate(0.0F);
        yaw_target_rad_ = math::wrap_pi(yaw_target_rad_ + yaw_rate_feedforward_ * dt_seconds_);
        pitch_rate_feedforward_ = 0.0F;
        return;
    }
    switch (command_mode)
    {
    case topics::command::GimbalMode::HOLD:
        yaw_rate_feedforward_ = 0.0F;
        pitch_rate_feedforward_ = 0.0F;
        break;

    case topics::command::GimbalMode::RATE:
    {
        const float yaw_rate = math::limit(command_message_.yaw_rate, -maximum, maximum);
        yaw_rate_feedforward_ = holding ? holding_rate(yaw_rate) : yaw_rate;
        pitch_rate_feedforward_ = math::limit(command_message_.pitch_rate, -maximum, maximum);
        yaw_target_rad_ = math::wrap_pi(yaw_target_rad_ + yaw_rate_feedforward_ * dt_seconds_);
        // 大 yaw 被跟随窗口限着、小 yaw 到了行程时枪管追不上：目标最多领先这么多，摇杆一直推也不越积越多
        // 收纳航向保持时最多领先收纳窗口那么多：底盘被挡住时松杆后不会再多转一大段
        const float lead_limit = holding ? std::min(config_.parameters.maximum_yaw_lead_rad,
                                                    config_.parameters.posture.stowed_yaw_window_rad)
                                         : config_.parameters.maximum_yaw_lead_rad;
        const float lead = math::wrap_pi(yaw_target_rad_ - derived.barrel_yaw_rad);
        if (std::fabs(lead) > lead_limit)
        {
            yaw_target_rad_ = math::wrap_pi(derived.barrel_yaw_rad + std::copysign(lead_limit, lead));
            if (yaw_rate_feedforward_ * lead > 0.0F)
            {
                yaw_rate_feedforward_ = 0.0F;
                holding_rate_ = 0.0F;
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

void FoldGimbal::run(hal::os::Microseconds now, const Derived &derived) noexcept
{
    if (!derived.valid)
    {
        disable(DisableReason::POSTURE_FAILED);
        return;
    }
    if (run_excitation(derived))
    {
        return;
    }
    apply_target(current_command_mode(now), derived);

    FoldPosture::Request request{};
    request.deploy = deploy_;
    request.chassis = chassis_mode_;
    request.yaw_rad = yaw_target_rad_;
    request.pitch_rad = pitch_target_rad_ - derived.tilt_rad; // 相对底盘平面
    request.yaw_rate = yaw_rate_feedforward_;
    request.pitch_rate = pitch_rate_feedforward_;
    const float previous_pitch = posture_output_.joints[FoldPosture::PITCH].angle_rad;
    const bool was_holding = posture_output_.heading_hold;
    if (!posture_.step(request, derived.posture, dt_seconds_, posture_output_))
    {
        disable(DisableReason::POSTURE_FAILED);
        return;
    }
    // pitch 跟瞄准时往展开范围的端点走：按剩余距离提前减速（锁着时目标随折叠走，不限）
    if (posture_output_.pitch_free)
    {
        const FoldPosture::Range &range = config_.parameters.posture.pitch_deployed;
        FoldPosture::Target &pitch = posture_output_.joints[FoldPosture::PITCH];
        const RangeApproach approach = approach_range(previous_pitch,
                                                      pitch.angle_rad,
                                                      pitch.rate,
                                                      range.minimum_rad,
                                                      range.maximum_rad,
                                                      config_.parameters.pitch_deceleration_rad_per_second2,
                                                      dt_seconds_);
        pitch = FoldPosture::Target{approach.angle_rad, approach.rate};
    }
    // pitch 被展开范围钳住：把钳完的值写回世界系目标（摇杆一直推也不积分饱和）。
    // pitch 锁着（收起、折叠变化中、展开还没锁止）：目标就是锁着的姿态，每拍写回，摇杆、自瞄都不累积，解锁时从这里开始
    const float achieved = posture_output_.joints[FoldPosture::PITCH].angle_rad + posture_output_.fold_rad;
    if (!posture_output_.pitch_free || std::fabs(achieved - request.pitch_rad) > CLAMP_TOLERANCE_RAD)
    {
        pitch_target_rad_ = achieved + derived.tilt_rad;
        pitch_rate_feedforward_ = 0.0F;
    }
    // 大小 yaw 不瞄准（折叠过渡）：yaw 目标每拍写回当前枪管指向，摇杆、自瞄都不累积，
    // 展开后从实测朝向开始瞄准，不会转回收起之前的方向。进入收纳航向保持的那一拍也写回：
    // 这一拍按上一拍的姿态还朝自瞄目标走了一步，保持要从实测朝向开始
    if (!posture_output_.aiming || (posture_output_.heading_hold && !was_holding))
    {
        yaw_target_rad_ = derived.barrel_yaw_rad;
        yaw_rate_feedforward_ = 0.0F;
    }

    // 卡滞：大小 yaw 与 pitch 的目标停在卡住的位置，不再顶着力矩上限。pitch 还往卡住的方向推时世界系目标写回，
    // 往回推的不写回，攒够解除的距离就照常跟踪
    const bool pitch_pushing_into =
        stall_[FoldPosture::PITCH].pushing_into(posture_output_.joints[FoldPosture::PITCH].angle_rad);
    constexpr std::array<std::size_t, 3U> GUARDED{FoldPosture::BIG_YAW, FoldPosture::SMALL_YAW, FoldPosture::PITCH};
    for (const std::size_t joint : GUARDED)
    {
        FoldPosture::Target &target = posture_output_.joints[joint];
        const StallGuard::Output guarded = stall_[joint].update(config_.parameters.stall,
                                                                dt_seconds_,
                                                                target.angle_rad,
                                                                target.rate,
                                                                derived.posture.angle_rad[joint],
                                                                derived.posture.rate[joint],
                                                                torque_[joint],
                                                                config_.parameters.torque_limit_newton_meter[joint]);
        target = FoldPosture::Target{guarded.angle_rad, guarded.rate};
        if (guarded.latched)
        {
            loops_[joint].reset();
            lqr_[joint].reset();
        }
    }
    if (posture_output_.fold_stall_count != fold_stall_seen_)
    {
        // 折叠电机刚判为卡住：同样清掉它的控制律状态
        fold_stall_seen_ = posture_output_.fold_stall_count;
        loops_[FoldPosture::FOLD_MOTOR].reset();
        lqr_[FoldPosture::FOLD_MOTOR].reset();
    }
    if (pitch_pushing_into && stall_[FoldPosture::PITCH].stalled())
    {
        pitch_target_rad_ = stall_[FoldPosture::PITCH].held_rad() + posture_output_.fold_rad + derived.tilt_rad;
        pitch_rate_feedforward_ = 0.0F;
    }

    drive(derived);
}

void FoldGimbal::drive(const Derived &derived) noexcept
{
    // 重力前馈：链的第三级是折叠角，折叠电机的力矩 = 折叠关节力矩 × 传动比（d折叠/d电机）
    gravity_.fill(0.0F);
    const std::array<float, JOINT_COUNT> chain_angle{derived.posture.angle_rad[FoldPosture::BIG_YAW],
                                                     derived.posture.angle_rad[FoldPosture::SMALL_YAW],
                                                     posture_output_.fold_rad,
                                                     derived.posture.angle_rad[FoldPosture::PITCH]};
    std::array<float, JOINT_COUNT> holding{};
    if (chain_.update(chain_angle) && chain_.holding_torque(derived.gravity, holding))
    {
        gravity_ = holding;
        gravity_[FoldPosture::FOLD_MOTOR] = holding[FoldPosture::FOLD_MOTOR] * posture_output_.fold_ratio;
    }

    inertia_ = inertia(derived.posture.angle_rad[FoldPosture::FOLD_MOTOR]);
    for (std::size_t joint = 0U; joint < JOINT_COUNT; ++joint)
    {
        const FoldPosture::Target &target = posture_output_.joints[joint];
        const float angle = derived.posture.angle_rad[joint];
        const float rate = derived.posture.rate[joint];
        const float limit = config_.parameters.torque_limit_newton_meter[joint];
        if (joint == FoldPosture::PITCH && excitation_.tracking_lost())
        {
            // 卡死时微小的静差也会让积分或扰动补偿持续增长。只保留重力、限速的位置反馈和阻尼。
            const auto &gains = config_.parameters.tunable.pitch;
            const float speed = std::min(gains.angle.output_limit, config_.parameters.stall.rate_rad_per_second);
            const float desired = math::limit(gains.angle.kp * (target.angle_rad - angle), -speed, speed);
            const float feedback =
                math::limit(gains.rate.kp * (desired - rate), -gains.rate.output_limit, gains.rate.output_limit);
            torque_[joint] = math::limit(gravity_[joint] + feedback, -limit, limit);
            compensation_[joint] = 0.0F;
            continue;
        }
        const AxisLoop::Measurement measurement{angle, rate, rate};
        const AxisLoop::Reference reference{target.angle_rad, target.rate, 0.0F};
        const bool lqr = config_.parameters.tunable.law[joint] == static_cast<std::uint32_t>(Law::LQR_ESO);
        const AxisLoop::Output output = lqr ? lqr_[joint].update(measurement, reference, inertia_[joint], dt_seconds_)
                                            : loops_[joint].update(measurement, reference, dt_seconds_);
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

bool FoldGimbal::fold_recovery_ready(const Derived &derived) noexcept
{
    const FoldPosture::Parameters &p = config_.parameters.posture;
    const auto &angle = derived.posture.angle_rad;
    const auto &rate = derived.posture.rate;
    const float tolerance = p.settle_tolerance_rad;
    const float error = angle[FoldPosture::PITCH] + derived.fold_rad - p.transition_barrel_pitch_rad;
    // 仅在松开且折叠已收起时观察俯仰活动。只把折叠轴推回原点，卡死的 pitch 也能看起来水平。
    if (!excitation_.tracking_lost() || excitation_.report().limp == 0U || deploy_ ||
        chassis_mode_ != topics::command::ChassisMode::DISABLED ||
        std::fabs(angle[FoldPosture::FOLD_MOTOR] - p.stowed_motor_rad) > tolerance)
    {
        recovery_pitch_moved_ = false;
        recovery_settled_s_ = 0.0F;
        return false;
    }
    if (angle[FoldPosture::PITCH] < p.transition_barrel_pitch_rad - tolerance)
    {
        recovery_pitch_moved_ = true;
    }
    // 回中窗口比抬起门槛窄，边缘量化抖动不能同时满足两个条件。
    const float centered = 0.5F * tolerance;
    const bool settled = recovery_pitch_moved_ && std::fabs(error) <= centered &&
                         std::fabs(angle[FoldPosture::PITCH] - p.transition_barrel_pitch_rad) <= centered &&
                         std::fabs(rate[FoldPosture::PITCH]) <= config_.parameters.stall.rate_rad_per_second &&
                         std::fabs(rate[FoldPosture::FOLD_MOTOR]) <= config_.parameters.stall.rate_rad_per_second;
    recovery_settled_s_ = settled ? recovery_settled_s_ + dt_seconds_ : 0.0F;
    return recovery_settled_s_ >= p.settle_time_s;
}

bool FoldGimbal::run_excitation(const Derived &derived) noexcept
{
    JointExcitation::Input input{};
    for (std::size_t joint = 0U; joint < JOINT_COUNT; ++joint)
    {
        input.angle_rad[joint] = derived.posture.angle_rad[joint];
        input.rate[joint] = derived.posture.rate[joint];
        input.torque_limit_newton_meter[joint] = config_.parameters.torque_limit_newton_meter[joint];
    }
    const FoldPosture::Parameters &posture = config_.parameters.posture;
    const bool deployed = posture_output_.fold == FoldPosture::Fold::DEPLOYED;
    const auto range = [](const FoldPosture::Range &r) { return JointRange{r.minimum_rad, r.maximum_rad}; };
    input.range = {{{-UNLIMITED_RAD, UNLIMITED_RAD},
                    range(deployed ? posture.small_yaw_deployed : posture.small_yaw_stowed),
                    {posture.stowed_motor_rad, posture.deployed_motor_rad},
                    range(deployed ? posture.pitch_deployed : posture.pitch_stowed)}};
    input.joint_count = JOINT_COUNT;
    input.chassis_disabled = chassis_mode_ == topics::command::ChassisMode::DISABLED;
    input.dt_seconds = dt_seconds_;
    // pitch 只在展开位激励：收起时枪管压在承托位上，折叠变化中与展开还没锁止时要保持水平。每拍都给，途中离开就停。
    // 摆动：开始时要已经锁止；激励期间姿态管理不走、锁止状态不更新，所以每拍再看折叠电机有没有进锁止的撤销区。
    // 力矩脉冲在松开时做（姿态管理不走）：折叠电机要在展开到位的窗口里连续待够锁止的确认时间
    const float fold_motor = derived.posture.angle_rad[FoldPosture::FOLD_MOTOR];
    deployed_window_s_ = posture_.at_deployed(fold_motor) ? deployed_window_s_ + dt_seconds_ : 0.0F;
    input.swing_blocked[FoldPosture::PITCH] =
        !(deployed && posture_output_.locked) || posture_.leaving_deployed(fold_motor);
    input.pulse_blocked[FoldPosture::PITCH] = deployed_window_s_ < posture.settle_time_s;
    // 折叠只在枪管接近过渡姿态时开始。运行中同时看补偿误差和绝对偏角，不能逐段累积偏差。
    const bool lost = excitation_.tracking_lost();
    const bool tracking =
        excited_ && !lost && excitation_.report().limp == 0U && excitation_.report().joint == FoldPosture::FOLD_MOTOR;
    const float pitch = derived.posture.angle_rad[FoldPosture::PITCH];
    const float deviation = std::fabs(pitch + derived.fold_rad - posture.transition_barrel_pitch_rad);
    input.swing_blocked[FoldPosture::FOLD_MOTOR] = !tracking && deviation > posture.settle_tolerance_rad;
    input.coupled_lost = tracking && (deviation > FOLD_EXCITATION_PITCH_TOLERANCE_RAD ||
                                      std::fabs(pitch - posture_output_.joints[FoldPosture::PITCH].angle_rad) >
                                          FOLD_EXCITATION_PITCH_TOLERANCE_RAD);
    input.recovery_ready = fold_recovery_ready(derived);
    const JointExcitation::Output output = excitation_.step(input);
    if (!lost && excitation_.tracking_lost())
    {
        // 不把跟踪时的积分或扰动估计带到中止点。保留位置保持和重力前馈，避免机构自由下落。
        enter_running(derived);
    }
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
    posture_output_.aiming = false;
    posture_output_.pitch_free = false;
    posture_output_.heading_hold = false;
    posture_output_.transition_paused = false;
    posture_output_.follow_bound_rad = math::PI;
    float fold = 0.0F;
    float ratio = 0.0F;
    if (four_bar_.output(derived.posture.angle_rad[FoldPosture::FOLD_MOTOR], fold, ratio))
    {
        posture_output_.fold_rad = fold;
        posture_output_.fold_ratio = ratio;
    }
    if (output.action == JointExcitation::Action::LIMP)
    {
        gravity_.fill(0.0F);
        compensation_.fill(0.0F);
        for (std::size_t joint = 0U; joint < JOINT_COUNT; ++joint)
        {
            torque_[joint] = output.torque_newton_meter[joint];
            posture_output_.joints[joint] = {derived.posture.angle_rad[joint], 0.0F};
            loops_[joint].reset();
            lqr_[joint].reset();
        }
        (void)command_torque();
        return true;
    }
    for (std::size_t joint = 0U; joint < JOINT_COUNT; ++joint)
    {
        posture_output_.joints[joint] = {output.angle_rad[joint], output.rate[joint]};
    }
    if (!excitation_.tracking_lost() && excitation_.report().joint == FoldPosture::FOLD_MOTOR)
    {
        // 折叠激励：pitch 与正常收展一样随折叠反着转，枪管相对底盘的俯仰保持开始时的角度。
        // 定住 pitch 关节的话枪管跟着折叠杆低头，收起位附近会压到缓冲板
        float start_fold = 0.0F;
        float start_ratio = 0.0F;
        if (four_bar_.output(excitation_.report().start_rad, start_fold, start_ratio))
        {
            posture_output_.joints[FoldPosture::PITCH] = {
                output.angle_rad[FoldPosture::PITCH] - (posture_output_.fold_rad - start_fold),
                -posture_output_.fold_ratio * derived.posture.rate[FoldPosture::FOLD_MOTOR]};
        }
    }
    drive(derived);
    return true;
}

bool FoldGimbal::command_torque() noexcept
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

void FoldGimbal::disable(DisableReason reason) noexcept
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
    deployed_window_s_ = 0.0F;
    recovery_pitch_moved_ = false;
    recovery_settled_s_ = 0.0F;
}

void FoldGimbal::finish(hal::os::Microseconds now, const Derived &derived) noexcept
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
    // 展开锁止按实测确认（姿态管理）；请求收起的那一拍就离开了"展开、空闲"，锁止随即撤销，不用再看展开请求
    spin_permitted_ = running && !engaged && posture_output_.locked;
    // 正在展开（包括收起中途掉头再展开），或刚展开完成、首次锁止还在确认：小陀螺请求等着，锁止那一拍批准
    spin_pending_ =
        running && !engaged && (posture_output_.fold == FoldPosture::Fold::DEPLOYING || posture_output_.awaiting_lock);

    const device::JointState &big_yaw = config_.joints[FoldPosture::BIG_YAW]->state();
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
    state.spin_pending = spin_pending_;
    state.chassis_inhibited = engaged;
    // 撤力时、折叠收展过程中不许跟随：撤力的大 yaw 会被底盘带着走；收展时底盘不该转
    state.follow_permitted = running && !engaged && posture_output_.stage == FoldPosture::Stage::IDLE;
    // 收纳航向保持：仲裁不接自瞄、yaw 摇杆用收纳的灵敏度
    state.heading_hold = running && !engaged && posture_output_.heading_hold;
    state.timestamp_us = now;
    state_publisher_.publish(state);

    report_.mode = mode_;
    report_.last_disable_reason = reason_;
    report_.output_stop_reason = output_stop_reason_;
    report_.imu_state = attitude_message_.state;
    report_.attitude_valid = has_attitude_ && attitude_message_.valid;
    report_.last_attitude_us = attitude_received_us_;
    report_.command = state.mode;
    report_.deploy_requested = deploy_;
    report_.chassis = chassis_mode_;
    report_.chassis_yaw_rad = derived.posture.chassis_yaw_rad;
    report_.chassis_yaw_rate = derived.posture.chassis_yaw_rate;
    report_.tilt_rad = derived.tilt_rad;
    report_.barrel_yaw_rad = derived.barrel_yaw_rad;
    report_.barrel_pitch_rad = derived.barrel_pitch_rad;
    report_.yaw_target_rad = state.yaw_target_rad;
    report_.pitch_target_rad = pitch_target_rad_;
    report_.fold = posture_output_.fold;
    report_.stage = posture_output_.stage;
    report_.fold_rad = derived.fold_rad;
    report_.follow_bound_rad = posture_output_.follow_bound_rad;
    report_.aiming = posture_output_.aiming;
    report_.pitch_free = posture_output_.pitch_free;
    report_.fold_paused = posture_output_.transition_paused;
    report_.fold_stalled = posture_output_.fold_stalled;
    report_.spin_permitted = spin_permitted_;
    report_.spin_pending = spin_pending_;
    report_.heading_hold = state.heading_hold;
    report_.lock = posture_output_.lock;
    for (std::size_t joint = 0U; joint < JOINT_COUNT; ++joint)
    {
        const device::Joint &motor = *config_.joints[joint];
        const device::JointState &joint_state = motor.state();
        report_.joint_rad[joint] = joint_state.position_rad;
        report_.joint_target_rad[joint] = posture_output_.joints[joint].angle_rad;
        report_.stalled[joint] =
            joint == FoldPosture::FOLD_MOTOR ? posture_output_.fold_stalled : stall_[joint].stalled();
        report_.stall_count[joint] =
            joint == FoldPosture::FOLD_MOTOR ? posture_output_.fold_stall_count : stall_[joint].count();
        report_.torque_newton_meter[joint] = torque_[joint];
        report_.gravity_newton_meter[joint] = gravity_[joint];
        report_.compensation_newton_meter[joint] = compensation_[joint];
        report_.law[joint] = config_.parameters.tunable.law[joint];
        report_.disturbance[joint] =
            report_.law[joint] == static_cast<std::uint32_t>(Law::LQR_ESO) ? lqr_[joint].disturbance() : 0.0F;
        report_.inertia[joint] = inertia_[joint];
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

void FoldGimbal::capture_sample(const Derived &derived) noexcept
{
    CaptureSample sample{};
    sample.time_us = attitude_timestamp_us_;
    sample.mode = static_cast<std::uint32_t>(mode_);
    sample.excitation = static_cast<std::uint32_t>(excitation_.report().result);
    sample.barrel_pitch_rad = derived.barrel_pitch_rad;
    sample.tilt_rad = derived.tilt_rad;
    sample.chassis_yaw_rate = derived.posture.chassis_yaw_rate;
    sample.angle_rad = derived.posture.angle_rad;
    sample.rate = derived.posture.rate;
    sample.target_rad = report_.joint_target_rad;
    sample.torque = torque_;
    sample.gravity = gravity_;
    for (std::size_t joint = 0U; joint < JOINT_COUNT; ++joint)
    {
        sample.feedback_torque[joint] = config_.joints[joint]->state().torque_newton_meter;
    }
    capture_.push(sample);
}

void FoldGimbal::apply_parameters() noexcept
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
