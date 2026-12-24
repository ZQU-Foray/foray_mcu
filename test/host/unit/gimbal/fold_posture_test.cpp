// gimbal::FoldPosture：折叠两态的状态机、小陀螺联锁、跟随窗口（只收不放）、大小 yaw 分配、pitch 扣折叠角。
// 四连杆用步兵整车模型导出的参数；关节按"理想跟随"模拟：下一拍的测量 = 这一拍的目标。
#include "gimbal/fold_posture.hpp"

#include "unit/kinematics/infantry_gimbal_model.hpp"
#include "utils/math/basic_math.hpp"

#include <cassert>
#include <cmath>
#include <cstddef>
#include <limits>

namespace
{

using gimbal::FoldPosture;
using topics::command::ChassisMode;
using Fold = FoldPosture::Fold;
using Stage = FoldPosture::Stage;

constexpr float DT{0.001F};
constexpr float DEPLOYED_MOTOR{2.68F};
constexpr float DEPLOYED_LIMIT{2.695F}; // 展开侧的界限：比展开位多 0.015 rad，比到位容差近，确认窗口的上沿取它

bool near(float a, float b, float tolerance = 1e-4F)
{
    return std::fabs(a - b) <= tolerance;
}

FoldPosture::Parameters parameters()
{
    FoldPosture::Parameters p{};
    p.four_bar = infantry_gimbal::fold();
    p.stowed_motor_rad = 0.0F;
    p.deployed_motor_rad = DEPLOYED_MOTOR;
    p.deployed_limit_motor_rad = DEPLOYED_LIMIT;
    p.fold_rate_rad_per_second = 3.0F;
    p.fold_acceleration_rad_per_second2 = 10.0F;
    p.settle_tolerance_rad = 0.02F;
    p.settle_time_s = 0.1F;
    p.follow_window_rad = 0.6F;
    p.big_yaw_rate_rad_per_second = 6.0F;
    p.big_yaw_acceleration_rad_per_second2 = 30.0F;
    p.big_yaw_resync_rad = 1.5F;
    p.spin_stop_rate = 0.5F;
    p.small_yaw_stowed = {-0.6F, 0.6F};
    p.small_yaw_deployed = {-0.6F, 0.6F};
    p.pitch_stowed = {-0.6F, 0.45F};
    p.pitch_deployed = {-1.8F, 0.1F};
    p.transition_barrel_pitch_rad = 0.0F; // 过渡时枪管水平
    p.transition_tracking_tolerance_rad = 0.12F;
    p.transition_tracking_time_s = 0.05F;
    p.fold_stall_time_s = 0.5F;
    p.settle_timeout_s = 2.0F;
    return p;
}

FoldPosture::Request
request(bool deploy, ChassisMode chassis = ChassisMode::FOLLOW, float yaw = 0.0F, float pitch = 0.0F)
{
    return FoldPosture::Request{deploy, chassis, yaw, pitch, 0.0F, 0.0F};
}

FoldPosture::Measurement at(float big, float small, float motor, float pitch)
{
    FoldPosture::Measurement m{};
    m.angle_rad = {big, small, motor, pitch};
    return m;
}

/** 理想关节：测量 = 上一拍的目标。 */
void follow(FoldPosture::Measurement &m, const FoldPosture::Output &out)
{
    for (std::size_t joint = 0U; joint < FoldPosture::JOINT_COUNT; ++joint)
    {
        m.angle_rad[joint] = out.joints[joint].angle_rad;
        m.rate[joint] = out.joints[joint].rate;
    }
}

FoldPosture make()
{
    FoldPosture posture;
    assert(posture.init(parameters()));
    return posture;
}

void test_parameters()
{
    FoldPosture posture;
    FoldPosture::Parameters p = parameters();
    p.transition_barrel_pitch_rad = 0.5F; // 收起时 pitch 关节要到 0.5，不在收起的范围里
    assert(!posture.init(p));
    p = parameters();
    p.transition_barrel_pitch_rad = -0.8F; // 展开时 pitch 关节要到 −0.8 − 1.07，不在展开的范围里
    assert(!posture.init(p));
    p = parameters();
    p.small_yaw_deployed = {0.1F, 0.6F}; // 回不了中
    assert(!posture.init(p));
    p = parameters();
    p.deployed_motor_rad = p.stowed_motor_rad;
    assert(!posture.init(p));
    p = parameters();
    p.deployed_limit_motor_rad = DEPLOYED_MOTOR - 0.01F; // 界限要在展开位往死点那一侧
    assert(!posture.init(p));
    p.deployed_limit_motor_rad = std::numeric_limits<float>::quiet_NaN();
    assert(!posture.init(p));
    p = parameters();
    p.deployed_motor_rad = -1.95F; // 输入死点之外，四连杆无解
    assert(!posture.init(p));
    p = parameters();
    p.follow_window_rad = 4.0F;
    assert(!posture.init(p));
    p = parameters();
    p.settle_time_s = std::numeric_limits<float>::quiet_NaN();
    assert(!posture.init(p));
    assert(posture.init(parameters()));

    // 未初始化、dt 非法、测量非有限
    FoldPosture fresh;
    FoldPosture::Output out{};
    assert(!fresh.step(request(false), at(0, 0, 0, 0), DT, out));
    assert(!posture.step(request(false), at(0, 0, 0, 0), 0.0F, out));
    assert(!posture.step(request(false), at(0, std::numeric_limits<float>::quiet_NaN(), 0, 0), DT, out));
}

void test_reset()
{
    FoldPosture posture = make();
    posture.reset(at(0, 0, 0.01F, 0));
    assert(posture.fold() == Fold::STOWED);
    posture.reset(at(0, 0, DEPLOYED_MOTOR - 0.03F, 0));
    assert(posture.fold() == Fold::DEPLOYED);
    // 停在中间：走一次收起，曲线从当前位置出发
    posture.reset(at(0, 0, 1.0F, 0));
    assert(posture.fold() == Fold::STOWING);
    FoldPosture::Output out{};
    assert(posture.step(request(false), at(0, 0, 1.0F, 0.3F), DT, out)); // pitch 还没到安全角
    assert(out.stage == Stage::PREPARE && near(out.joints[FoldPosture::FOLD_MOTOR].angle_rad, 1.0F));
}

/** 走完一次过渡，返回用了多少拍；途中检查折叠电机目标连续、不越过两端、速度不超限。 */
int run_until(FoldPosture &posture,
              FoldPosture::Measurement &m,
              const FoldPosture::Request &req,
              Fold goal,
              FoldPosture::Output &out)
{
    const FoldPosture::Parameters p = parameters();
    float previous = m.angle_rad[FoldPosture::FOLD_MOTOR];
    for (int tick = 0; tick < 10000; ++tick)
    {
        assert(posture.step(req, m, DT, out));
        const float motor = out.joints[FoldPosture::FOLD_MOTOR].angle_rad;
        assert(std::fabs(motor - previous) <= p.fold_rate_rad_per_second * DT * 1.001F);
        assert(motor >= p.stowed_motor_rad - 1e-6F && motor <= p.deployed_motor_rad + 1e-6F);
        if (out.stage == Stage::MOVE || out.stage == Stage::SETTLE)
        {
            // 过渡中小 yaw 回中、枪管保持过渡俯仰（pitch 随折叠反着转），不跟瞄准
            assert(!out.aiming);
            assert(out.joints[FoldPosture::SMALL_YAW].angle_rad == 0.0F);
            assert(near(out.joints[FoldPosture::PITCH].angle_rad + out.fold_rad, p.transition_barrel_pitch_rad));
            assert(near(out.joints[FoldPosture::PITCH].rate, -out.fold_ratio * m.rate[FoldPosture::FOLD_MOTOR], 1e-3F));
        }
        previous = motor;
        follow(m, out);
        if (out.fold == goal)
        {
            return tick;
        }
    }
    assert(false);
    return -1;
}

void test_deploy_and_spin()
{
    FoldPosture posture = make();
    FoldPosture::Measurement m = at(0, 0.3F, 0, 0.2F);
    FoldPosture::Output out{};

    // 收起时请求小陀螺：拒绝，改发跟随；收纳时不瞄准，小 yaw 回中
    assert(posture.step(request(false, ChassisMode::SPIN), m, DT, out));
    assert(out.fold == Fold::STOWED && out.chassis == ChassisMode::FOLLOW && !out.aiming);
    assert(out.joints[FoldPosture::SMALL_YAW].angle_rad == 0.0F && !out.steer_permitted);

    // 展开：先准备（小 yaw、pitch 摆到安全位姿，折叠电机不动）
    assert(posture.step(request(true, ChassisMode::SPIN), m, DT, out));
    assert(out.fold == Fold::DEPLOYING && out.stage == Stage::PREPARE && !out.aiming);
    assert(out.chassis == ChassisMode::FOLLOW);
    assert(out.joints[FoldPosture::FOLD_MOTOR].angle_rad == 0.0F);
    assert(out.joints[FoldPosture::SMALL_YAW].angle_rad == 0.0F);
    follow(m, out);

    const int ticks = run_until(posture, m, request(true, ChassisMode::SPIN), Fold::DEPLOYED, out);
    // 2.68 rad，3 rad/s、10 rad/s² 的梯形约 1.2 s，加 0.1 s 保持
    assert(ticks > 1100 && ticks < 1600);
    assert(near(out.joints[FoldPosture::FOLD_MOTOR].angle_rad, DEPLOYED_MOTOR));
    assert(out.fold_rad > 1.06F && out.fold_rad < 1.07F); // 约 61°

    // 展开锁止后批准小陀螺；FREE、DISABLED 原样
    assert(posture.step(request(true, ChassisMode::SPIN), m, DT, out));
    assert(out.chassis == ChassisMode::SPIN && out.aiming);
    assert(posture.step(request(true, ChassisMode::FREE), m, DT, out));
    assert(out.chassis == ChassisMode::FREE);
}

/** 折叠电机的测量固定在 motor（其余关节理想跟随）跑 ticks 拍，返回最后一拍批准的底盘模式。 */
ChassisMode
hold_fold(FoldPosture &posture, FoldPosture::Measurement &m, float motor, int ticks, FoldPosture::Output &out)
{
    for (int tick = 0; tick < ticks; ++tick)
    {
        m.angle_rad[FoldPosture::FOLD_MOTOR] = motor;
        m.rate[FoldPosture::FOLD_MOTOR] = 0.0F;
        assert(posture.step(request(true, ChassisMode::SPIN), m, DT, out));
        follow(m, out);
    }
    return out.chassis;
}

// 展开锁止按实测确认：重新使能要重新确认，偏离超过两倍容差并持续 settle_time 才撤销，回来后再确认
void test_lock()
{
    const float tolerance = parameters().settle_tolerance_rad;            // 0.02
    const int settle = static_cast<int>(parameters().settle_time_s / DT); // 100 拍
    FoldPosture::Output out{};

    // 重新使能时就在展开位：判成展开、空闲，但要保持 settle_time 才锁止、才批准小陀螺
    FoldPosture posture = make();
    FoldPosture::Measurement m = at(0, 0, DEPLOYED_MOTOR, -1.0F);
    posture.reset(m);
    assert(hold_fold(posture, m, DEPLOYED_MOTOR, settle - 5, out) == ChassisMode::FOLLOW);
    assert(out.fold == Fold::DEPLOYED && out.stage == Stage::IDLE && !out.locked);
    assert(hold_fold(posture, m, DEPLOYED_MOTOR, 10, out) == ChassisMode::SPIN && out.locked);

    // 重新使能时偏了 1.5 倍容差（复位还判成展开，但到不了锁止的容差）：一直不批准
    FoldPosture offset = make();
    FoldPosture::Measurement n = at(0, 0, DEPLOYED_MOTOR - 1.5F * tolerance, -1.0F);
    offset.reset(n);
    assert(hold_fold(offset, n, DEPLOYED_MOTOR - 1.5F * tolerance, 1000, out) == ChassisMode::FOLLOW);
    assert(out.fold == Fold::DEPLOYED && !out.locked);

    // 锁止后：两倍容差以内的跟踪误差不撤销
    assert(hold_fold(posture, m, DEPLOYED_MOTOR - 1.5F * tolerance, 1000, out) == ChassisMode::SPIN);
    // 偏离超过两倍容差，短于 settle_time 不撤销；持续够了就撤销，退回跟随，但不自己收起
    assert(hold_fold(posture, m, DEPLOYED_MOTOR - 0.1F, settle - 5, out) == ChassisMode::SPIN);
    assert(hold_fold(posture, m, DEPLOYED_MOTOR, 10, out) == ChassisMode::SPIN);
    assert(hold_fold(posture, m, DEPLOYED_MOTOR - 0.1F, settle + 2, out) == ChassisMode::FOLLOW);
    assert(out.fold == Fold::DEPLOYED && out.stage == Stage::IDLE && !out.locked);
    assert(near(out.joints[FoldPosture::FOLD_MOTOR].angle_rad, DEPLOYED_MOTOR)); // 折叠照旧保持在展开位
    // 回到展开位：保持 settle_time 后重新锁止
    assert(hold_fold(posture, m, DEPLOYED_MOTOR, settle - 5, out) == ChassisMode::FOLLOW);
    assert(hold_fold(posture, m, DEPLOYED_MOTOR, 10, out) == ChassisMode::SPIN);

    assert(out.lock == FoldPosture::Lock::LOCKED);

    // 死点一侧：越过展开侧的界限（还在两倍容差以内）持续 settle_time 也撤销
    assert(hold_fold(posture, m, DEPLOYED_LIMIT + 0.004F, settle - 5, out) == ChassisMode::SPIN);
    assert(out.lock == FoldPosture::Lock::DEVIATING);
    assert(hold_fold(posture, m, DEPLOYED_LIMIT + 0.004F, 10, out) == ChassisMode::FOLLOW);
    assert(!out.locked && out.lock == FoldPosture::Lock::CONFIRMING);
    // 停在界限之外（在到位容差以内）确认不了：确认窗口的上沿取界限
    assert(hold_fold(posture, m, DEPLOYED_LIMIT + 0.004F, 1000, out) == ChassisMode::FOLLOW);
    assert(hold_fold(posture, m, DEPLOYED_MOTOR, settle + 2, out) == ChassisMode::SPIN);

    // 反馈在撤销阈值附近来回（撤销区与两倍容差以内交替）：计时只在回到确认窗口时清零，累计够了照样撤销
    int ticks = 0;
    while (out.locked && ticks < 10 * settle)
    {
        const float motor =
            (ticks / 20) % 2 == 0 ? DEPLOYED_MOTOR - 2.5F * tolerance : DEPLOYED_MOTOR - 1.5F * tolerance;
        hold_fold(posture, m, motor, 1, out);
        ++ticks;
    }
    assert(!out.locked && ticks <= 2 * settle + 25);
    assert(hold_fold(posture, m, DEPLOYED_MOTOR, settle + 2, out) == ChassisMode::SPIN);

    // 重新使能时停在界限之外、到位容差以内：判成展开，但一直确认不了
    FoldPosture beyond = make();
    FoldPosture::Measurement b = at(0, 0, DEPLOYED_LIMIT + 0.004F, -1.0F);
    beyond.reset(b);
    assert(hold_fold(beyond, b, DEPLOYED_LIMIT + 0.004F, 1000, out) == ChassisMode::FOLLOW);
    assert(out.fold == Fold::DEPLOYED && out.lock == FoldPosture::Lock::CONFIRMING);

    // 请求收起的那一拍撤销锁止（底盘没在转，这一拍就从等停转进到准备）
    m.angle_rad[FoldPosture::FOLD_MOTOR] = DEPLOYED_MOTOR;
    assert(posture.step(request(false, ChassisMode::SPIN), m, DT, out));
    assert(!out.locked && out.chassis == ChassisMode::FOLLOW && out.fold == Fold::STOWING);
    assert(out.lock == FoldPosture::Lock::NOT_DEPLOYED);
}

// 展开的到位保持期间就按锁止窗口连续计时：在到位容差以内、却越过展开侧界限的那段不算，
// 回到窗口后要连续待满 settle_time 才锁止（只看最后一拍的话，回来 1 拍就批准了）
void test_settle_lock_window()
{
    const int settle = static_cast<int>(parameters().settle_time_s / DT); // 100 拍
    const float outside_motor = DEPLOYED_LIMIT + 0.004F;                  // 到位容差 0.02 以内，界限之外
    for (const int outside : {0, 50, 95, 99})
    {
        FoldPosture posture = make();
        FoldPosture::Measurement m = at(0, 0, 0, 0);
        FoldPosture::Output out{};
        int guard = 0;
        do
        {
            assert(posture.step(request(true, ChassisMode::SPIN), m, DT, out));
            follow(m, out);
        } while (out.stage != Stage::SETTLE && ++guard < 5000);
        assert(out.stage == Stage::SETTLE);
        int first = -1;
        bool awaited = false; // 展开完成、锁止还在确认的那段，小陀螺请求等着
        for (int tick = 1; tick <= 400 && first < 0; ++tick)
        {
            hold_fold(posture, m, tick <= outside ? outside_motor : DEPLOYED_MOTOR, 1, out);
            awaited = awaited || (out.awaiting_lock && out.fold == Fold::DEPLOYED && !out.locked);
            if (out.chassis == ChassisMode::SPIN)
            {
                first = tick;
            }
        }
        assert(first > 0);
        assert(first - outside >= settle - 1); // 回到窗口后连续待满 settle_time
        assert(first <= outside + settle + 2);
        assert(out.locked && out.fold == Fold::DEPLOYED && !out.awaiting_lock);
        assert(awaited == (outside >= 50));
    }
    // 一直停在界限之外：到位保持照样完成（判成展开），但一直锁止不了
    FoldPosture posture = make();
    FoldPosture::Measurement m = at(0, 0, 0, 0);
    FoldPosture::Output out{};
    int guard = 0;
    do
    {
        assert(posture.step(request(true, ChassisMode::SPIN), m, DT, out));
        follow(m, out);
    } while (out.stage != Stage::SETTLE && ++guard < 5000);
    assert(hold_fold(posture, m, outside_motor, 1000, out) == ChassisMode::FOLLOW);
    assert(out.fold == Fold::DEPLOYED && !out.locked && out.lock == FoldPosture::Lock::CONFIRMING);
    assert(out.awaiting_lock); // 还在 settle_timeout_s 以内
    // 超过 settle_timeout_s 还锁止不了：不再等（仲裁按被拒绝处理，要重新拨）
    assert(hold_fold(posture, m, outside_motor, 1200, out) == ChassisMode::FOLLOW);
    assert(!out.awaiting_lock && !out.locked);
}

void test_stow_waits_for_spin()
{
    FoldPosture posture = make();
    FoldPosture::Measurement m = at(0, 0, DEPLOYED_MOTOR, -1.0F);
    posture.reset(m);
    FoldPosture::Output out{};
    m.chassis_yaw_rate = 3.0F; // 还在转

    for (int tick = 0; tick < 200; ++tick)
    {
        assert(posture.step(request(false, ChassisMode::SPIN), m, DT, out));
        assert(out.fold == Fold::STOWING && out.stage == Stage::WAIT_SPIN);
        assert(out.chassis == ChassisMode::FOLLOW); // 收起请求一来就不再批准小陀螺
        assert(out.aiming);                         // 还没离开展开位，小 yaw 照常瞄准
        assert(!out.pitch_free && near(out.joints[FoldPosture::PITCH].angle_rad, -out.fold_rad)); // pitch 锁着、水平
        assert(near(out.joints[FoldPosture::FOLD_MOTOR].angle_rad, DEPLOYED_MOTOR));
        follow(m, out);
    }
    // 中途又要展开：还没离开展开位，直接回到 DEPLOYED
    assert(posture.step(request(true), m, DT, out));
    assert(out.fold == Fold::DEPLOYED && out.stage == Stage::IDLE);

    assert(posture.step(request(false), m, DT, out));
    assert(out.stage == Stage::WAIT_SPIN);
    m.chassis_yaw_rate = 0.2F;
    follow(m, out);
    run_until(posture, m, request(false), Fold::STOWED, out);
    assert(near(out.joints[FoldPosture::FOLD_MOTOR].angle_rad, 0.0F));
}

void test_reverse_midway()
{
    FoldPosture posture = make();
    FoldPosture::Measurement m = at(0, 0, 0, 0);
    FoldPosture::Output out{};
    for (int tick = 0; tick < 600; ++tick)
    {
        assert(posture.step(request(true), m, DT, out));
        follow(m, out);
    }
    assert(out.fold == Fold::DEPLOYING && out.stage == Stage::MOVE);
    const float turning = out.joints[FoldPosture::FOLD_MOTOR].angle_rad;
    assert(turning > 0.3F && turning < DEPLOYED_MOTOR - 0.3F);

    // 掉头：目标连续（每拍变化受速度上限约束，run_until 里检查），最后回到收起
    assert(posture.step(request(false), m, DT, out));
    assert(out.fold == Fold::STOWING && out.stage == Stage::MOVE);
    assert(std::fabs(out.joints[FoldPosture::FOLD_MOTOR].angle_rad - turning) < 0.01F);
    follow(m, out);
    run_until(posture, m, request(false), Fold::STOWED, out);
}

/** 理想跟随跑 n 拍，请求与底盘不变。 */
void settle(FoldPosture &posture,
            FoldPosture::Measurement &m,
            const FoldPosture::Request &req,
            FoldPosture::Output &out,
            int ticks = 2000)
{
    for (int tick = 0; tick < ticks; ++tick)
    {
        assert(posture.step(req, m, DT, out));
        follow(m, out);
    }
}

void test_follow_window()
{
    // 大小 yaw 只在折叠停在展开位时瞄准
    FoldPosture posture = make();
    FoldPosture::Measurement m = at(0, 0, DEPLOYED_MOTOR, -1.0F);
    posture.reset(m);
    FoldPosture::Output out{};
    m.chassis_yaw_rad = 10.0F; // 底盘转过好几圈，与瞄准用同一个世界系

    // 瞄准在底盘左侧 1.0 rad：大 yaw 停在窗口 0.6，小 yaw 补 0.4，枪管朝向 = 瞄准
    settle(posture, m, request(true, ChassisMode::FOLLOW, 11.0F), out);
    assert(near(out.joints[FoldPosture::BIG_YAW].angle_rad, 0.6F) && out.joints[FoldPosture::BIG_YAW].rate == 0.0F);
    assert(near(out.joints[FoldPosture::SMALL_YAW].angle_rad, 0.4F));
    assert(near(out.yaw_joint_rad, 0.6F));

    // 超出小 yaw 行程：钳住，前馈清零
    m.angle_rad[FoldPosture::BIG_YAW] = 0.0F;
    assert(posture.step(request(true, ChassisMode::FOLLOW, 11.0F, 0.0F), m, DT, out));
    assert(near(out.joints[FoldPosture::SMALL_YAW].angle_rad, 0.6F) && out.joints[FoldPosture::SMALL_YAW].rate == 0.0F);

    // 不跟随（FREE）时不钳
    m.angle_rad[FoldPosture::BIG_YAW] = 0.6F;
    settle(posture, m, request(true, ChassisMode::FREE, 12.0F), out);
    assert(near(out.joints[FoldPosture::BIG_YAW].angle_rad, 2.0F) && near(out.follow_bound_rad, math::PI));
}

void test_big_yaw_brakes()
{
    const FoldPosture::Parameters p = parameters();
    FoldPosture posture = make();
    FoldPosture::Measurement m = at(0, 0, DEPLOYED_MOTOR, -1.0F);
    posture.reset(m);
    FoldPosture::Output out{};
    // 展开时瞄准一下跳到左侧 2.0 rad：大 yaw 目标加速、匀速、在窗口边缘之前刹住，不越过窗口
    float fastest = 0.0F;
    float previous_rate = 0.0F;
    for (int tick = 0; tick < 1500; ++tick)
    {
        assert(posture.step(request(true, ChassisMode::FOLLOW, 2.0F), m, DT, out));
        const FoldPosture::Target &big = out.joints[FoldPosture::BIG_YAW];
        assert(big.angle_rad <= p.follow_window_rad + 1e-5F);
        assert(std::fabs(big.rate) <= p.big_yaw_rate_rad_per_second + 1e-4F);
        // 角加速度受限；最后一拍落到目标上时速度归零，距离不是整步时最多跳 2a·dt
        assert(std::fabs(big.rate - previous_rate) <= 2.0F * p.big_yaw_acceleration_rad_per_second2 * DT * 1.001F);
        fastest = std::max(fastest, big.rate);
        previous_rate = big.rate;
        follow(m, out);
    }
    assert(fastest > 3.0F); // 0.6 rad、30 rad/s²：三角形曲线，最高约 4.2 rad/s
    assert(near(out.joints[FoldPosture::BIG_YAW].angle_rad, p.follow_window_rad) &&
           out.joints[FoldPosture::BIG_YAW].rate == 0.0F);
    // 枪管朝向由小 yaw 补到行程边
    assert(near(out.joints[FoldPosture::SMALL_YAW].angle_rad, 0.6F));
}

void test_window_ratchet()
{
    FoldPosture posture = make();
    FoldPosture::Measurement m = at(2.0F, 0, DEPLOYED_MOTOR, -1.0F);
    posture.reset(m);
    FoldPosture::Output out{};
    // 小陀螺中 θ = 2.0 rad（复位后先保持 settle_time 确认展开锁止）
    for (int tick = 0; tick <= static_cast<int>(parameters().settle_time_s / DT); ++tick)
    {
        assert(posture.step(request(true, ChassisMode::SPIN, 2.0F), m, DT, out));
    }
    assert(out.chassis == ChassisMode::SPIN);

    // 退出小陀螺：允许范围从 2.0 起，不把大 yaw 拽回窗口
    assert(posture.step(request(true, ChassisMode::FOLLOW, 2.0F), m, DT, out));
    assert(near(out.follow_bound_rad, 2.0F) && near(out.joints[FoldPosture::BIG_YAW].angle_rad, 2.0F, 1e-3F));
    // 底盘追上来 0.5 rad：θ 收到 1.5，范围跟着收
    m.chassis_yaw_rad = 0.5F;
    settle(posture, m, request(true, ChassisMode::FOLLOW, 2.0F), out);
    assert(near(out.follow_bound_rad, 1.5F, 1e-3F) && near(out.joints[FoldPosture::BIG_YAW].angle_rad, 1.5F, 1e-3F));
    // 瞄准再往外走：范围不放，大 yaw 停在 1.5，小 yaw 补
    settle(posture, m, request(true, ChassisMode::FOLLOW, 2.3F), out);
    assert(near(out.follow_bound_rad, 1.5F, 1e-3F) && near(out.joints[FoldPosture::BIG_YAW].angle_rad, 1.5F, 1e-3F));
    assert(near(out.joints[FoldPosture::SMALL_YAW].angle_rad, 0.3F, 1e-3F));
    // 底盘追到瞄准附近：范围收到窗口
    m.chassis_yaw_rad = 2.2F;
    settle(posture, m, request(true, ChassisMode::FOLLOW, 2.3F), out);
    assert(near(out.follow_bound_rad, 0.6F) && near(out.joints[FoldPosture::BIG_YAW].angle_rad, 0.1F, 1e-3F));
}

/**
 * 小陀螺：底盘 2 rad/s 左转 3 s（到 6.0 rad），大 yaw 反着转稳住瞄准，退出时 θ = exit_theta、
 * 大 yaw 目标还在 −2 rad/s 往外转（刹住要 2²/(2·30) ≈ 0.067 rad）。退出后测量比目标往窗口里多走 lead_rad
 * （实车上底盘在转时电机会跑在目标前面）。
 */
void window_while_turning(float exit_theta, float lead_rad)
{
    const FoldPosture::Parameters p = parameters();
    FoldPosture posture = make();
    FoldPosture::Measurement m = at(0, 0, DEPLOYED_MOTOR, -1.0F);
    posture.reset(m);
    FoldPosture::Output out{};
    const float aim = 6.0F + exit_theta;
    float chassis = 0.0F;
    for (int tick = 0; tick < 3000; ++tick)
    {
        chassis += 2.0F * DT;
        m.chassis_yaw_rad = chassis;
        m.chassis_yaw_rate = 2.0F;
        assert(posture.step(request(true, ChassisMode::SPIN, aim), m, DT, out));
        follow(m, out);
    }
    assert(std::fabs(out.joints[FoldPosture::BIG_YAW].rate + 2.0F) < 0.05F);
    assert(near(math::wrap_pi(out.yaw_joint_rad), exit_theta, 2e-3F));
    // 退出小陀螺时大 yaw 目标还在 −2 rad/s：之后底盘减速，目标始终不越过允许范围，
    // 而且是按最大角加速度平滑刹住的（不是到边上一下停住）
    float rate = 2.0F;
    float previous_rate = out.joints[FoldPosture::BIG_YAW].rate;
    for (int tick = 0; tick < 3000; ++tick)
    {
        rate = std::max(0.0F, rate - 4.0F * DT);
        chassis += rate * DT;
        m.chassis_yaw_rad = chassis;
        m.chassis_yaw_rate = rate;
        assert(posture.step(request(true, ChassisMode::FOLLOW, aim), m, DT, out));
        assert(std::fabs(math::wrap_pi(out.joints[FoldPosture::BIG_YAW].angle_rad)) <= out.follow_bound_rad + 1e-4F);
        const float big_rate = out.joints[FoldPosture::BIG_YAW].rate;
        assert(std::fabs(big_rate - previous_rate) <= 2.0F * p.big_yaw_acceleration_rad_per_second2 * DT * 1.001F);
        previous_rate = big_rate;
        follow(m, out);
        const float position = math::wrap_pi(m.angle_rad[FoldPosture::BIG_YAW]);
        m.angle_rad[FoldPosture::BIG_YAW] -= std::copysign(std::min(lead_rad, std::fabs(position)), position);
    }
    assert(out.follow_bound_rad >= p.follow_window_rad);
}

void test_window_while_turning()
{
    // 退出时离窗口边缘 −0.6 只差 0.05 rad：要提前刹车
    window_while_turning(-0.55F, 0.0F);
    // 退出时靠近 ±π：目标刹车途中越过 −π 接缝、从 +π 一侧往回走；测量比目标慢一拍，
    // 窗口不能按测量值收到目标外面
    window_while_turning(-3.10F, 0.0F);
    // 退出时在窗口外、目标正往窗口里走，测量跑在目标前面：窗口按测量收紧也不能收到目标里面
    window_while_turning(1.2F, 0.02F);
}

void test_big_yaw_continuous()
{
    FoldPosture posture = make();
    // 小陀螺转了三圈多：大 yaw 关节角 −20 rad
    FoldPosture::Measurement m = at(-20.0F, 0, DEPLOYED_MOTOR, -1.0F);
    m.chassis_yaw_rad = 20.0F + 0.1F;
    posture.reset(m);
    FoldPosture::Output out{};
    // 复位后先保持 settle_time 确认展开锁止（关节不动），之后才是小陀螺
    for (int tick = 0; tick <= static_cast<int>(parameters().settle_time_s / DT); ++tick)
    {
        assert(posture.step(request(true, ChassisMode::SPIN, 0.05F), m, DT, out));
    }
    assert(out.chassis == ChassisMode::SPIN);
    // 目标在测量值附近（只走不到半圈），不会把累计的圈数倒转回去
    settle(posture, m, request(true, ChassisMode::SPIN, 0.05F), out);
    assert(std::fabs(m.angle_rad[FoldPosture::BIG_YAW] + 20.0F) < math::PI);
    // 指向 = 底盘 yaw + 大 yaw + 小 yaw = 瞄准（折成一圈以内）
    const float pointing = m.chassis_yaw_rad + m.angle_rad[FoldPosture::BIG_YAW] + m.angle_rad[FoldPosture::SMALL_YAW];
    assert(std::fabs(math::wrap_pi(pointing - 0.05F)) < 1e-3F);
    // 大 yaw 自己转到位，小 yaw 回中
    assert(std::fabs(m.angle_rad[FoldPosture::SMALL_YAW]) < 1e-3F);
}

void test_big_yaw_resync()
{
    FoldPosture posture = make();
    FoldPosture::Measurement m = at(0, 0, DEPLOYED_MOTOR, -1.0F);
    posture.reset(m);
    FoldPosture::Output out{};
    // 小陀螺转了好几圈：目标曲线跟着累计到 −20 rad
    float chassis = 0.0F;
    for (int tick = 0; tick < 10000; ++tick)
    {
        chassis += 2.0F * DT;
        m.chassis_yaw_rad = chassis;
        m.chassis_yaw_rate = 2.0F;
        assert(posture.step(request(true, ChassisMode::SPIN, 0.0F), m, DT, out));
        follow(m, out);
    }
    assert(out.joints[FoldPosture::BIG_YAW].angle_rad < -19.0F);
    // 测量突然回到 0（电机重新上电、仿真复位）：目标不去追那 −20 rad，从测量值重新开始
    m.angle_rad[FoldPosture::BIG_YAW] = 0.0F;
    m.rate[FoldPosture::BIG_YAW] = 0.0F;
    m.chassis_yaw_rate = 0.0F;
    assert(posture.step(request(true, ChassisMode::SPIN, 0.0F), m, DT, out));
    assert(std::fabs(out.joints[FoldPosture::BIG_YAW].angle_rad) < 0.1F);
    // 差得不多（跟踪误差）时不重来
    FoldPosture other = make();
    FoldPosture::Measurement n = at(0, 0, DEPLOYED_MOTOR, -1.0F);
    other.reset(n);
    settle(other, n, request(true, ChassisMode::FREE, 1.0F), out);
    n.angle_rad[FoldPosture::BIG_YAW] -= 0.3F; // 落后 0.3 rad
    assert(other.step(request(true, ChassisMode::FREE, 1.0F), n, DT, out));
    assert(near(out.joints[FoldPosture::BIG_YAW].angle_rad, 1.0F, 1e-3F));
}

void test_pitch()
{
    const int settle = static_cast<int>(parameters().settle_time_s / DT);
    FoldPosture posture = make();
    FoldPosture::Measurement m = at(0, 0, DEPLOYED_MOTOR, -1.0F);
    posture.reset(m);
    FoldPosture::Output out{};
    // 重新使能在展开位、还没锁止：pitch 锁着，枪管水平（pitch 关节 = −折叠角），不接瞄准
    assert(posture.step(request(true, ChassisMode::FOLLOW, 0.0F, -0.3F), m, DT, out));
    assert(!out.pitch_free && near(out.joints[FoldPosture::PITCH].angle_rad, -out.fold_rad));
    hold_fold(posture, m, DEPLOYED_MOTOR, settle + 2, out);
    assert(out.locked);
    // 锁止后跟瞄准：展开后枪管水平
    assert(posture.step(request(true, ChassisMode::FOLLOW, 0.0F, 0.0F), m, DT, out));
    assert(out.pitch_free && near(out.joints[FoldPosture::PITCH].angle_rad, -out.fold_rad));
    // 抬头 0.3：再减 0.3
    assert(posture.step(request(true, ChassisMode::FOLLOW, 0.0F, -0.3F), m, DT, out));
    assert(near(out.joints[FoldPosture::PITCH].angle_rad, -0.3F - out.fold_rad));
    // 超出展开时的范围：钳住
    assert(posture.step(request(true, ChassisMode::FOLLOW, 0.0F, -1.5F), m, DT, out));
    assert(near(out.joints[FoldPosture::PITCH].angle_rad, -1.8F) && out.joints[FoldPosture::PITCH].rate == 0.0F);
    // 收起：pitch 停在承托位 0，不接瞄准
    FoldPosture stowed = make();
    assert(stowed.step(request(false, ChassisMode::FOLLOW, 0.0F, 0.8F), at(0, 0, 0, 0.3F), DT, out));
    assert(!out.pitch_free && near(out.joints[FoldPosture::PITCH].angle_rad, 0.0F));
    assert(out.joints[FoldPosture::PITCH].rate == 0.0F);
}

// 折叠变化的指令下发之后，到完成对应目标之前 pitch 都锁着：枪管保持水平，不接瞄准；中途掉头也一样
void test_pitch_locked_while_folding()
{
    FoldPosture posture = make();
    FoldPosture::Measurement m = at(0, 0, 0, 0);
    FoldPosture::Output out{};
    const auto check_locked = [&out]()
    {
        assert(!out.pitch_free);
        if (out.fold == Fold::STOWED && out.stage == Stage::IDLE)
        {
            assert(near(out.joints[FoldPosture::PITCH].angle_rad, 0.0F)); // 承托位
        }
        else
        {
            assert(near(out.joints[FoldPosture::PITCH].angle_rad, -out.fold_rad)); // 枪管水平
        }
    };
    // 展开到一半掉头收起，再掉头展开；瞄准一直要低头 0.3
    int tick = 0;
    for (; tick < 700; ++tick)
    {
        assert(posture.step(request(true, ChassisMode::FOLLOW, 0.0F, 0.3F), m, DT, out));
        check_locked();
        follow(m, out);
    }
    assert(out.fold == Fold::DEPLOYING && out.stage == Stage::MOVE);
    for (int back = 0; back < 200; ++back)
    {
        assert(posture.step(request(false, ChassisMode::FOLLOW, 0.0F, 0.3F), m, DT, out));
        check_locked();
        follow(m, out);
    }
    assert(out.fold == Fold::STOWING);
    for (; tick < 10000 && !out.locked; ++tick)
    {
        assert(posture.step(request(true, ChassisMode::FOLLOW, 0.0F, 0.3F), m, DT, out));
        if (!out.locked)
        {
            check_locked();
        }
        follow(m, out);
    }
    // 展开到位锁止：解锁，开始跟瞄准
    assert(out.fold == Fold::DEPLOYED && out.locked && out.pitch_free);
    assert(posture.step(request(true, ChassisMode::FOLLOW, 0.0F, 0.3F), m, DT, out));
    assert(near(out.joints[FoldPosture::PITCH].angle_rad, 0.3F - out.fold_rad));
    // 底盘还在转时请求收起（等停转）：折叠还在展开位，pitch 已经锁着回到水平
    m.chassis_yaw_rate = 3.0F;
    for (int wait = 0; wait < 100; ++wait)
    {
        assert(posture.step(request(false, ChassisMode::FOLLOW, 0.0F, 0.3F), m, DT, out));
        assert(out.stage == Stage::WAIT_SPIN);
        check_locked();
        follow(m, out);
    }
    // 收起完成：停在承托位
    m.chassis_yaw_rate = 0.0F;
    run_until(posture, m, request(false, ChassisMode::FOLLOW, 0.0F, 0.3F), Fold::STOWED, out);
    check_locked();
}

// 只看角度的到位判断：与锁止的确认窗口相同，init 之前一律 false
void test_at_deployed()
{
    const FoldPosture::Parameters p = parameters();
    assert(!FoldPosture{}.at_deployed(DEPLOYED_MOTOR));
    const FoldPosture posture = make();
    assert(posture.at_deployed(DEPLOYED_MOTOR));
    assert(posture.at_deployed(DEPLOYED_MOTOR - 0.9F * p.settle_tolerance_rad));
    assert(!posture.at_deployed(DEPLOYED_MOTOR - 1.1F * p.settle_tolerance_rad));
    assert(posture.at_deployed(std::fmin(DEPLOYED_MOTOR + p.settle_tolerance_rad, DEPLOYED_LIMIT) - 1e-4F));
    assert(!posture.at_deployed(DEPLOYED_LIMIT + 1e-3F));
    assert(!posture.at_deployed(0.0F) && !posture.at_deployed(std::nanf("")));
}

// 折叠移动时 pitch 跟不上（卡住）：曲线停在当前位置；跟上后接着走，照常展开完成
void test_transition_stall()
{
    FoldPosture posture = make();
    FoldPosture::Measurement m = at(0, 0, 0, 0);
    FoldPosture::Output out{};
    int tick = 0;
    for (; tick < 600 && !(out.stage == Stage::MOVE && out.joints[FoldPosture::FOLD_MOTOR].angle_rad > 0.5F); ++tick)
    {
        assert(posture.step(request(true), m, DT, out));
        follow(m, out);
    }
    assert(out.stage == Stage::MOVE && !out.transition_paused);
    // pitch 卡住：测量不再跟目标，误差随折叠变大，超过 0.12 rad 持续 0.05 s 后曲线停住
    const float stuck = m.angle_rad[FoldPosture::PITCH];
    float paused_at = -1.0F;
    for (int i = 0; i < 1000; ++i)
    {
        assert(posture.step(request(true), m, DT, out));
        follow(m, out);
        m.angle_rad[FoldPosture::PITCH] = stuck;
        m.rate[FoldPosture::PITCH] = 0.0F;
        if (out.transition_paused && paused_at < 0.0F)
        {
            paused_at = out.joints[FoldPosture::FOLD_MOTOR].angle_rad;
        }
    }
    assert(paused_at > 0.0F && out.transition_paused && out.stage == Stage::MOVE);
    assert(near(out.joints[FoldPosture::FOLD_MOTOR].angle_rad, paused_at) &&
           out.joints[FoldPosture::FOLD_MOTOR].rate == 0.0F);
    assert(out.joints[FoldPosture::FOLD_MOTOR].angle_rad < DEPLOYED_MOTOR - 0.3F);
    // 松开：pitch 跟上，0.05 s 后接着走，照常展开完成
    run_until(posture, m, request(true), Fold::DEPLOYED, out);
    assert(!out.transition_paused);
}

// 折叠移动中底盘被外力带着转（到 spin_stop_rate）：同样停住，转速降下来再走
void test_transition_chassis_turning()
{
    FoldPosture posture = make();
    FoldPosture::Measurement m = at(0, 0, 0, 0);
    FoldPosture::Output out{};
    for (int tick = 0;
         tick < 600 && !(out.stage == Stage::MOVE && out.joints[FoldPosture::FOLD_MOTOR].angle_rad > 0.5F);
         ++tick)
    {
        assert(posture.step(request(true), m, DT, out));
        follow(m, out);
    }
    assert(out.stage == Stage::MOVE && !out.transition_paused);
    m.chassis_yaw_rate = 0.7F;
    for (int i = 0; i < 200; ++i)
    {
        assert(posture.step(request(true), m, DT, out));
        follow(m, out);
    }
    assert(out.transition_paused && out.stage == Stage::MOVE && out.joints[FoldPosture::FOLD_MOTOR].rate == 0.0F);
    const float paused_at = out.joints[FoldPosture::FOLD_MOTOR].angle_rad;
    m.chassis_yaw_rate = -0.65F;
    for (int i = 0; i < 200; ++i)
    {
        assert(posture.step(request(true), m, DT, out));
        follow(m, out);
    }
    assert(out.transition_paused && near(out.joints[FoldPosture::FOLD_MOTOR].angle_rad, paused_at));
    m.chassis_yaw_rate = 0.3F; // 低于 0.6 rad/s：接着走
    run_until(posture, m, request(true), Fold::DEPLOYED, out);
    assert(!out.transition_paused);
}

// 折叠电机卡住：移动时跟不上曲线 0.5 s 判为卡住，曲线停在电机当时的位置；请求不变就一直停着，掉头解除
void test_fold_stall()
{
    FoldPosture posture = make();
    FoldPosture::Measurement m = at(0, 0, 0, 0);
    FoldPosture::Output out{};
    for (int tick = 0;
         tick < 600 && !(out.stage == Stage::MOVE && out.joints[FoldPosture::FOLD_MOTOR].angle_rad > 0.3F);
         ++tick)
    {
        assert(posture.step(request(true), m, DT, out));
        follow(m, out);
    }
    assert(out.stage == Stage::MOVE && !out.fold_stalled);
    const float stuck = m.angle_rad[FoldPosture::FOLD_MOTOR];
    int ticks = 0;
    for (; ticks < 2000 && !out.fold_stalled; ++ticks)
    {
        assert(posture.step(request(true), m, DT, out));
        follow(m, out);
        m.angle_rad[FoldPosture::FOLD_MOTOR] = stuck;
        m.rate[FoldPosture::FOLD_MOTOR] = 0.0F;
    }
    assert(out.fold_stalled && out.fold_stall_count == 1U && out.stage == Stage::MOVE && out.fold == Fold::DEPLOYING);
    assert(ticks > 500 && ticks < 700); // 差到 0.12 rad 用几十毫秒，再持续 0.5 s
    assert(near(out.joints[FoldPosture::FOLD_MOTOR].angle_rad, stuck) &&
           out.joints[FoldPosture::FOLD_MOTOR].rate == 0.0F);
    assert(!out.pitch_free && !out.locked);
    // 请求不变：一直停着，电机松开了也不自己接着走
    for (int i = 0; i < 1000; ++i)
    {
        assert(posture.step(request(true), m, DT, out));
        follow(m, out);
    }
    assert(out.fold_stalled && near(out.joints[FoldPosture::FOLD_MOTOR].angle_rad, stuck) && out.stage == Stage::MOVE);
    // 掉头收起：解除，从卡住的位置往回走完
    run_until(posture, m, request(false), Fold::STOWED, out);
    assert(!out.fold_stalled && out.fold_stall_count == 1U);
    // 再展开：照常完成
    run_until(posture, m, request(true), Fold::DEPLOYED, out);
    assert(!out.fold_stalled && out.fold_stall_count == 1U);
}

// 到位保持超时：电机停在容差外（提前顶住撞块）2 s 判为卡住，不再顶着；掉头解除
void test_settle_timeout()
{
    FoldPosture posture = make();
    FoldPosture::Measurement m = at(0, 0, 0, 0);
    FoldPosture::Output out{};
    for (int tick = 0; tick < 5000 && out.stage != Stage::SETTLE; ++tick)
    {
        assert(posture.step(request(true), m, DT, out));
        follow(m, out);
    }
    assert(out.stage == Stage::SETTLE);
    const float stuck = DEPLOYED_MOTOR - 0.05F; // 容差 0.02 之外
    int ticks = 0;
    for (; ticks < 5000 && !out.fold_stalled; ++ticks)
    {
        assert(posture.step(request(true), m, DT, out));
        follow(m, out);
        m.angle_rad[FoldPosture::FOLD_MOTOR] = stuck;
        m.rate[FoldPosture::FOLD_MOTOR] = 0.0F;
    }
    assert(out.fold_stalled && out.stage == Stage::SETTLE && out.fold == Fold::DEPLOYING);
    assert(ticks >= 1995 && ticks <= 2005);
    assert(near(out.joints[FoldPosture::FOLD_MOTOR].angle_rad, stuck) && !out.locked && !out.pitch_free);
    run_until(posture, m, request(false), Fold::STOWED, out);
    assert(!out.fold_stalled);
}

} // namespace

/** 跑 ticks 拍（理想跟随），返回最后一拍的转向许可。 */
bool steer_after(FoldPosture &posture,
                 FoldPosture::Measurement &m,
                 const FoldPosture::Request &req,
                 int ticks,
                 FoldPosture::Output &out)
{
    for (int tick = 0; tick < ticks; ++tick)
    {
        assert(posture.step(req, m, DT, out));
        follow(m, out);
    }
    return out.steer_permitted;
}

// 收纳锁零：收起、空闲时不瞄准，大 yaw 限速回到最近的零位、小 yaw 回中，稳住后许可手动转向；
// 偏离零位撤销（滞回），开始展开立刻撤销
void test_stowed_lock_zero()
{
    const FoldPosture::Parameters p = parameters();
    const int settle = static_cast<int>(p.settle_time_s / DT);                // 100 拍
    const int tracking = static_cast<int>(p.transition_tracking_time_s / DT); // 50 拍
    FoldPosture posture = make();
    // 上电时大 yaw 被转过 0.5 rad、小 yaw 偏 0.3：瞄准请求不管，大 yaw 经目标曲线回零，小 yaw 直接回中
    FoldPosture::Measurement m = at(0.5F, 0.3F, 0, 0);
    m.chassis_yaw_rad = 3.0F;
    posture.reset(m);
    FoldPosture::Output out{};
    const FoldPosture::Request aim = request(false, ChassisMode::FREE, 1.0F, 0.4F);
    assert(posture.step(aim, m, DT, out));
    assert(!out.aiming && !out.steer_permitted && out.fold == Fold::STOWED && out.stage == Stage::IDLE);
    assert(out.joints[FoldPosture::SMALL_YAW].angle_rad == 0.0F &&
           near(out.joints[FoldPosture::PITCH].angle_rad, 0.0F));
    float previous = out.joints[FoldPosture::BIG_YAW].angle_rad;
    assert(previous < 0.5F && previous > 0.49F);
    int ticks = 0;
    for (; ticks < 2000 && !out.steer_permitted; ++ticks)
    {
        follow(m, out);
        assert(posture.step(aim, m, DT, out));
        const float big = out.joints[FoldPosture::BIG_YAW].angle_rad;
        assert(std::fabs(big - previous) <= p.big_yaw_rate_rad_per_second * DT * 1.001F);
        assert(big >= -1e-5F); // 不冲过零位
        previous = big;
    }
    // 0.5 rad、6 rad/s、30 rad/s² 约 0.25 s，再在零位保持 0.1 s
    assert(out.steer_permitted && ticks > 250 && ticks < 500);
    assert(near(out.joints[FoldPosture::BIG_YAW].angle_rad, 0.0F) && out.joints[FoldPosture::BIG_YAW].rate == 0.0F);

    // 撤销：大 yaw 被磕偏 0.15 rad（超过跟踪容差 0.12）不到 0.05 s 不撤，够了就撤
    for (int tick = 0; tick < tracking - 5; ++tick)
    {
        m.angle_rad[FoldPosture::BIG_YAW] = 0.15F;
        assert(posture.step(aim, m, DT, out));
    }
    assert(out.steer_permitted);
    for (int tick = 0; tick < 10; ++tick)
    {
        m.angle_rad[FoldPosture::BIG_YAW] = 0.15F;
        assert(posture.step(aim, m, DT, out));
    }
    assert(!out.steer_permitted && near(out.joints[FoldPosture::BIG_YAW].angle_rad, 0.0F, 0.15F));
    // 滞回：回到 0.05（容差 0.02 与 0.12 之间）不重新许可；回到零位保持 0.1 s 才许可
    for (int tick = 0; tick < 3 * settle; ++tick)
    {
        m.angle_rad[FoldPosture::BIG_YAW] = 0.05F;
        assert(posture.step(aim, m, DT, out));
    }
    assert(!out.steer_permitted);
    m.angle_rad[FoldPosture::BIG_YAW] = 0.0F;
    m.rate[FoldPosture::BIG_YAW] = 0.0F;
    assert(!steer_after(posture, m, aim, settle - 5, out));
    assert(steer_after(posture, m, aim, 10, out));
    // 小 yaw 偏离同样撤销
    for (int tick = 0; tick < tracking + 2; ++tick)
    {
        m.angle_rad[FoldPosture::SMALL_YAW] = -0.13F;
        assert(posture.step(aim, m, DT, out));
    }
    assert(!out.steer_permitted);
    assert(steer_after(posture, m, aim, settle + 5, out));

    // 底盘还在转时请求展开：撤销转向，准备阶段等底盘转速降到 spin_stop_rate 以下才动折叠电机
    m.chassis_yaw_rate = 1.5F;
    assert(posture.step(request(true), m, DT, out));
    assert(!out.steer_permitted && out.fold == Fold::DEPLOYING && out.stage == Stage::PREPARE);
    for (int tick = 0; tick < 300; ++tick)
    {
        assert(posture.step(request(true), m, DT, out));
        follow(m, out);
    }
    assert(out.stage == Stage::PREPARE && out.joints[FoldPosture::FOLD_MOTOR].angle_rad == 0.0F);
    m.chassis_yaw_rate = 0.3F;
    assert(posture.step(request(true), m, DT, out));
    assert(out.stage == Stage::MOVE && !out.steer_permitted);

    // 大 yaw 整圈转过（滑环）：回到最近的零位 2π，不倒转一圈
    FoldPosture turned = make();
    FoldPosture::Measurement n = at(2.0F * math::PI + 0.3F, 0, 0, 0);
    turned.reset(n);
    assert(steer_after(turned, n, aim, 1000, out));
    assert(near(n.angle_rad[FoldPosture::BIG_YAW], 2.0F * math::PI, 1e-4F));
}

// 收起前大 yaw 先回零位：从展开位请求收起，准备阶段大 yaw 没回到零位容差以内时折叠电机不动；
// 移动中大 yaw 被带偏超过跟踪容差，曲线停住
void test_stow_centers_big_yaw()
{
    const FoldPosture::Parameters p = parameters();
    FoldPosture posture = make();
    FoldPosture::Measurement m = at(0.5F, 0.2F, DEPLOYED_MOTOR, -1.0F);
    posture.reset(m);
    FoldPosture::Output out{};
    bool moved_before_centered = false;
    int prepare_ticks = 0;
    for (int tick = 0; tick < 2000 && out.stage != Stage::MOVE; ++tick)
    {
        assert(posture.step(request(false, ChassisMode::FOLLOW, 0.7F), m, DT, out));
        if (out.stage == Stage::PREPARE)
        {
            ++prepare_ticks;
            assert(!out.aiming && out.joints[FoldPosture::SMALL_YAW].angle_rad == 0.0F);
            moved_before_centered =
                moved_before_centered || out.joints[FoldPosture::FOLD_MOTOR].angle_rad != DEPLOYED_MOTOR;
        }
        follow(m, out);
    }
    assert(out.stage == Stage::MOVE && !moved_before_centered && prepare_ticks > 200);
    assert(std::fabs(m.angle_rad[FoldPosture::BIG_YAW]) <= p.settle_tolerance_rad);
    // 移动中大 yaw 被带偏 0.2 rad：0.05 s 后曲线停住，回零后接着走，照常收起
    for (int tick = 0; tick < 200; ++tick)
    {
        assert(posture.step(request(false), m, DT, out));
        follow(m, out);
        m.angle_rad[FoldPosture::BIG_YAW] = 0.2F;
        m.rate[FoldPosture::BIG_YAW] = 0.0F;
    }
    assert(out.transition_paused && out.stage == Stage::MOVE && out.joints[FoldPosture::FOLD_MOTOR].rate == 0.0F);
    m.angle_rad[FoldPosture::BIG_YAW] = 0.0F;
    run_until(posture, m, request(false), Fold::STOWED, out);
    assert(!out.transition_paused && !out.aiming);
    assert(steer_after(posture, m, request(false), 200, out));
}

int main()
{
    test_parameters();
    test_reset();
    test_deploy_and_spin();
    test_lock();
    test_settle_lock_window();
    test_stow_waits_for_spin();
    test_reverse_midway();
    test_follow_window();
    test_big_yaw_brakes();
    test_window_ratchet();
    test_window_while_turning();
    test_big_yaw_continuous();
    test_big_yaw_resync();
    test_pitch();
    test_pitch_locked_while_folding();
    test_transition_stall();
    test_transition_chassis_turning();
    test_fold_stall();
    test_settle_timeout();
    test_at_deployed();
    test_stowed_lock_zero();
    test_stow_centers_big_yaw();
    return 0;
}
