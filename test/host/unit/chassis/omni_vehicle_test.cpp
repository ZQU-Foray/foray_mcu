// 全向轮底盘（OmniChassis）的整车速度模式：4 个关节由测试经 JointLink 扮演驱动，车体是下面的
// 四全向轮 + 线性轮胎（只有滚动方向有力）+ 刚体三自由度；command.chassis 由测试每 2 ms 发布一次。
// 参数是哨兵的量级，不是实测值。一个进程跑完全部场景：发布者只有一个，底盘每个场景重新 init。
#include "chassis/chassis.hpp"
#include "chassis/status.hpp"
#include "driver/motor/joint.hpp"
#include "mock_hal.hpp"
#include "mock_os.hpp"
#include "topics/chassis.hpp"
#include "topics/command.hpp"
#include "topics/safety.hpp"
#include "utils/math/basic_math.hpp"

#include <array>
#include <cassert>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>

namespace
{

using Chassis = chassis::OmniChassis;
using topics::command::ChassisMode;

constexpr std::size_t WHEEL_COUNT{Chassis::WHEEL_COUNT};
constexpr hal::os::Microseconds STEP_US{1000U};
constexpr double PI{3.14159265358979323846};

static_assert(Chassis::JOINT_COUNT == 4U && !Chassis::HAS_STEER);
static_assert(Chassis::TUNABLE_FIELDS.size() == 104U); // 4 轮 × (10 个增益 + 10 项 LADRC) + dt + 21 + 2
static_assert(sizeof(Chassis::CaptureSample) == 100U);

void require(bool condition, const char *message)
{
    if (!condition)
    {
        std::fprintf(stderr, "失败：%s\n", message);
        assert(false);
    }
}

bool near(double actual, double expected, double tolerance)
{
    return std::fabs(actual - expected) <= tolerance;
}

/** 四全向轮车体，显式欧拉，10 个子步 / ms。 */
struct Plant
{
    static constexpr double MASS{20.0};
    static constexpr double INERTIA_Z{0.8};
    static constexpr double RADIUS{0.06};
    static constexpr double WHEEL_INERTIA{0.003};
    static constexpr double WHEEL_DAMPING{0.01};
    static constexpr double STIFFNESS{600.0}; // N·s/m，滚动方向
    static constexpr std::array<double, 4> X{0.2, -0.2, -0.2, 0.2};
    static constexpr std::array<double, 4> Y{0.2, 0.2, -0.2, -0.2};
    static constexpr std::array<double, 4> DIRECTION{0.75 * PI, -0.75 * PI, -0.25 * PI, 0.25 * PI};

    double vx{0.0}; // 车体系
    double vy{0.0};
    double wz{0.0};
    double yaw{0.0};
    std::array<double, 4> rate{};
    std::array<double, 4> angle{};

    void advance(const std::array<double, 4> &torque, double dt)
    {
        constexpr int SUBSTEPS{10};
        const double step = dt / SUBSTEPS;
        for (int substep = 0; substep < SUBSTEPS; ++substep)
        {
            double force_x = 0.0;
            double force_y = 0.0;
            double moment = 0.0;
            for (std::size_t index = 0U; index < WHEEL_COUNT; ++index)
            {
                const double ux = std::cos(DIRECTION[index]);
                const double uy = std::sin(DIRECTION[index]);
                const double ground = (vx - wz * Y[index]) * ux + (vy + wz * X[index]) * uy;
                const double force = STIFFNESS * (RADIUS * rate[index] - ground);
                force_x += force * ux;
                force_y += force * uy;
                moment += force * (X[index] * uy - Y[index] * ux);
                rate[index] += (torque[index] - WHEEL_DAMPING * rate[index] - RADIUS * force) / WHEEL_INERTIA * step;
                angle[index] += rate[index] * step;
            }
            const double acceleration_x = force_x / MASS + wz * vy;
            const double acceleration_y = force_y / MASS - wz * vx;
            vx += acceleration_x * step;
            vy += acceleration_y * step;
            yaw += wz * step;
            wz += moment / INERTIA_Z * step;
        }
    }
};

Chassis::Parameters parameters()
{
    Chassis::Parameters value{};
    for (std::size_t index = 0U; index < WHEEL_COUNT; ++index)
    {
        value.tunable.speed[index] = {0.5F, 2.5F, 0.0F, 0.3F, 2.46F};
        value.tunable.position[index] = {8.0F, 0.0F, 0.0F, 0.0F, 10.0F};
        value.maximum_torque_newton_meter[index] = 3.0F;
        value.maximum_speed_rad_per_second[index] = 40.0F;
        value.tunable.drive.wheels[index] = {static_cast<float>(Plant::X[index]),
                                             static_cast<float>(Plant::Y[index]),
                                             static_cast<float>(Plant::DIRECTION[index])};
    }
    value.tunable.default_dt_seconds = 0.001F;
    value.tunable.drive.wheel_radius_m = static_cast<float>(Plant::RADIUS);
    value.tunable.drive.maximum_wheel_speed_mps = 2.2F;
    value.tunable.drive.maximum_speed_mps = 2.0F;
    value.tunable.drive.maximum_rate_rad_per_second = 8.0F;
    value.tunable.drive.acceleration_mps2 = 3.0F;
    value.tunable.drive.angular_acceleration_rad_per_second2 = 20.0F;
    value.tunable.drive.follow_kp = 6.0F;
    value.tunable.drive.follow_kd = 0.3F;
    value.tunable.drive.extrapolation_limit_us = 10000U;
    value.tunable.vehicle = {1U, 30000U};
    return value;
}

struct Rig
{
    Rig()
    {
        mock::reset();
        publisher = topics::command::chassis.claim_publisher();
        require(static_cast<bool>(publisher), "拿不到 command.chassis 的发布者");
        stop_publisher = topics::safety::stop.claim_publisher();
        require(static_cast<bool>(stop_publisher), "拿不到 safety.stop 的发布者");
        for (device::Joint &joint : wheels)
        {
            device::JointLink::Binding binding{};
            binding.modes = device::JointLink::TORQUE_ONLY;
            binding.motor_maximum_torque_newton_meter = 3.0F;
            require(device::JointLink::bind(joint, binding), "绑不上轮关节");
            device::JointLink::set_available(joint, true);
        }
        require(status.init(chassis::Status::Config{
                    {&wheels[0], &wheels[1], &wheels[2], &wheels[3]}, {}, &chassis.report(), 0U}),
                "Status init 失败");
        restart(parameters());
    }

    /** 重新 init 底盘、车停在原点；时间继续往前走。 */
    void restart(const Chassis::Parameters &value)
    {
        require(chassis.init(Chassis::Config{
                    {&wheels[0], &wheels[1], &wheels[2], &wheels[3]}, {}, value, capture.data(), capture.size()}),
                "底盘 init 失败");
        plant = Plant{};
        torque = {};
        gimbal_yaw = 0.0;
        gimbal_rate = 0.0;
        publishing = true;
        offline = WHEEL_COUNT;
        for (device::Joint &joint : wheels)
        {
            joint.set_inhibited(false);
            joint.disable();
        }
    }

    void command(ChassisMode mode, float vx, float vy, float wz)
    {
        message.mode = mode;
        message.vx = vx;
        message.vy = vy;
        message.wz = wz;
    }

    void step()
    {
        mock::set_now_us(now);
        for (std::size_t index = 0U; index < WHEEL_COUNT; ++index)
        {
            device::MotorFeedback feedback{};
            feedback.position_rad = static_cast<float>(plant.angle[index]);
            feedback.velocity_rad_per_second = static_cast<float>(plant.rate[index]);
            feedback.torque_newton_meter = static_cast<float>(torque[index]);
            feedback.stamp_us = now;
            device::JointLink::publish(wheels[index], feedback);
            device::JointLink::set_status(
                wheels[index], index != offline, device::JointLink::enable_requested(wheels[index]), false, 0U);
        }
        if (publishing && (cycle % 2U) == 0U)
        {
            message.yaw_joint_rad = math::wrap_pi(static_cast<float>(gimbal_yaw - plant.yaw));
            message.yaw_joint_rate = static_cast<float>(gimbal_rate - plant.wz);
            message.timestamp_us = now;
            publisher.publish(message);
            topics::safety::Stop stop{};
            stop.arm_sequence = arm_sequence; // 操作手每确认一次加 1
            stop.timestamp_us = now;
            stop_publisher.publish(stop);
        }
        chassis.step(now);
        status.step(now);
        for (std::size_t index = 0U; index < WHEEL_COUNT; ++index)
        {
            torque[index] = device::JointLink::command(wheels[index], now).torque_newton_meter;
        }
        plant.advance(torque, 1.0e-3);
        gimbal_yaw += gimbal_rate * 1.0e-3;
        now += STEP_US;
        ++cycle;
    }

    void run(double seconds)
    {
        const int count = static_cast<int>(seconds * 1000.0 + 0.5);
        for (int index = 0; index < count; ++index)
        {
            step();
        }
    }

    [[nodiscard]] topics::chassis::State state()
    {
        topics::chassis::State value{};
        require(subscriber.update(value), "没有新的 chassis.state");
        return value;
    }

    [[nodiscard]] bool stopped() const
    {
        for (std::size_t index = 0U; index < WHEEL_COUNT; ++index)
        {
            if (torque[index] != 0.0 || device::JointLink::enable_requested(wheels[index]))
            {
                return false;
            }
        }
        return chassis.report().phase == chassis::Phase::DISABLED;
    }

    Plant plant{};
    std::array<device::Joint, WHEEL_COUNT> wheels{};
    std::array<double, WHEEL_COUNT> torque{};
    Chassis chassis{};
    chassis::Status status{};
    std::array<Chassis::CaptureSample, 64U> capture{};
    topic::Publisher<topics::command::Chassis> publisher{};
    topic::Publisher<topics::safety::Stop> stop_publisher{};
    std::uint32_t arm_sequence{3U};
    topic::Subscriber<topics::chassis::State> subscriber{topics::chassis::state};
    topics::command::Chassis message{};
    double gimbal_yaw{0.0};
    double gimbal_rate{0.0};
    bool publishing{true};
    std::size_t offline{WHEEL_COUNT};
    hal::os::Microseconds now{1000U};
    std::uint32_t cycle{0U};
};

void test_enable(Rig &rig)
{
    rig.command(ChassisMode::FREE, 1.0F, 0.0F, 0.0F);
    rig.step();
    // 没有舵：使能那一拍就进 RUN，不停在 ALIGN；那一拍不出力
    require(rig.chassis.report().phase == chassis::Phase::RUN, "使能那一拍该进 RUN");
    require(rig.chassis.report().vehicle.enable_count == 1U, "只该使能一次");
    for (const double torque : rig.torque)
    {
        require(torque == 0.0, "使能那一拍不该出力");
    }
}

void test_translate(Rig &rig)
{
    rig.restart(parameters());
    rig.command(ChassisMode::FREE, 1.0F, 0.0F, 0.0F);
    rig.run(2.0);
    require(near(rig.plant.vx, 1.0, 0.02) && near(rig.plant.vy, 0.0, 0.01) && near(rig.plant.wz, 0.0, 0.02),
            "向前的稳态速度不对");
    rig.command(ChassisMode::FREE, 0.0F, 1.0F, 0.0F);
    rig.run(2.0);
    require(near(rig.plant.vx, 0.0, 0.01) && near(rig.plant.vy, 1.0, 0.02), "向左的稳态速度不对");
    // chassis.state 的里程计与车体一致，没有舵的故障位
    const topics::chassis::State state = rig.state();
    require(state.phase == topics::chassis::Phase::RUN && state.joint_fault == 0U, "状态不对");
    require(near(state.vy, rig.plant.vy, 0.05) && near(state.vx, rig.plant.vx, 0.05), "里程计不对");

    // 云台朝左：向前就是车往左
    rig.restart(parameters());
    rig.gimbal_yaw = PI / 2.0;
    rig.command(ChassisMode::FREE, 1.0F, 0.0F, 0.0F);
    rig.run(2.0);
    require(near(rig.plant.vx, 0.0, 0.02) && near(rig.plant.vy, 1.0, 0.02), "该按云台的朝向走");
}

void test_spin(Rig &rig)
{
    rig.restart(parameters());
    rig.command(ChassisMode::SPIN, 0.0F, 0.0F, 6.0F);
    rig.run(2.0);
    require(near(rig.plant.wz, 6.0, 0.1), "小陀螺的转速不对");
    require(std::hypot(rig.plant.vx, rig.plant.vy) < 0.02, "小陀螺不该平移");

    // 边转边走：世界系（云台不动）里的平均速度是指令方向
    rig.command(ChassisMode::SPIN, 0.6F, 0.0F, 6.0F);
    rig.run(1.5);
    double world_x = 0.0;
    double world_y = 0.0;
    constexpr int SAMPLES{2000};
    for (int index = 0; index < SAMPLES; ++index)
    {
        rig.step();
        world_x += rig.plant.vx * std::cos(rig.plant.yaw) - rig.plant.vy * std::sin(rig.plant.yaw);
        world_y += rig.plant.vx * std::sin(rig.plant.yaw) + rig.plant.vy * std::cos(rig.plant.yaw);
    }
    world_x /= SAMPLES;
    world_y /= SAMPLES;
    std::printf("小陀螺加平移：世界系平均速度 %.3f, %.3f m/s（指令 0.6, 0）\n", world_x, world_y);
    require(near(world_x, 0.6, 0.06) && near(world_y, 0.0, 0.08), "边转边走的方向不对");
}

void test_follow(Rig &rig)
{
    rig.restart(parameters());
    rig.gimbal_yaw = 1.0;
    rig.command(ChassisMode::FOLLOW, 0.0F, 0.0F, 0.0F);
    rig.run(2.0);
    require(near(rig.plant.yaw, 1.0, 0.03) && near(rig.plant.wz, 0.0, 0.03), "该转到云台的朝向");
}

void test_stops(Rig &rig)
{
    // 断链
    rig.restart(parameters());
    rig.command(ChassisMode::FREE, 1.0F, 0.0F, 0.0F);
    rig.run(1.0);
    rig.publishing = false;
    rig.run(0.028);
    require(rig.chassis.report().phase == chassis::Phase::RUN, "30 ms 内还该跑");
    rig.run(0.004);
    require(rig.stopped() && rig.chassis.report().vehicle.stop_reason == chassis::DisableReason::COMMAND_TIMEOUT,
            "断链该停");
    rig.publishing = true;
    rig.run(0.01);
    require(rig.chassis.report().phase == chassis::Phase::RUN, "恢复指令该继续");

    // 一个轮子离线：全车停，故障位只有那一个轮子
    rig.offline = 2U;
    rig.run(0.002);
    require(rig.stopped() && rig.chassis.report().vehicle.stop_reason == chassis::DisableReason::JOINT_FAULT,
            "轮子离线该整车停");
    require(rig.state().joint_fault == 0x04U, "故障位该是右下轮");
    rig.offline = WHEEL_COUNT;
    rig.run(0.01);
    // 反馈恢复了也不自己转起来：要操作手重新确认（arm_sequence 变了），只来 DISABLED 不算
    require(rig.stopped() && rig.chassis.report().vehicle.reason == chassis::DisableReason::REARM_REQUIRED,
            "轮子恢复后该等重新确认");
    rig.command(ChassisMode::DISABLED, 0.0F, 0.0F, 0.0F);
    rig.run(0.004);
    rig.command(ChassisMode::FREE, 1.0F, 0.0F, 0.0F);
    rig.run(0.01);
    require(rig.stopped() && rig.chassis.report().vehicle.reason == chassis::DisableReason::REARM_REQUIRED,
            "只来 DISABLED 不该算重新确认");
    ++rig.arm_sequence;
    rig.run(0.01);
    require(rig.chassis.report().phase == chassis::Phase::RUN, "重新确认后该继续");

    // 安全门
    rig.wheels[1].set_inhibited(true);
    rig.run(0.002);
    require(rig.stopped() && rig.chassis.report().vehicle.stop_reason == chassis::DisableReason::GATE_LOCKED,
            "安全门锁住该停");
    require(rig.state().gate_locked, "状态该报安全门锁住");
    rig.wheels[1].set_inhibited(false);
    rig.run(0.01);

    // 指令 DISABLED
    rig.command(ChassisMode::DISABLED, 0.0F, 0.0F, 0.0F);
    rig.run(0.004);
    require(rig.stopped() && rig.chassis.report().vehicle.stop_reason == chassis::DisableReason::COMMAND_DISABLED,
            "指令 DISABLED 该停");
}

void test_vehicle_off(Rig &rig)
{
    Chassis::Parameters value = parameters();
    value.tunable.vehicle.enabled = 0U;
    rig.restart(value);
    rig.command(ChassisMode::FREE, 1.0F, 0.0F, 0.0F);
    rig.run(0.1);
    require(rig.stopped() && rig.chassis.report().vehicle.reason == chassis::DisableReason::VEHICLE_OFF,
            "整车模式关着不该动");

    // 手动：只让左上轮转，装车标定用
    Chassis::Command manual{};
    manual.sequence = 1U;
    manual.enable = 1U;
    manual.mode.fill(static_cast<std::uint32_t>(chassis::Mode::TORQUE));
    manual.mode[0] = static_cast<std::uint32_t>(chassis::Mode::SPEED);
    manual.target[0] = 3.0F;
    rig.chassis.request_command(manual);
    rig.run(0.05);
    require(rig.chassis.report().phase == chassis::Phase::MANUAL, "该进手动");
    require(rig.torque[0] > 0.0 && rig.torque[1] == 0.0 && rig.torque[2] == 0.0 && rig.torque[3] == 0.0,
            "只该左上轮出力");
}

void test_parameters(Rig &rig)
{
    Chassis rejected;
    Chassis::Config config{{&rig.wheels[0], &rig.wheels[1], &rig.wheels[2], &rig.wheels[3]}, {}, parameters()};
    config.parameters.tunable.drive.wheels = {};
    require(!rejected.init(config), "没填几何该被拒");
    config.parameters = parameters();
    config.parameters.tunable.drive.maximum_wheel_speed_mps = 2.5F; // 超过 0.06 × 40
    require(!rejected.init(config), "轮速上限超过关节最大转速该被拒");
    config.parameters = parameters();
    config.wheels[3] = nullptr;
    require(!rejected.init(config), "缺一个轮子该被拒");
}

} // namespace

int main()
{
    Rig rig;
    test_enable(rig);
    test_translate(rig);
    test_spin(rig);
    test_follow(rig);
    test_stops(rig);
    test_vehicle_off(rig);
    test_parameters(rig);
    return 0;
}
