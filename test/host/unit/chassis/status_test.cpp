// chassis::Status 在 platform/mock 上：8 个关节由测试经 JointLink 扮演驱动，底盘能力的报告直接改，
// referee.link、power.measurement 与 imu.attitude 由测试发布，订阅 chassis.state。
// 覆盖：参数检查（含底盘报告的指针）、关节故障的位序（离线、报故障）、安全门锁住（任一关节被禁止）、
// 裁判系统在线、电流计在线的边界（49 ms 还算、50 ms 不算）、阶段与实测速度、IMU 的 wz 与它的回退。
#include "chassis/chassis.hpp"
#include "chassis/status.hpp"
#include "mock_os.hpp"
#include "topics/chassis.hpp"
#include "topics/imu.hpp"
#include "topics/power.hpp"
#include "topics/referee.hpp"

#include <array>
#include <cassert>
#include <cstddef>
#include <cstdio>

namespace
{

using device::Joint;
using device::JointLink;

constexpr hal::os::Microseconds MS{1000U};

void bind(Joint &joint)
{
    JointLink::Binding binding{};
    binding.modes = JointLink::TORQUE_ONLY;
    binding.motor_maximum_torque_newton_meter = 1.0F;
    assert(JointLink::bind(joint, binding));
    JointLink::set_available(joint, true);
    JointLink::set_status(joint, true, false, false, 0U);
}

} // namespace

int main()
{
    mock::reset();
    hal::os::Microseconds now{1000U};
    mock::set_now_us(now);

    std::array<Joint, chassis::SwerveChassis::WHEEL_COUNT> wheels{};
    std::array<Joint, chassis::SwerveChassis::STEER_COUNT> steers{};
    chassis::SwerveChassis::Report chassis_report{};
    chassis::Status::Config config{{&wheels[0], &wheels[1], &wheels[2], &wheels[3]},
                                   {&steers[0], &steers[1], &steers[2], &steers[3]},
                                   &chassis_report};

    // 参数检查：缺一个关节、没有底盘报告都拒绝（还没取发布者）
    chassis::Status status;
    chassis::Status::Config missing = config;
    missing.steers[2] = nullptr;
    assert(!status.init(missing));
    chassis::Status::Config wrong_count = config; // 舵的个数与给的指针对不上、个数超出
    wrong_count.steer_count = 0U;
    assert(!status.init(wrong_count));
    wrong_count.steer_count = chassis::Status::MAX_STEERS + 1U;
    assert(!status.init(wrong_count));
    chassis::Status::Config no_chassis = config;
    no_chassis.chassis = nullptr;
    assert(!status.init(no_chassis));

    for (Joint &joint : wheels)
    {
        bind(joint);
    }
    for (Joint &joint : steers)
    {
        bind(joint);
    }
    topic::Publisher<topics::referee::Link> link = topics::referee::link.claim_publisher();
    topic::Publisher<topics::power::Measurement> measurement = topics::power::measurement.claim_publisher();
    topic::Publisher<topics::imu::Attitude> attitude_publisher = topics::imu::attitude.claim_publisher();
    assert(link && measurement && attitude_publisher);
    topic::Subscriber<topics::chassis::State> state{topics::chassis::state};
    assert(status.init(config));

    auto step = [&]()
    {
        mock::set_now_us(now);
        status.step(now);
        topics::chassis::State message{};
        assert(state.update(message));
        now += MS;
        return message;
    };

    // 全部在线、没被禁止、没有裁判系统与电流计
    topics::chassis::State message = step();
    assert(message.phase == topics::chassis::Phase::DISABLED);
    assert(!message.gate_locked && !message.referee_online && !message.power_meter_online && !message.power_limited);
    assert(message.joint_fault == 0U);
    assert(message.vx == 0.0F && message.vy == 0.0F && message.wz == 0.0F);
    assert(status.report().published == 1U);

    // 左下轮离线（bit1）、右上舵报故障（bit4 + 3 = bit7）
    JointLink::set_status(wheels[1], false, false, false, 0U);
    JointLink::set_status(steers[3], true, false, true, 0x0AU);
    message = step();
    assert(message.joint_fault == 0x82U);

    // 安全门：任一关节被禁止就算锁住
    steers[0].set_inhibited(true);
    message = step();
    assert(message.gate_locked);
    steers[0].set_inhibited(false);
    message = step();
    assert(!message.gate_locked);

    // 裁判系统在线跟着 referee.link
    topics::referee::Link link_message{};
    link_message.connected = true;
    link.publish(link_message);
    message = step();
    assert(message.referee_online);
    link_message.connected = false;
    link.publish(link_message);
    message = step();
    assert(!message.referee_online);

    // 电流计：收到之后 49 ms 还算在线，50 ms 不算
    topics::power::Measurement power{};
    measurement.publish(power);
    const hal::os::Microseconds received = now;
    message = step();
    assert(message.power_meter_online);
    while (now < received + 49U * MS)
    {
        static_cast<void>(step());
    }
    message = step(); // received + 49 ms
    assert(message.power_meter_online);
    message = step(); // received + 50 ms
    assert(!message.power_meter_online);
    assert(status.report().last.joint_fault == message.joint_fault);

    // 阶段取底盘能力的报告：手动模式协议里没有，发 DISABLED
    chassis_report.phase = chassis::SwerveChassis::Phase::ALIGN;
    message = step();
    assert(message.phase == topics::chassis::Phase::ALIGN);
    chassis_report.phase = chassis::SwerveChassis::Phase::RUN;
    message = step();
    assert(message.phase == topics::chassis::Phase::RUN);
    chassis_report.phase = chassis::SwerveChassis::Phase::MANUAL;
    message = step();
    assert(message.phase == topics::chassis::Phase::DISABLED);
    chassis_report.phase = chassis::SwerveChassis::Phase::DISABLED;
    message = step();
    assert(message.phase == topics::chassis::Phase::DISABLED);

    // 速度取里程计；没有 IMU 时 wz 也是里程计
    chassis_report.odometry = {0.4F, -0.2F, 0.3F};
    message = step();
    assert(message.vx == 0.4F && message.vy == -0.2F && message.wz == 0.3F);
    assert(!status.report().wz_from_imu);

    // IMU 可用时 wz 用它
    topics::imu::Attitude attitude{};
    attitude.valid = true;
    attitude.state = topics::imu::State::READY;
    attitude.gyro_rad_per_sec = {0.0F, 0.0F, 0.5F};
    attitude_publisher.publish(attitude);
    message = step();
    assert(message.wz == 0.5F && status.report().wz_from_imu);

    // 上电标定窗口（SETTLING）不用 IMU
    attitude.state = topics::imu::State::SETTLING;
    attitude_publisher.publish(attitude);
    message = step();
    assert(message.wz == 0.3F && !status.report().wz_from_imu);
    attitude.state = topics::imu::State::READY;
    attitude_publisher.publish(attitude);
    message = step();
    assert(message.wz == 0.5F && status.report().wz_from_imu);

    // 姿态无效时也不用 IMU
    attitude.valid = false;
    attitude_publisher.publish(attitude);
    message = step();
    assert(message.wz == 0.3F && !status.report().wz_from_imu);
    attitude.valid = true;
    attitude_publisher.publish(attitude);
    message = step();
    assert(message.wz == 0.5F && status.report().wz_from_imu);

    // 上一份 IMU 之后 19 ms 还用 IMU，20 ms 退回里程计
    const hal::os::Microseconds attitude_received = now - MS;
    while (now < attitude_received + 19U * MS)
    {
        static_cast<void>(step());
    }
    message = step(); // attitude_received + 19 ms
    assert(message.wz == 0.5F && status.report().wz_from_imu);
    message = step(); // attitude_received + 20 ms
    assert(message.wz == 0.3F && !status.report().wz_from_imu);

    std::puts("chassis_status: 全部通过");
    return 0;
}
