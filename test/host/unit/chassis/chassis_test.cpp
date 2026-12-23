// chassis：4 轮（M3508_268_17，CAN1）+ 4 舵（GM6020，CAN2）经 DjiMotor 与 mock CAN；闭环只经关节 Joint。
#include "chassis/chassis.hpp"
#include "driver/can_bus/can_bus.hpp"
#include "driver/motor/dji/dji_models.hpp"
#include "driver/motor/dji/dji_motor.hpp"
#include "driver/motor/joint.hpp"
#include "mock_hal.hpp"
#include "mock_os.hpp"

#include <array>
#include <cassert>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>

namespace
{

using Chassis = chassis::SwerveChassis;
using device::DjiMotor;
using device::Joint;
using device::JointMechanics;

constexpr std::size_t JOINT_COUNT{Chassis::JOINT_COUNT};
constexpr JointMechanics MECHANICS{1, 1.0F, 0.0F, 3000U};
constexpr float TWO_PI{6.28318530718F};

void reset()
{
    mock::reset();
    mock::set_now_us(1000U);
}

// 整车参数（与 drive_test、vehicle_test 同一套）：模块 ±0.2 m、轮半径 0.06、单轮上限 1.75
chassis::SwerveDrive::Parameters drive_parameters()
{
    return chassis::SwerveDrive::Parameters{
        {{{0.2F, 0.2F}, {-0.2F, 0.2F}, {-0.2F, -0.2F}, {0.2F, -0.2F}}},
        0.06F,
        1.75F,
        0.02F,
        2.0F,
        8.0F,
        3.0F,
        20.0F,
        6.0F,
        0.3F,
        10000U,
    };
}

// 原有测试用纯 P 的逐关节增益；整车模式关着（0），手动模式与之前一样
Chassis::Parameters parameters()
{
    Chassis::Parameters value{};
    for (std::size_t index = 0U; index < Chassis::WHEEL_COUNT; ++index)
    {
        value.tunable.speed[index] = {0.5F, 0.0F, 0.0F, 0.0F, 2.46F}; // 纯 P，判符号与量级
        value.tunable.position[index] = {8.0F, 0.0F, 0.0F, 0.0F, 10.0F};
        value.maximum_torque_newton_meter[index] = 3.69F;
    }
    for (std::size_t index = Chassis::WHEEL_COUNT; index < JOINT_COUNT; ++index)
    {
        value.tunable.speed[index] = {0.03F, 0.0F, 0.0F, 0.0F, 1.0F};
        value.tunable.position[index] = {8.0F, 0.0F, 0.0F, 0.0F, 5.0F};
        value.maximum_torque_newton_meter[index] = 2.0F;
    }
    for (std::size_t index = 0U; index < JOINT_COUNT; ++index)
    {
        value.maximum_speed_rad_per_second[index] = 30.0F;
    }
    value.tunable.default_dt_seconds = 0.001F;
    value.tunable.drive = drive_parameters();
    value.tunable.vehicle = {0U, 0.1F, 1.0F, 30000U, 0U};
    return value;
}

// 能力里参数组请求的那一份（原来是 Tuning 块）
Chassis::Tunable tunable_of(Chassis &chassis)
{
    const param::GroupView view = chassis.parameters().view();
    Chassis::Tunable value{};
    std::memcpy(&value, view.pending, sizeof(value));
    return value;
}

// 改一份可调参数并让能力处理；返回是否被接受（原来 request_tuning 的用法）
bool apply_tunable(Chassis &chassis, const Chassis::Tunable &tunable)
{
    const std::uint32_t rejected_before = chassis.parameters().rejected_count();
    chassis.parameters().request(tunable);
    chassis.step(hal::os::now_us());
    return chassis.parameters().rejected_count() == rejected_before;
}

bool near(float actual, float expected, float tolerance = 1.0e-5F)
{
    return std::fabs(actual - expected) <= tolerance;
}

using Bytes = std::array<std::uint8_t, 8>;

Bytes feedback(std::uint16_t angle, std::int16_t rpm, std::int16_t current, std::uint8_t temperature)
{
    return Bytes{static_cast<std::uint8_t>(angle >> 8U),
                 static_cast<std::uint8_t>(angle & 0xFFU),
                 static_cast<std::uint8_t>(static_cast<std::uint16_t>(rpm) >> 8U),
                 static_cast<std::uint8_t>(static_cast<std::uint16_t>(rpm) & 0xFFU),
                 static_cast<std::uint8_t>(static_cast<std::uint16_t>(current) >> 8U),
                 static_cast<std::uint8_t>(static_cast<std::uint16_t>(current) & 0xFFU),
                 temperature,
                 0U};
}

std::int16_t slot_of(const hal::can::Frame &frame, std::size_t slot)
{
    return static_cast<std::int16_t>((frame.data[slot * 2U] << 8U) | frame.data[slot * 2U + 1U]);
}

struct SentFrames
{
    hal::can::Frame wheels{};
    hal::can::Frame steers{};
    bool has_wheels{false};
    bool has_steers{false};
};

SentFrames take_sent(mock::can::Bus &wheels, mock::can::Bus &steers)
{
    SentFrames frames{};
    hal::can::Frame frame{};
    while (wheels.pop_sent(frame))
    {
        if (frame.identifier == 0x200U)
        {
            frames.wheels = frame;
            frames.has_wheels = true;
        }
    }
    while (steers.pop_sent(frame))
    {
        if (frame.identifier == 0x1FEU)
        {
            frames.steers = frame;
            frames.has_steers = true;
        }
    }
    return frames;
}

struct Rig
{
    Rig() : driver_wheels{bus_wheels, config_wheels(joints)}, driver_steers{bus_steers, config_steers(joints)} {}

    static DjiMotor::Config config_wheels(std::array<Joint, JOINT_COUNT> &joints)
    {
        DjiMotor::Config value{};
        value.count = Chassis::WHEEL_COUNT;
        for (std::size_t index = 0U; index < Chassis::WHEEL_COUNT; ++index)
        {
            value.motors[index] = {
                &joints[index], device::dji::M3508_268_17, static_cast<std::uint8_t>(index + 1U), MECHANICS};
        }
        return value;
    }

    static DjiMotor::Config config_steers(std::array<Joint, JOINT_COUNT> &joints)
    {
        DjiMotor::Config value{};
        value.count = Chassis::STEER_COUNT;
        for (std::size_t index = 0U; index < Chassis::STEER_COUNT; ++index)
        {
            value.motors[index] = {&joints[Chassis::WHEEL_COUNT + index],
                                   device::dji::GM6020_CURRENT,
                                   static_cast<std::uint8_t>(index + 1U),
                                   MECHANICS};
        }
        return value;
    }

    [[nodiscard]] bool start()
    {
        return bus_wheels.init() && bus_steers.init() && driver_wheels.init() && driver_steers.init() &&
               chassis.init(Chassis::Config{{&joints[0], &joints[1], &joints[2], &joints[3]},
                                            {&joints[4], &joints[5], &joints[6], &joints[7]},
                                            parameters(),
                                            capture_buffer.data(),
                                            capture_buffer.size()});
    }

    void feedback_wheel(std::size_t index, std::uint16_t angle, std::int16_t rpm)
    {
        can_wheels.inject(static_cast<std::uint32_t>(0x201U + index), feedback(angle, rpm, 0, 30U));
    }

    void feedback_steer(std::size_t index, std::uint16_t angle, std::int16_t rpm)
    {
        can_steers.inject(static_cast<std::uint32_t>(0x205U + index), feedback(angle, rpm, 0, 30U));
    }

    void feedback_all()
    {
        for (std::size_t index = 0U; index < Chassis::WHEEL_COUNT; ++index)
        {
            feedback_wheel(index, 0U, 0);
        }
        for (std::size_t index = 0U; index < Chassis::STEER_COUNT; ++index)
        {
            feedback_steer(index, 0U, 0);
        }
    }

    void cycle()
    {
        bus_wheels.receive();
        bus_steers.receive();
        chassis.step(hal::os::now_us());
        bus_wheels.transmit(hal::os::now_us());
        bus_steers.transmit(hal::os::now_us());
        mock::advance_us(1000U);
    }

    void command(std::uint32_t enable,
                 const std::array<std::uint32_t, JOINT_COUNT> &modes,
                 const std::array<float, JOINT_COUNT> &targets)
    {
        Chassis::Command value{};
        value.sequence = ++sequence;
        value.enable = enable;
        value.mode = modes;
        value.target = targets;
        chassis.request_command(value);
    }

    void torque(std::uint32_t enable, float wheel_newton_meter, float steer_newton_meter)
    {
        std::array<std::uint32_t, JOINT_COUNT> modes{};
        std::array<float, JOINT_COUNT> targets{};
        modes.fill(static_cast<std::uint32_t>(Chassis::Mode::TORQUE));
        for (std::size_t index = 0U; index < Chassis::WHEEL_COUNT; ++index)
        {
            targets[index] = wheel_newton_meter;
        }
        for (std::size_t index = Chassis::WHEEL_COUNT; index < JOINT_COUNT; ++index)
        {
            targets[index] = steer_newton_meter;
        }
        command(enable, modes, targets);
    }

    mock::can::Bus can_wheels;
    mock::can::Bus can_steers;
    device::CanBus bus_wheels{can_wheels};
    device::CanBus bus_steers{can_steers};
    std::array<Joint, JOINT_COUNT> joints{};
    std::array<Chassis::CaptureSample, 16> capture_buffer{};
    DjiMotor driver_wheels;
    DjiMotor driver_steers;
    Chassis chassis;
    std::uint32_t sequence{0U};
};

void test_disabled()
{
    reset();
    Rig rig;
    assert(rig.start());
    rig.feedback_all();
    rig.cycle();
    for (std::size_t index = 0U; index < JOINT_COUNT; ++index)
    {
        assert(rig.chassis.report().axes[index].status == Chassis::AxisStatus::DISABLED);
        assert(!rig.joints[index].state().enabled);
    }
}

void test_torque_frames()
{
    reset();
    Rig rig;
    assert(rig.start());
    rig.feedback_all();
    rig.cycle();

    rig.torque(1U, 1.0F, 0.5F);
    rig.cycle();
    const Chassis::Report &report = rig.chassis.report();
    for (std::size_t index = 0U; index < JOINT_COUNT; ++index)
    {
        assert(report.axes[index].status == Chassis::AxisStatus::ACTIVE);
        assert(rig.joints[index].state().enabled);
    }
    assert(near(report.axes[0].output_newton_meter, 1.0F, 1.0e-5F));
    assert(near(report.axes[4].output_newton_meter, 0.5F, 1.0e-5F));

    const SentFrames frames = take_sent(rig.can_wheels, rig.can_steers);
    assert(frames.has_wheels && frames.has_steers);
    // M3508_268_17：1 N·m / 0.2463 = 4.060 A → 4.060 / 20 × 16384 = 3326
    assert(std::abs(static_cast<int>(slot_of(frames.wheels, 0U)) - 3326) <= 1);
    // GM6020：0.5 N·m / 0.741 = 0.675 A → 0.675 / 3 × 16384 = 3685
    assert(std::abs(static_cast<int>(slot_of(frames.steers, 0U)) - 3685) <= 1);
}

void test_slot_mapping()
{
    reset();
    Rig rig;
    assert(rig.start());
    rig.feedback_all();
    rig.cycle();

    std::array<std::uint32_t, JOINT_COUNT> modes{};
    std::array<float, JOINT_COUNT> targets{};
    modes.fill(static_cast<std::uint32_t>(Chassis::Mode::TORQUE));
    targets[3] = 0.7F; // 车轮 4（右上）
    targets[6] = 0.4F; // 舵 3（右下）
    rig.command(1U, modes, targets);
    rig.cycle();

    const SentFrames frames = take_sent(rig.can_wheels, rig.can_steers);
    assert(frames.has_wheels && frames.has_steers);
    assert(std::abs(static_cast<int>(slot_of(frames.wheels, 3U))) > 0);
    assert(slot_of(frames.wheels, 0U) == 0 && slot_of(frames.wheels, 1U) == 0 && slot_of(frames.wheels, 2U) == 0);
    assert(std::abs(static_cast<int>(slot_of(frames.steers, 2U))) > 0);
    assert(slot_of(frames.steers, 0U) == 0 && slot_of(frames.steers, 1U) == 0 && slot_of(frames.steers, 3U) == 0);

    // 反馈也按 ID 分到对应关节：车轮 4 转子 4096 → 轮侧 0.199 rad；舵 3 绝对 2048 → 1.571 rad
    rig.feedback_wheel(3U, 4096U, 0);
    rig.feedback_steer(2U, 2048U, 0);
    rig.cycle();
    assert(near(rig.chassis.report().axes[3].position_rad, TWO_PI * 0.5F / (268.0F / 17.0F), 1.0e-3F));
    assert(near(rig.chassis.report().axes[6].position_rad, TWO_PI * 0.25F, 1.0e-3F));
}

void test_speed_loop()
{
    reset();
    Rig rig;
    assert(rig.start());
    rig.feedback_all();
    rig.cycle();

    std::array<std::uint32_t, JOINT_COUNT> modes{};
    std::array<float, JOINT_COUNT> targets{};
    modes.fill(static_cast<std::uint32_t>(Chassis::Mode::TORQUE));
    modes[0] = static_cast<std::uint32_t>(Chassis::Mode::SPEED);
    targets[0] = 1.0F;
    rig.command(1U, modes, targets);
    rig.cycle();
    const float first = rig.chassis.report().axes[0].output_newton_meter;
    assert(first > 0.0F);

    // 轮侧 1 rad/s ↔ 转子 150.6 rpm：误差接近 0，纯 P 输出应回到 0 附近
    rig.feedback_wheel(0U, 0U, 151);
    rig.cycle();
    const float second = rig.chassis.report().axes[0].output_newton_meter;
    assert(second < first);
    assert(std::fabs(second) < 0.05F);
}

void test_position_loop()
{
    reset();
    Rig rig;
    assert(rig.start());
    rig.feedback_all();
    rig.cycle();

    std::array<std::uint32_t, JOINT_COUNT> modes{};
    std::array<float, JOINT_COUNT> targets{};
    modes.fill(static_cast<std::uint32_t>(Chassis::Mode::TORQUE));
    modes[4] = static_cast<std::uint32_t>(Chassis::Mode::POSITION);
    targets[4] = 0.5F;
    rig.command(1U, modes, targets);
    rig.cycle();
    assert(rig.chassis.report().axes[4].output_newton_meter > 0.0F);

    // 舵 1 绝对角 0.5 rad ↔ 652 计数：到位后输出回到 0 附近
    rig.feedback_steer(0U, 652U, 0);
    rig.cycle();
    assert(std::fabs(rig.chassis.report().axes[4].output_newton_meter) < 0.02F);
}

void test_limit()
{
    reset();
    Rig rig;
    assert(rig.start());
    rig.feedback_all();
    rig.cycle();

    rig.torque(1U, 10.0F, 5.0F);
    rig.cycle();
    assert(near(rig.chassis.report().axes[0].output_newton_meter, 3.69F, 1.0e-5F));
    assert(near(rig.chassis.report().axes[4].output_newton_meter, 2.0F, 1.0e-5F));

    const SentFrames frames = take_sent(rig.can_wheels, rig.can_steers);
    assert(frames.has_wheels && frames.has_steers);
    assert(slot_of(frames.wheels, 0U) > 0 && slot_of(frames.wheels, 0U) < 16384);
    assert(slot_of(frames.steers, 0U) > 0 && slot_of(frames.steers, 0U) < 16384);
}

void test_invalid_command()
{
    reset();
    Rig rig;
    assert(rig.start());
    rig.feedback_all();
    rig.cycle();

    std::array<std::uint32_t, JOINT_COUNT> modes{};
    std::array<float, JOINT_COUNT> targets{};
    modes.fill(static_cast<std::uint32_t>(Chassis::Mode::TORQUE));
    targets[2] = std::numeric_limits<float>::quiet_NaN();
    rig.command(1U, modes, targets);
    rig.cycle();
    assert(rig.chassis.report().rejected_count == 1U);
    assert(rig.chassis.report().axes[0].status == Chassis::AxisStatus::DISABLED);
    for (std::size_t index = 0U; index < JOINT_COUNT; ++index)
    {
        assert(!rig.joints[index].state().enabled);
    }
}

void test_feedback_invalid()
{
    reset();
    Rig rig;
    assert(rig.start());
    rig.torque(1U, 1.0F, 0.5F);
    rig.cycle();
    // 要动的关节反馈无效：手动指令当场作废，调试器那份的 enable 也清掉
    assert(rig.chassis.report().manual_revoked_count == 1U);
    assert(rig.chassis.command().enable == 0U);
    assert(rig.chassis.report().phase != Chassis::Phase::MANUAL);
    for (std::size_t index = 0U; index < JOINT_COUNT; ++index)
    {
        assert(rig.chassis.report().axes[index].output_newton_meter == 0.0F);
        assert(!rig.joints[index].state().enabled);
    }
}

void test_tuning()
{
    reset();
    Rig rig;
    assert(rig.start());

    Chassis::Tunable value = tunable_of(rig.chassis);
    value.speed[0].kp = 0.25F;
    assert(apply_tunable(rig.chassis, value));
    assert(rig.chassis.parameters().applied_sequence() == rig.chassis.parameters().sequence());
    assert(rig.chassis.parameters().rejected_count() == 0U);

    value.speed[4].kp = -1.0F;
    assert(!apply_tunable(rig.chassis, value));
    assert(rig.chassis.parameters().applied_sequence() == rig.chassis.parameters().sequence());
    assert(rig.chassis.parameters().rejected_count() == 1U);
}

void test_per_joint_gains()
{
    reset();
    Rig rig;
    assert(rig.start());
    rig.feedback_all();
    rig.cycle();

    std::array<std::uint32_t, JOINT_COUNT> modes{};
    std::array<float, JOINT_COUNT> targets{};
    modes.fill(static_cast<std::uint32_t>(Chassis::Mode::SPEED));
    targets[0] = 1.0F; // 车轮 kp 0.5
    targets[4] = 1.0F; // 舵 kp 0.03
    rig.command(1U, modes, targets);
    rig.cycle();
    // 同样的误差，车轮的输出应是舵的约 0.5 / 0.03 ≈ 16.7 倍
    const float wheel = rig.chassis.report().axes[0].output_newton_meter;
    const float steer = rig.chassis.report().axes[4].output_newton_meter;
    assert(wheel > 0.0F && steer > 0.0F);
    assert(near(wheel / steer, 0.5F / 0.03F, 0.5F));
}

void test_torque_limit()
{
    reset();
    Rig rig;
    assert(rig.start());
    rig.feedback_all();
    rig.cycle();

    assert(rig.chassis.request_limit(0.5F));
    rig.torque(1U, 1.0F, 1.0F);
    rig.cycle();
    assert(near(rig.chassis.report().axes[0].output_newton_meter, 0.5F));
    assert(near(rig.chassis.report().axes[4].output_newton_meter, 0.5F));
    assert(near(rig.chassis.report().torque_limit_newton_meter, 0.5F));

    const SentFrames frames = take_sent(rig.can_wheels, rig.can_steers);
    assert(frames.has_wheels && frames.has_steers);
    // 0.5 N·m 轮：0.5 / 0.2463 = 2.03 A → 2.03 / 20 × 16384 = 1663
    assert(std::abs(static_cast<int>(slot_of(frames.wheels, 0U)) - 1663) <= 1);
}

void test_limit_invalid()
{
    reset();
    Rig rig;
    assert(rig.start());
    assert(!rig.chassis.request_limit(0.0F));
    assert(!rig.chassis.request_limit(std::numeric_limits<float>::quiet_NaN()));
    assert(rig.chassis.limit().rejected_count == 2U);

    rig.feedback_all();
    rig.cycle();
    rig.torque(1U, 1.0F, 1.0F);
    rig.cycle();
    // 无效限幅整块拒绝，内部仍是默认的 1e6：1 N·m 不被钳
    assert(near(rig.chassis.report().axes[0].output_newton_meter, 1.0F));
    assert(near(rig.chassis.report().torque_limit_newton_meter, 1.0e6F));
}

void test_antiwindup()
{
    reset();
    Rig rig;
    assert(rig.start());
    rig.feedback_all();
    rig.cycle();

    Chassis::Tunable tuned = tunable_of(rig.chassis);
    tuned.speed[0].ki = 2.5F;
    tuned.speed[0].integral_limit = 0.3F;
    assert(apply_tunable(rig.chassis, tuned));
    assert(rig.chassis.request_limit(0.05F));

    std::array<std::uint32_t, JOINT_COUNT> modes{};
    std::array<float, JOINT_COUNT> targets{};
    modes.fill(static_cast<std::uint32_t>(Chassis::Mode::TORQUE));
    modes[0] = static_cast<std::uint32_t>(Chassis::Mode::SPEED);
    targets[0] = 1.0F;
    rig.command(1U, modes, targets);

    for (int cycle = 0; cycle < 200; ++cycle)
    {
        // 全部保持在线：驱动约 100 ms 没有反馈就判离线，有关节新掉线时手动指令作废
        rig.feedback_all();
        rig.cycle();
    }
    assert(near(rig.chassis.report().axes[0].output_newton_meter, 0.05F, 1.0e-4F));

    // 放开限幅：积分被回退过，输出应回到 kp × 误差 ≈ 0.5，而不是积分饱和后的 0.8
    assert(rig.chassis.request_limit(10.0F));
    rig.feedback_all();
    rig.cycle();
    const float released = rig.chassis.report().axes[0].output_newton_meter;
    assert(released > 0.45F && released < 0.55F);
}

void test_capture()
{
    reset();
    Rig rig;
    assert(rig.start());
    rig.feedback_all();
    rig.cycle();

    std::array<std::uint32_t, JOINT_COUNT> modes{};
    std::array<float, JOINT_COUNT> targets{};
    modes.fill(static_cast<std::uint32_t>(Chassis::Mode::TORQUE));
    modes[0] = static_cast<std::uint32_t>(Chassis::Mode::SPEED);
    targets[0] = 5.0F;
    rig.command(1U, modes, targets);

    // 请求的那一拍就录第一条，每 2 拍一条
    rig.chassis.capture().request(10U, 2U);
    rig.cycle();
    const float first_output = rig.chassis.report().axes[0].output_newton_meter;
    for (int cycle = 0; cycle < 24; ++cycle)
    {
        rig.cycle();
    }

    const record::Control &capture = rig.chassis.capture().control();
    assert(capture.count == 10U && capture.target == 10U && capture.every == 2U && capture.sequence == 1U);
    for (std::size_t index = 0U; index < capture.count; ++index)
    {
        assert(rig.capture_buffer[index].phase == static_cast<std::uint32_t>(Chassis::Phase::MANUAL));
        if (index > 0U)
        {
            assert(rig.capture_buffer[index].time_us - rig.capture_buffer[index - 1U].time_us == 2U * 1000U);
        }
    }
    assert(near(rig.capture_buffer[0].target[0], 5.0F));
    assert(near(rig.capture_buffer[0].output[0], first_output));

    // 容量钳位、decimation 0 按 1
    rig.chassis.capture().request(100U, 0U);
    rig.cycle();
    assert(capture.target == 16U && capture.every == 1U && capture.count == 1U && capture.sequence == 2U);

    // 录到一半再请求：从头开始
    for (int cycle = 0; cycle < 5; ++cycle)
    {
        rig.cycle();
    }
    assert(capture.count == 6U);
    rig.chassis.capture().request(4U, 1U);
    rig.cycle();
    assert(capture.sequence == 3U && capture.count == 1U && capture.target == 4U);

    // 没有存储：请求无效
    Chassis bare;
    assert(bare.init(Chassis::Config{{&rig.joints[0], &rig.joints[1], &rig.joints[2], &rig.joints[3]},
                                     {&rig.joints[4], &rig.joints[5], &rig.joints[6], &rig.joints[7]},
                                     parameters()}));
    bare.capture().request(10U, 1U);
    assert(bare.capture().control().sequence == 0U && bare.capture().control().request == 0U);
}

void test_disable()
{
    reset();
    Rig rig;
    assert(rig.start());
    rig.feedback_all();
    rig.cycle();

    rig.torque(1U, 1.0F, 0.5F);
    rig.cycle();
    assert(rig.joints[0].state().enabled && rig.joints[4].state().enabled);

    rig.torque(0U, 1.0F, 0.5F);
    rig.cycle();
    for (std::size_t index = 0U; index < JOINT_COUNT; ++index)
    {
        assert(!rig.joints[index].state().enabled);
        assert(rig.chassis.report().axes[index].status == Chassis::AxisStatus::DISABLED);
        assert(rig.chassis.report().axes[index].output_newton_meter == 0.0F);
    }
}

} // namespace

int main()
{
    test_disabled();
    test_torque_frames();
    test_slot_mapping();
    test_speed_loop();
    test_position_loop();
    test_limit();
    test_invalid_command();
    test_feedback_invalid();
    test_tuning();
    test_per_joint_gains();
    test_torque_limit();
    test_limit_invalid();
    test_antiwindup();
    test_disable();
    test_capture();
    return 0;
}
