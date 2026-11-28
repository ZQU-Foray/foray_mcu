// motor_bench：M3508 + GM6020 经 DjiMotor 与 mock CAN；台架的力矩/转速/位置闭环只经关节 Joint。
#include "driver/can_bus/can_bus.hpp"
#include "driver/motor/dji/dji_models.hpp"
#include "driver/motor/dji/dji_motor.hpp"
#include "driver/motor/joint.hpp"
#include "mock_hal.hpp"
#include "mock_os.hpp"
#include "motor_bench/motor_bench.hpp"

#include <array>
#include <cassert>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>

namespace
{

using device::DjiMotor;
using device::Joint;
using device::JointMechanics;
using motor_bench::MotorBench;
using Bytes = std::array<std::uint8_t, 8>;

constexpr std::uint8_t BUS_M3508{0U};
constexpr std::uint8_t BUS_GM6020{1U};
constexpr std::size_t AXIS_COUNT{MotorBench::AXIS_COUNT};
constexpr JointMechanics MECHANICS{1, 1.0F, 0.0F, 3000U};

void reset()
{
    mock::reset();
    mock::can::reset();
    mock::set_now_us(1000U);
}

MotorBench::Parameters parameters()
{
    MotorBench::Parameters value{};
    value.speed[0] = {0.5F, 0.0F, 0.0F, 1.0F, 2.0F}; // 纯 P，判符号与量级
    value.speed[1] = {0.5F, 0.0F, 0.0F, 1.0F, 2.0F};
    value.position[0] = {8.0F, 0.0F, 0.0F, 0.0F, 10.0F}; // 纯 P；D 在台架上再开
    value.position[1] = {8.0F, 0.0F, 0.0F, 0.0F, 10.0F};
    value.maximum_torque_newton_meter[0] = 2.0F;
    value.maximum_torque_newton_meter[1] = 2.0F;
    value.maximum_speed_rad_per_second[0] = 30.0F;
    value.maximum_speed_rad_per_second[1] = 30.0F;
    value.default_dt_seconds = 0.001F;
    return value;
}

bool near(float actual, float expected, float tolerance)
{
    return std::fabs(actual - expected) <= tolerance;
}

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

std::int16_t slot_of(const hal::Can::Frame &frame, std::size_t slot)
{
    return static_cast<std::int16_t>((frame.data[slot * 2U] << 8U) | frame.data[slot * 2U + 1U]);
}

struct SentFrames
{
    hal::Can::Frame m3508{};
    hal::Can::Frame gm6020{};
    bool has_m3508{false};
    bool has_gm6020{false};
};

SentFrames take_sent()
{
    SentFrames frames{};
    hal::Can::Frame frame{};
    while (mock::can::pop_sent(BUS_M3508, frame))
    {
        if (frame.identifier == 0x200U)
        {
            frames.m3508 = frame;
            frames.has_m3508 = true;
        }
    }
    while (mock::can::pop_sent(BUS_GM6020, frame))
    {
        if (frame.identifier == 0x1FEU)
        {
            frames.gm6020 = frame;
            frames.has_gm6020 = true;
        }
    }
    return frames;
}

struct Rig
{
    Rig() : driver_m3508{bus_m3508, config_m3508(joints)}, driver_gm6020{bus_gm6020, config_gm6020(joints)} {}

    static DjiMotor::Config config_m3508(std::array<Joint, AXIS_COUNT> &joints)
    {
        DjiMotor::Config value{};
        value.count = 1U;
        value.motors[0] = {&joints[0], device::dji::M3508, 1U, MECHANICS};
        return value;
    }

    static DjiMotor::Config config_gm6020(std::array<Joint, AXIS_COUNT> &joints)
    {
        DjiMotor::Config value{};
        value.count = 1U;
        value.motors[0] = {&joints[1], device::dji::GM6020_CURRENT, 1U, MECHANICS};
        return value;
    }

    [[nodiscard]] bool start()
    {
        return bus_m3508.init() && bus_gm6020.init() && driver_m3508.init() && driver_gm6020.init() &&
               bench.init(MotorBench::Config{{&joints[0], &joints[1]}, parameters(), capture.data(), capture.size()});
    }

    void feedback_m3508(std::uint16_t angle, std::int16_t rpm)
    {
        mock::can::inject(BUS_M3508, 0x201U, feedback(angle, rpm, 0, 30U));
    }

    void feedback_gm6020(std::uint16_t angle, std::int16_t rpm)
    {
        mock::can::inject(BUS_GM6020, 0x205U, feedback(angle, rpm, 0, 30U));
    }

    void cycle()
    {
        bus_m3508.receive();
        bus_gm6020.receive();
        bench.step(hal::os::now_us());
        bus_m3508.transmit(hal::os::now_us());
        bus_gm6020.transmit(hal::os::now_us());
        mock::advance_us(1000U);
    }

    void command(std::uint32_t enable, MotorBench::Mode mode0, float target0, MotorBench::Mode mode1, float target1)
    {
        MotorBench::Command value{};
        value.sequence = ++sequence;
        value.enable = enable;
        value.mode = {static_cast<std::uint32_t>(mode0), static_cast<std::uint32_t>(mode1)};
        value.target = {target0, target1};
        bench.request_command(value);
    }

    device::CanBus bus_m3508{hal::Can{BUS_M3508}};
    device::CanBus bus_gm6020{hal::Can{BUS_GM6020}};
    std::array<Joint, AXIS_COUNT> joints{};
    DjiMotor driver_m3508;
    DjiMotor driver_gm6020;
    MotorBench bench;
    std::array<MotorBench::CaptureSample, 8U> capture{};
    std::uint32_t sequence{0U};
};

void test_disabled()
{
    reset();
    Rig rig;
    assert(rig.start());
    rig.feedback_m3508(0U, 0);
    rig.feedback_gm6020(0U, 0);
    rig.cycle();
    assert(rig.bench.report().axes[0].status == MotorBench::AxisStatus::DISABLED);
    assert(rig.bench.report().axes[1].status == MotorBench::AxisStatus::DISABLED);
    assert(!rig.joints[0].state().enabled && !rig.joints[1].state().enabled);
}

void test_torque()
{
    reset();
    Rig rig;
    assert(rig.start());
    rig.feedback_m3508(0U, 0);
    rig.feedback_gm6020(0U, 0);
    rig.cycle();

    rig.command(1U, MotorBench::Mode::TORQUE, 1.0F, MotorBench::Mode::TORQUE, 0.5F);
    rig.cycle();
    const MotorBench::Report &report = rig.bench.report();
    assert(report.axes[0].status == MotorBench::AxisStatus::ACTIVE);
    assert(report.axes[1].status == MotorBench::AxisStatus::ACTIVE);
    assert(rig.joints[0].state().enabled && rig.joints[1].state().enabled);
    assert(near(report.axes[0].output_newton_meter, 1.0F, 1.0e-5F));
    assert(near(report.axes[1].output_newton_meter, 0.5F, 1.0e-5F));

    const SentFrames frames = take_sent();
    assert(frames.has_m3508 && frames.has_gm6020);
    // M3508：1 N·m / 0.3 = 3.333 A → 3.333 / 20 × 16384 = 2730
    assert(std::abs(static_cast<int>(slot_of(frames.m3508, 0U)) - 2730) <= 1);
    // GM6020：0.5 N·m / 0.741 = 0.675 A → 0.675 / 3 × 16384 = 3685
    assert(std::abs(static_cast<int>(slot_of(frames.gm6020, 0U)) - 3685) <= 1);
}

void test_speed()
{
    reset();
    Rig rig;
    assert(rig.start());
    rig.feedback_m3508(0U, 0);
    rig.feedback_gm6020(0U, 0);
    rig.cycle();

    rig.command(1U, MotorBench::Mode::SPEED, 1.0F, MotorBench::Mode::TORQUE, 0.0F);
    rig.cycle();
    const float first = rig.bench.report().axes[0].output_newton_meter;
    assert(first > 0.0F);

    // 转子 183 rpm ≈ 输出轴 1 rad/s：误差小了，输出也应小
    rig.feedback_m3508(0U, 183);
    rig.cycle();
    const float second = rig.bench.report().axes[0].output_newton_meter;
    assert(second < first);
    assert(std::fabs(second) < 0.1F);
}

void test_position()
{
    reset();
    Rig rig;
    assert(rig.start());
    rig.feedback_m3508(0U, 0);
    rig.feedback_gm6020(0U, 0);
    rig.cycle();

    rig.command(1U, MotorBench::Mode::POSITION, 0.1F, MotorBench::Mode::TORQUE, 0.0F);
    rig.cycle();
    assert(rig.bench.report().axes[0].output_newton_meter > 0.0F);

    // 2505 个转子计数 ≈ 输出轴 0.1 rad：到位后输出回到 0 附近
    rig.feedback_m3508(2505U, 0);
    rig.cycle();
    assert(std::fabs(rig.bench.report().axes[0].output_newton_meter) < 0.05F);
}

void test_invalid_command()
{
    reset();
    Rig rig;
    assert(rig.start());
    rig.feedback_m3508(0U, 0);
    rig.feedback_gm6020(0U, 0);
    rig.cycle();

    rig.command(1U, MotorBench::Mode::TORQUE, std::numeric_limits<float>::quiet_NaN(), MotorBench::Mode::TORQUE, 0.0F);
    rig.cycle();
    assert(rig.bench.report().rejected_count == 1U);
    assert(!rig.joints[0].state().enabled && !rig.joints[1].state().enabled);
    assert(rig.bench.report().axes[0].status == MotorBench::AxisStatus::DISABLED);
}

void test_feedback_invalid()
{
    reset();
    Rig rig;
    assert(rig.start());
    rig.command(1U, MotorBench::Mode::TORQUE, 1.0F, MotorBench::Mode::TORQUE, 0.5F);
    rig.cycle();
    assert(rig.bench.report().axes[0].status == MotorBench::AxisStatus::FEEDBACK_INVALID);
    assert(rig.bench.report().axes[1].status == MotorBench::AxisStatus::FEEDBACK_INVALID);
    assert(rig.bench.report().axes[0].output_newton_meter == 0.0F);
    assert(!rig.joints[0].state().enabled);
}

void test_tuning()
{
    reset();
    Rig rig;
    assert(rig.start());

    MotorBench::Parameters value = parameters();
    value.speed[0].kp = 0.25F;
    assert(rig.bench.request_tuning(value));
    assert(rig.bench.tuning().applied_sequence == rig.bench.tuning().sequence);
    assert(rig.bench.tuning().rejected_count == 0U);

    value.speed[0].kp = -1.0F;
    assert(!rig.bench.request_tuning(value));
    assert(rig.bench.tuning().applied_sequence == rig.bench.tuning().sequence);
    assert(rig.bench.tuning().rejected_count == 1U);
}

void test_disable()
{
    reset();
    Rig rig;
    assert(rig.start());
    rig.feedback_m3508(0U, 0);
    rig.feedback_gm6020(0U, 0);
    rig.cycle();

    rig.command(1U, MotorBench::Mode::TORQUE, 1.0F, MotorBench::Mode::TORQUE, 0.5F);
    rig.cycle();
    assert(rig.joints[0].state().enabled);

    rig.command(0U, MotorBench::Mode::TORQUE, 1.0F, MotorBench::Mode::TORQUE, 0.5F);
    rig.cycle();
    assert(!rig.joints[0].state().enabled && !rig.joints[1].state().enabled);
    assert(rig.bench.report().axes[0].status == MotorBench::AxisStatus::DISABLED);
    assert(rig.bench.report().axes[0].output_newton_meter == 0.0F);
}

void test_capture()
{
    reset();
    Rig rig;
    assert(rig.start());
    rig.feedback_m3508(0U, 0);
    rig.feedback_gm6020(0U, 60); // 1 rpm = 0.1047 rad/s → 6.283 rad/s
    rig.cycle();
    rig.command(1U, MotorBench::Mode::TORQUE, 0.0F, MotorBench::Mode::SPEED, 2.0F);
    rig.cycle();

    // 轴 1、1 kHz 录 5 条
    rig.bench.capture().axis = 1U;
    rig.bench.capture().stride = 1U;
    rig.bench.request_capture(5U);
    for (int cycle = 0; cycle < 8; ++cycle)
    {
        rig.cycle();
    }
    assert(rig.bench.capture().sequence == 1U);
    assert(rig.bench.capture().count == 5U && rig.bench.capture().target == 5U);
    assert(rig.bench.capture().stats.count == 5U);
    assert(near(rig.bench.capture().stats.velocity_mean, 6.2832F, 1e-3F));
    assert(near(rig.bench.capture().stats.velocity_std, 0.0F, 1e-3F));
    for (std::uint32_t index = 0U; index < 5U; ++index)
    {
        const MotorBench::CaptureSample &sample = rig.capture[index];
        assert(sample.mode == 1U && near(sample.target, 2.0F, 1e-5F) && sample.temperature_celsius == 30.0F);
    }
    assert(rig.capture[1].time_us - rig.capture[0].time_us == 1000U); // 一拍 1 ms

    // 超过容量时钳到 8 条；stride 2 时间隔 2 ms
    rig.bench.capture().stride = 2U;
    rig.bench.request_capture(100U);
    for (int cycle = 0; cycle < 20; ++cycle)
    {
        rig.cycle();
    }
    assert(rig.bench.capture().sequence == 2U);
    assert(rig.bench.capture().count == 8U && rig.bench.capture().target == 8U);
    assert(rig.capture[1].time_us - rig.capture[0].time_us == 2000U);
}

} // namespace

int main()
{
    test_disabled();
    test_torque();
    test_speed();
    test_position();
    test_invalid_command();
    test_feedback_invalid();
    test_tuning();
    test_disable();
    test_capture();
    return 0;
}
