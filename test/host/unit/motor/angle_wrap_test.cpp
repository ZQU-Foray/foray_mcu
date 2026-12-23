// 多圈累计：相邻两帧转子角差按不超过半圈解释（DjiMotor::accept_feedback，经 CanBus 收帧）。
#include "driver/can_bus/can_bus.hpp"
#include "driver/motor/dji/dji_models.hpp"
#include "driver/motor/dji/dji_motor.hpp"
#include "driver/motor/joint.hpp"
#include "mock_hal.hpp"
#include "mock_os.hpp"

#include <array>
#include <cassert>
#include <cstdint>
#include <initializer_list>

namespace
{

void check(std::initializer_list<std::uint16_t> angles, std::int64_t expected)
{
    mock::can::Bus can; // 每次一条新的替身总线
    device::CanBus bus{can};
    device::Joint joint;
    device::DjiMotor::Config config{};
    config.count = 1U;
    config.motors[0] = device::DjiMotor::Motor{&joint, device::dji::M2006, 1U, device::JointMechanics{}};
    device::DjiMotor motor{bus, config};
    assert(bus.init() && motor.init());
    for (const auto angle : angles)
    {
        const std::array<std::uint8_t, 8> data{
            static_cast<std::uint8_t>(angle >> 8), static_cast<std::uint8_t>(angle), 0, 0, 0, 0, 0, 0};
        assert(can.inject(0x201, data));
        bus.receive();
    }
    device::DjiMotor::Snapshot state{};
    assert(motor.get_snapshot(0U, state));
    assert(state.total_angle_counts == expected);
}

// 同一方向一直转（M3508 满速约 29 分钟）：累计超过 int32 也照常累加，位置不翻号
void check_long_run()
{
    mock::can::Bus can;
    device::CanBus bus{can};
    device::Joint joint;
    device::DjiMotor::Config config{};
    config.count = 1U;
    config.motors[0] = device::DjiMotor::Motor{&joint, device::dji::M3508, 1U, device::JointMechanics{}};
    device::DjiMotor motor{bus, config};
    assert(bus.init() && motor.init());
    constexpr std::uint32_t STEP{4095U}; // 每帧前进不到半圈
    constexpr std::uint32_t FRAMES{524500U};
    std::uint32_t angle = 0U;
    for (std::uint32_t frame = 0U; frame < FRAMES; ++frame)
    {
        const std::array<std::uint8_t, 8> data{
            static_cast<std::uint8_t>(angle >> 8U), static_cast<std::uint8_t>(angle), 0, 0, 0, 0, 0, 0};
        assert(can.inject(0x201, data));
        bus.receive();
        angle = (angle + STEP) % 8192U;
    }
    device::DjiMotor::Snapshot state{};
    assert(motor.get_snapshot(0U, state));
    const std::int64_t expected = static_cast<std::int64_t>(STEP) * (FRAMES - 1U);
    assert(expected > INT32_MAX);
    assert(state.total_angle_counts == expected);
    assert(joint.state().position_rad > 0.0F);
}

} // namespace

int main()
{
    mock::reset();
    check({4096}, 0);
    check({4096, 8191, 15}, 4111);
    check({15, 8191, 4096}, -4111);
    check({8191, 0}, 1);
    check({0, 8191}, -1);
    check({0, 2048, 4096, 6144, 0, 2048, 4096, 6144, 0}, 16384);
    check({0, 6144, 4096, 2048, 0, 6144, 4096, 2048, 0}, -16384);
    check({0, 4096}, 4096);
    check({4096, 0}, -4096);
    check({0, 4095}, 4095);
    check({0, 4097}, -4095);
    check_long_run();
    return 0;
}
