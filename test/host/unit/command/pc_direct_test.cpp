// PC_DIRECT（调试）的集成场景：没有发布任何 remote.input，仲裁也能在 100 ms 后放开安全门，
// 关节随即可使能。关节由测试经 JointLink 扮演驱动；安全门、仲裁都是真的。
#include "actuator/safety_gate.hpp"
#include "command/arbiter.hpp"
#include "driver/motor/joint.hpp"
#include "mock_os.hpp"
#include "topics/operator_input.hpp"

#include <array>
#include <cassert>
#include <cstdint>

namespace
{

using actuator::SafetyGate;
using command::Arbiter;
using device::Joint;
using device::JointLink;

constexpr hal::os::Microseconds STEP{1000U};
constexpr hal::os::Microseconds STOP_TIMEOUT{50000U};

command::Parameters parameters()
{
    command::Parameters parameters{};
    parameters.functions = {
        command::Bindings{command::on_switch(command::Source::REMOTE, 0U, topics::SwitchPosition::UP),
                          command::unbound()},
        command::Bindings{command::on_switch(command::Source::REMOTE, 1U, topics::SwitchPosition::UP),
                          command::unbound()},
        command::Bindings{command::on_switch(command::Source::REMOTE, 2U, topics::SwitchPosition::DOWN),
                          command::unbound()},
    };
    parameters.manual = command::ManualAim{topics::STICK_RIGHT_X, topics::STICK_RIGHT_Y, 3.0F, 2.0F, 6.0F};
    parameters.chassis = command::ChassisDrive{topics::STICK_LEFT_Y, topics::STICK_LEFT_X, 1.5F, -1.5F, 1.5F, 4.0F};
    parameters.engage_range_rad = 0.0F;
    parameters.input_timeout_us = 50000U;
    parameters.target_timeout_us = 20000U;
    parameters.input_policy = command::InputPolicy::PC_DIRECT;
    return parameters;
}

} // namespace

int main()
{
    mock::reset();
    mock::set_now_us(1000U);

    std::array<Joint, 2> joints{};
    for (Joint &joint : joints)
    {
        JointLink::Binding binding{};
        binding.modes = JointLink::TORQUE_ONLY;
        binding.motor_maximum_torque_newton_meter = 1.0F;
        assert(JointLink::bind(joint, binding));
        JointLink::set_available(joint, true);
    }
    const std::array<Joint *, 2> group{&joints[0], &joints[1]};

    SafetyGate gate;
    assert(gate.init(SafetyGate::Config{group.data(), group.size(), {STOP_TIMEOUT}}));
    assert(gate.report().state == SafetyGate::State::LOCKED);
    assert(!joints[0].available());

    Arbiter arbiter;
    assert(arbiter.init(parameters()));

    // 没有发布任何 remote.input：仲裁照样在 100 ms 后发"不急停"，安全门放开
    bool released = false;
    for (int step = 0; step < 300; ++step)
    {
        const hal::os::Microseconds now = hal::os::now_us();
        arbiter.step(now);
        gate.step(now);
        if (gate.report().state == SafetyGate::State::RELEASED)
        {
            released = true;
            break;
        }
        mock::advance_us(STEP);
    }
    assert(released);
    assert(arbiter.report().run && arbiter.report().input_bypassed && arbiter.report().input_connected);
    assert(!joints[0].inhibited() && joints[0].available() && joints[0].enable());
    assert(!joints[1].inhibited() && joints[1].enable());
    return 0;
}
