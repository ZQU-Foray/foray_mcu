#ifndef TEST_HOST_UNIT_GIMBAL_EXCITATION_SCENARIO_HPP
#define TEST_HOST_UNIT_GIMBAL_EXCITATION_SCENARIO_HPP

// 两种多关节云台共用的单关节激励场景：松开、力矩脉冲、摆动、录制与各种停下的条件。
// 被控对象是互不耦合的关节（惯量 + 库仑摩擦），重力按云台自己的前馈抵消。
#include "driver/motor/joint.hpp"
#include "mock_os.hpp"
#include "topics/command.hpp"
#include "topics/gimbal.hpp"
#include "topics/imu.hpp"

#include <array>
#include <cassert>
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace gimbal_test
{

template <typename GimbalType>
class ExcitationRig final
{
  public:
    static constexpr std::size_t JOINTS{GimbalType::JOINT_COUNT};
    static constexpr float INERTIA{0.02F};
    static constexpr float FRICTION{0.05F};
    static constexpr std::size_t CAPACITY{1500U};
    using Capture = typename GimbalType::CaptureSample;

    ExcitationRig(topic::Publisher<topics::imu::Attitude> &attitude,
                  topic::Publisher<topics::command::Chassis> &chassis)
        : attitude_{attitude}, chassis_{chassis}
    {
    }

    bool init(const typename GimbalType::Parameters &parameters)
    {
        mock::reset();
        mock::set_now_us(1000U);
        std::array<device::Joint *, JOINTS> pointers{};
        for (std::size_t joint = 0U; joint < JOINTS; ++joint)
        {
            device::JointLink::Binding binding{};
            binding.modes = device::JointLink::TORQUE_ONLY;
            binding.motor_maximum_torque_newton_meter = 20.0F;
            binding.position_absolute = true;
            if (!device::JointLink::bind(joints_[joint], binding))
            {
                return false;
            }
            pointers[joint] = &joints_[joint];
        }
        return gimbal.init(typename GimbalType::Config{pointers, parameters, samples.data(), samples.size()});
    }

    void run(int ticks)
    {
        for (int tick = 0; tick < ticks; ++tick)
        {
            const hal::os::Microseconds now = hal::os::now_us();
            for (std::size_t joint = 0U; joint < JOINTS; ++joint)
            {
                device::Joint &j = joints_[joint];
                device::JointLink::set_available(j, available);
                device::JointLink::set_status(j, true, device::JointLink::enable_requested(j), false, 0U);
                device::JointLink::publish(j, device::MotorFeedback{angle[joint], rate[joint], 0.0F, 0.0F, now});
            }
            topics::imu::Attitude attitude{};
            // 板载 IMU 与大 yaw 固连，底盘不动
            attitude.quaternion = {std::cos(0.5F * angle[0]), 0.0F, 0.0F, std::sin(0.5F * angle[0])};
            attitude.gyro_rad_per_sec = {0.0F, 0.0F, rate[0]};
            attitude.timestamp_us = now;
            attitude.state = topics::imu::State::READY;
            attitude.valid = true;
            attitude_.publish(attitude);
            topics::command::Chassis chassis{};
            chassis.mode = chassis_mode;
            chassis.timestamp_us = now;
            chassis_.publish(chassis);
            gimbal.step(now);
            (void)state_.update(state);
            for (std::size_t joint = 0U; joint < JOINTS; ++joint)
            {
                torque[joint] = device::JointLink::command(joints_[joint], now).torque_newton_meter;
                const float net = torque[joint] - gimbal.report().gravity_newton_meter[joint] -
                                  FRICTION * std::tanh(rate[joint] / 0.05F);
                rate[joint] += net / INERTIA * 0.001F;
                angle[joint] += rate[joint] * 0.001F;
            }
            mock::advance_us(1000U);
        }
    }

    [[nodiscard]] gimbal::JointExcitation::Result result()
    {
        return gimbal.excitation().report().result;
    }

    [[nodiscard]] bool running() const
    {
        return gimbal.report().mode == GimbalType::Mode::RUNNING;
    }

    GimbalType gimbal{};
    std::array<Capture, CAPACITY> samples{};
    std::array<float, JOINTS> angle{};
    std::array<float, JOINTS> rate{};
    std::array<float, JOINTS> torque{};
    topics::gimbal::State state{};
    topics::command::ChassisMode chassis_mode{topics::command::ChassisMode::DISABLED};
    bool available{true};

  private:
    topic::Publisher<topics::imu::Attitude> &attitude_;
    topic::Publisher<topics::command::Chassis> &chassis_;
    topic::Subscriber<topics::gimbal::State> state_{topics::gimbal::state};
    std::array<device::Joint, JOINTS> joints_{};
};

// swing 是摆动的关节：要能在初始姿态下摆、行程含 [起点 − 0.3, 起点]、不含起点 + 1.5（步兵收起时 pitch 不许摆，用小 yaw）
template <typename GimbalType>
int run_excitation(topic::Publisher<topics::imu::Attitude> &attitude,
                   topic::Publisher<topics::command::Chassis> &chassis,
                   const typename GimbalType::Parameters &parameters,
                   std::size_t swing_joint,
                   bool stowed_lock = false)
{
    using Rig = ExcitationRig<GimbalType>;
    using Excitation = gimbal::JointExcitation;
    using Result = Excitation::Result;
    static Rig rig{attitude, chassis};
    assert(rig.init(parameters));
    Excitation &excitation = rig.gimbal.excitation();

    Excitation::Command swing{};
    swing.joint = static_cast<std::uint32_t>(swing_joint);
    swing.waveform = static_cast<std::uint32_t>(Excitation::Waveform::POSITION_SWING);
    swing.amplitude = -0.3F;
    swing.period_s = 0.5F;
    swing.cycles = 2U;
    swing.abort_rate = 6.0F;
    swing.abort_travel = 0.5F;
    Excitation::Command pulse{};
    pulse.limp = 1U;
    pulse.joint = 1U;
    pulse.waveform = static_cast<std::uint32_t>(Excitation::Waveform::TORQUE_PULSE);
    pulse.amplitude = 0.3F;
    pulse.period_s = 0.05F;
    pulse.abort_rate = 6.0F;
    pulse.abort_travel = 0.5F;

    // ---- 没在出力时发来的指令当场拒绝，使能以后也不会补做 ----
    rig.available = false;
    rig.run(3);
    excitation.request(swing);
    rig.run(1);
    assert(rig.result() == Result::NOT_RUNNING && !rig.state.chassis_inhibited);
    Excitation::Command limp{};
    limp.limp = 1U;
    excitation.request(limp);
    rig.available = true;
    rig.run(5);

    // ---- 松开：照常使能但全部 0 力矩，底盘被挡住 ----
    assert(rig.running() && rig.state.chassis_inhibited && !rig.state.spin_permitted);
    rig.angle[1] = 0.2F; // 用手转
    rig.run(5);
    for (const float value : rig.torque)
    {
        assert(value == 0.0F);
    }
    // 松开时不接受摆动
    Excitation::Command wrong = swing;
    wrong.limp = 1U;
    excitation.request(wrong);
    rig.run(1);
    assert(rig.result() == Result::REJECTED);

    // ---- 力矩脉冲：只有被测关节出力，宽度到了就停；力矩为正，角度变大 ----
    const float before = rig.angle[1];
    excitation.request(pulse);
    rig.run(1);
    assert(rig.result() == Result::ACTIVE && rig.torque[1] == 0.3F && rig.torque[Rig::JOINTS - 1U] == 0.0F);
    rig.run(51);
    assert(rig.result() == Result::COMPLETED && rig.torque[1] == 0.0F && rig.angle[1] > before + 0.005F);
    // 超速立刻收力矩
    rig.rate.fill(0.0F);
    pulse.amplitude = 3.0F;
    pulse.period_s = 0.4F;
    pulse.abort_rate = 2.0F;
    excitation.request(pulse);
    rig.run(40);
    assert(rig.result() == Result::RATE_EXCEEDED && rig.torque[1] == 0.0F);

    // ---- 取消松开：枪管从当时的指向保持（大小 yaw 照常重新分担），不跳；
    //      收纳锁零的云台（步兵收起时）大小 yaw 都回到零位 ----
    rig.rate.fill(0.0F);
    rig.angle[0] = 0.0F;
    rig.angle[1] = 0.1F;
    excitation.request(Excitation::Command{});
    rig.run(300);
    if (stowed_lock)
    {
        assert(std::fabs(rig.angle[0]) < 0.02F && std::fabs(rig.angle[1]) < 0.02F && std::fabs(rig.rate[1]) < 0.05F);
    }
    else
    {
        assert(std::fabs(rig.angle[0] + rig.angle[1] - 0.1F) < 0.02F && std::fabs(rig.rate[1]) < 0.05F);
    }
    assert(!rig.state.chassis_inhibited);

    // ---- 底盘还在出力：先等，等不到就放弃 ----
    rig.chassis_mode = topics::command::ChassisMode::FOLLOW;
    rig.run(2);
    excitation.request(swing);
    rig.run(2);
    assert(rig.result() == Result::WAITING && rig.state.chassis_inhibited);
    rig.run(250);
    assert(rig.result() == Result::CHASSIS_ACTIVE && !rig.state.chassis_inhibited);
    rig.chassis_mode = topics::command::ChassisMode::DISABLED;
    rig.run(300);

    // ---- 摆动：到幅度、回起点，其余关节不动；录制里有整段 ----
    const std::array<float, Rig::JOINTS> start = rig.angle;
    rig.gimbal.capture().request(1000U, 1U);
    excitation.request(swing);
    float lowest = start[swing_joint];
    float highest = start[swing_joint];
    float drift = 0.0F;
    for (int tick = 0; tick < 1002; ++tick)
    {
        rig.run(1);
        lowest = std::fmin(lowest, rig.angle[swing_joint]);
        highest = std::fmax(highest, rig.angle[swing_joint]);
        for (std::size_t joint = 0U; joint < Rig::JOINTS; ++joint)
        {
            if (joint != swing_joint)
            {
                drift = std::fmax(drift, std::fabs(rig.angle[joint] - start[joint]));
            }
        }
    }
    assert(rig.result() == Result::COMPLETED);
    assert(std::fabs(lowest - (start[swing_joint] - 0.3F)) < 0.05F && highest < start[swing_joint] + 0.05F &&
           drift < 0.01F);
    assert(rig.gimbal.capture().control().count == 1000U);
    float target = 0.0F;
    for (std::size_t index = 1U; index < 1000U; ++index)
    {
        const typename Rig::Capture &sample = rig.samples[index];
        assert(sample.time_us - rig.samples[index - 1U].time_us == 1000U);
        target = std::fmin(target, sample.target_rad[swing_joint] - start[swing_joint]);
    }
    assert(std::fabs(target + 0.3F) < 1e-3F);

    // ---- 匀速往返：匀速段转速 = |幅度| / (0.8 × 半周期)，去程、回程各一段，回到起点，其余关节不动 ----
    rig.run(300);
    Excitation::Command steady = swing;
    steady.waveform = static_cast<std::uint32_t>(Excitation::Waveform::CONSTANT_SPEED);
    steady.period_s = 1.0F;
    steady.cycles = 1U;
    const std::array<float, Rig::JOINTS> steady_start = rig.angle;
    rig.gimbal.capture().request(1000U, 1U);
    excitation.request(steady);
    rig.run(1002);
    assert(rig.result() == Result::COMPLETED);
    const float cruise = -0.3F / (0.8F * 0.5F);
    int going = 0;
    int returning = 0;
    float deepest = 0.0F;
    for (std::size_t index = 1U; index < 1000U; ++index)
    {
        const float step =
            (rig.samples[index].target_rad[swing_joint] - rig.samples[index - 1U].target_rad[swing_joint]) / 1e-3F;
        assert(std::fabs(step) <= std::fabs(cruise) * 1.001F + 1e-3F); // 不超过匀速段转速
        going += std::fabs(step - cruise) < 0.01F ? 1 : 0;
        returning += std::fabs(step + cruise) < 0.01F ? 1 : 0;
        deepest = std::fmin(deepest, rig.samples[index].target_rad[swing_joint] - steady_start[swing_joint]);
    }
    assert(going >= 280 && going <= 302 && returning >= 280 && returning <= 302); // 各约 0.3 s
    assert(std::fabs(deepest + 0.3F) < 1e-3F);
    assert(std::fabs(rig.angle[swing_joint] - steady_start[swing_joint]) < 0.05F);
    for (std::size_t joint = 0U; joint < Rig::JOINTS; ++joint)
    {
        assert(joint == swing_joint || std::fabs(rig.angle[joint] - steady_start[joint]) < 0.01F);
    }

    // ---- 走到一半安全门锁上：打断，恢复后不续做 ----
    rig.run(300);
    excitation.request(swing);
    rig.run(100);
    assert(rig.result() == Result::ACTIVE);
    rig.available = false;
    rig.run(2);
    assert(rig.result() == Result::INTERRUPTED);
    rig.available = true;
    rig.rate.fill(0.0F);
    rig.run(300);
    assert(rig.running() && rig.result() == Result::INTERRUPTED);

    // ---- 停止指令、行程超限、无效指令 ----
    excitation.request(swing);
    rig.run(20);
    excitation.request(Excitation::Command{});
    rig.run(1);
    assert(rig.result() == Result::STOPPED);
    rig.run(300);
    excitation.request(swing);
    rig.run(20);
    rig.angle[swing_joint] += 0.6F; // 被外力推走
    rig.run(1);
    assert(rig.result() == Result::TRAVEL_EXCEEDED);
    rig.angle[swing_joint] = start[swing_joint];
    rig.rate.fill(0.0F);
    rig.run(300);
    for (int item = 0; item < 6; ++item)
    {
        Excitation::Command invalid = swing;
        switch (item)
        {
        case 0:
            invalid.joint = Rig::JOINTS;
            break;
        case 1:
            invalid.amplitude = 1.5F; // 超出行程
            invalid.abort_travel = 2.0F;
            invalid.abort_rate = 100.0F;
            break;
        case 2:
            invalid.period_s = 0.15F; // 峰值转速 6.3 rad/s，超过 abort_rate
            break;
        case 3:
            invalid.amplitude = std::nanf("");
            break;
        case 4:
            invalid.cycles = 0U;
            break;
        default:
            invalid.waveform = static_cast<std::uint32_t>(Excitation::Waveform::TORQUE_PULSE); // 没有松开
            break;
        }
        excitation.request(invalid);
        rig.run(1);
        assert(rig.result() == Result::REJECTED && !rig.state.chassis_inhibited);
    }
    return 0;
}

} // namespace gimbal_test

#endif // TEST_HOST_UNIT_GIMBAL_EXCITATION_SCENARIO_HPP
