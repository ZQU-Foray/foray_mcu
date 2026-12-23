#ifndef TEST_HOST_UNIT_GIMBAL_FEEDBACK_LOSS_SCENARIO_HPP
#define TEST_HOST_UNIT_GIMBAL_FEEDBACK_LOSS_SCENARIO_HPP

// 两种多关节云台共用的场景：反馈帧经 mock CAN 进真的 DjiMotor，看最后发到总线上的电流。
// 断流：大疆协议的电调没有使能确认，断了反馈时 available、enabled 仍为真，只有 online、feedback_valid 会变。
// 未标定：参数里的方向与零点还是占位时，关节都在线、安全门放开也不出力，大 yaw 角报不可信（底盘不跟随）。
#include "driver/can_bus/can_bus.hpp"
#include "driver/motor/dji/dji_models.hpp"
#include "mock_hal.hpp"
#include "mock_os.hpp"
#include "topics/gimbal.hpp"
#include "topics/imu.hpp"
#include "utils/math/basic_math.hpp"

#include <array>
#include <cassert>
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace gimbal_test
{

template <typename GimbalType>
class FeedbackLossRig final
{
  public:
    static constexpr std::size_t JOINTS{GimbalType::JOINT_COUNT};
    static constexpr int LINK_TIMEOUT_TICKS{50}; // DjiMotor 判离线的时间，1 ms 一拍

    explicit FeedbackLossRig(topic::Publisher<topics::imu::Attitude> &attitude) : attitude_{attitude}
    {
        alive.fill(true);
    }

    bool init(const typename GimbalType::Parameters &parameters)
    {
        mock::reset();
        mock::set_now_us(1000U);
        std::array<device::Joint *, JOINTS> pointers{};
        for (std::size_t joint = 0U; joint < JOINTS; ++joint)
        {
            pointers[joint] = &joints_[joint];
        }
        return bus_.init() && motors_.init() && gimbal.init(typename GimbalType::Config{pointers, parameters});
    }

    /** 一拍，顺序与组合根相同：收反馈 → 云台 → 发控制帧。每拍都要有且只有一个控制帧（保活）。 */
    void tick()
    {
        for (std::size_t joint = 0U; joint < JOINTS; ++joint)
        {
            if (!alive[joint])
            {
                continue;
            }
            const long counts = std::lround(angle[joint] / (2.0F * math::PI) * 8192.0F);
            const auto raw = static_cast<std::uint16_t>((counts % 8192 + 8192) % 8192);
            const auto identifier = 0x301U + static_cast<std::uint32_t>(joint);
            assert(can_.inject(
                identifier,
                {static_cast<std::uint8_t>(raw >> 8U), static_cast<std::uint8_t>(raw), 0U, 0U, 0U, 0U, 30U, 0U}));
        }
        bus_.receive();
        const hal::os::Microseconds now = hal::os::now_us();
        topics::imu::Attitude attitude{};
        attitude.quaternion = {1.0F, 0.0F, 0.0F, 0.0F};
        attitude.timestamp_us = now;
        attitude.state = topics::imu::State::READY;
        attitude.valid = true;
        attitude_.publish(attitude);
        gimbal.step(now);
        bus_.transmit(now);
        hal::can::Frame frame{};
        assert(can_.pop_sent(frame) && frame.identifier == 0x3FEU && frame.length == 8U && can_.sent_count() == 0U);
        output = false;
        for (std::size_t index = 0U; index < 8U; ++index)
        {
            output = output || frame.data[index] != 0U;
        }
        mock::advance_us(1000U);
    }

    [[nodiscard]] bool running() const
    {
        return gimbal.report().mode == GimbalType::Mode::RUNNING;
    }

    GimbalType gimbal{};
    std::array<bool, JOINTS> alive{};
    std::array<float, JOINTS> angle{};
    bool output{false}; // 这一拍发出的控制帧里有没有非零电流

  private:
    device::DjiMotor::Config config()
    {
        device::DjiMotor::Config config{};
        config.count = JOINTS;
        for (std::size_t joint = 0U; joint < JOINTS; ++joint)
        {
            config.motors[joint] = {
                &joints_[joint], device::dji::DM4310_ONE_TO_FOUR, static_cast<std::uint8_t>(joint + 1U), {}};
        }
        return config;
    }

    topic::Publisher<topics::imu::Attitude> &attitude_;
    mock::can::Bus can_{};
    device::CanBus bus_{can_};
    std::array<device::Joint, JOINTS> joints_{};
    device::DjiMotor motors_{bus_, config()};
};

/** 一路从没有反馈：一直不使能、只发 0；运行中逐路断开：到期就整组归零；接回来从当时的角度重新开始。 */
template <typename GimbalType>
int run_feedback_loss(topic::Publisher<topics::imu::Attitude> &attitude,
                      const typename GimbalType::Parameters &parameters)
{
    using Rig = FeedbackLossRig<GimbalType>;
    using Reason = typename GimbalType::DisableReason;
    static Rig rig{attitude};
    assert(rig.init(parameters));
    const auto &report = rig.gimbal.report();
    topic::Subscriber<topics::gimbal::State> state{topics::gimbal::state};
    topics::gimbal::State message{};

    rig.alive[Rig::JOINTS - 1U] = false;
    for (int tick = 0; tick < 300; ++tick)
    {
        rig.tick();
        assert(!rig.running() && !rig.output);
    }
    assert(report.last_disable_reason == Reason::JOINT_OFFLINE);

    for (std::size_t lost = 0U; lost < Rig::JOINTS; ++lost)
    {
        rig.alive.fill(true);
        for (int tick = 0; tick < 5; ++tick)
        {
            rig.tick();
        }
        assert(rig.running() && rig.output);
        assert(state.update(message) && message.yaw_joint_valid); // 已标定、在线：大 yaw 角可信
        assert(message.follow_permitted);                         // 正在出力：底盘可以跟随
        // 从接回来时的角度重新开始，不追断开之前的目标
        for (std::size_t joint = 0U; joint < Rig::JOINTS; ++joint)
        {
            assert(std::fabs(math::wrap_pi(report.joint_target_rad[joint] - rig.angle[joint])) < 0.01F);
        }

        rig.alive[lost] = false;
        for (int tick = 0; tick < Rig::LINK_TIMEOUT_TICKS - 1; ++tick)
        {
            rig.tick();
            assert(rig.running()); // 偶尔丢几帧不撤力
        }
        // 在线状态在发送时更新，云台晚一拍看到
        for (int tick = 0; tick < 3; ++tick)
        {
            rig.tick();
        }
        for (int tick = 0; tick < 300; ++tick)
        {
            rig.tick();
            assert(!rig.running() && !rig.output);
        }
        assert(report.last_disable_reason == Reason::JOINT_OFFLINE);
        assert(report.output_stop_reason == Reason::JOINT_OFFLINE);
        // 撤力：不许底盘跟随（大 yaw 会被底盘带着走，跟随一直追），仲裁降成只平移
        assert(state.update(message) && !message.follow_permitted);
        rig.angle[0] += 0.1F; // 断开期间被人转动
    }
    return 0;
}

/**
 * 未标定：关节离零点很远（像占位零点下的实车），反馈、姿态都正常，也一直只发 0。
 * 同一个台子在已标定时会出力，由 run_feedback_loss 覆盖（它用的参数是已标定的）。
 */
template <typename GimbalType>
int run_uncalibrated(topic::Publisher<topics::imu::Attitude> &attitude, typename GimbalType::Parameters parameters)
{
    using Rig = FeedbackLossRig<GimbalType>;
    using Reason = typename GimbalType::DisableReason;
    static Rig rig{attitude};
    parameters.joints_calibrated = false;
    assert(rig.init(parameters));
    const auto &report = rig.gimbal.report();
    for (std::size_t joint = 0U; joint < Rig::JOINTS; ++joint)
    {
        rig.angle[joint] = 2.0F + 0.5F * static_cast<float>(joint);
    }
    topic::Subscriber<topics::gimbal::State> state{topics::gimbal::state};
    for (int tick = 0; tick < 1000; ++tick)
    {
        rig.tick();
        assert(!rig.running() && !rig.output);
        assert(report.last_disable_reason == Reason::UNCALIBRATED);
        topics::gimbal::State message{};
        assert(state.update(message) && !message.yaw_joint_valid);
    }
    return 0;
}

} // namespace gimbal_test

#endif
