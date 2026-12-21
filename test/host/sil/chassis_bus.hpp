#ifndef SIL_CHASSIS_BUS_HPP
#define SIL_CHASSIS_BUS_HPP

#include "driver/can_bus/can_bus.hpp"
#include "driver/motor/dji/dji_models.hpp"
#include "mock_hal.hpp"
#include "utils/math/basic_math.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>

namespace infantry_chassis
{

// 一路 CAN 的四台电调。仿真只扮演电调端，主控端沿用固件驱动与关节换算。
class ChassisBus
{
  public:
    static constexpr std::size_t COUNT{protocol::DjiEsc::DEVICES_PER_FRAME};
    using Values = std::array<float, COUNT>;

    ChassisBus(const device::DjiMotor::Model &model,
               const std::array<std::uint8_t, COUNT> &ids,
               const std::array<device::JointMechanics, COUNT> &mechanics)
        : config_{make_config(model, ids, mechanics)}, driver_{bus_, config_}
    {
    }

    bool init(std::array<device::Joint *, COUNT> &joints)
    {
        for (std::size_t i = 0; i < COUNT; ++i)
        {
            joints[i] = &joints_[i];
            if (config_.motors[i].device_id > COUNT)
            {
                return false;
            }
        }
        return bus_.init() && driver_.init();
    }

    bool receive(const Values &angle, const Values &rate, bool reset)
    {
        for (std::size_t i = 0; i < COUNT; ++i)
        {
            const auto &motor = config_.motors[i];
            const auto &m = motor.mechanics;
            // MuJoCo 是关节坐标，反馈帧用转子坐标。先还原装配方向、零位，再过原生减速箱。
            const float ratio = static_cast<float>(m.direction) * m.gear_ratio;
            const float turns = motor.model.gear_ratio / (2.0F * math::PI);
            const float position = (m.zero_offset_rad + ratio * angle[i]) * turns;
            const float rpm = rate[i] * ratio * turns * 60.0F;
            constexpr auto COUNTS = protocol::DjiEsc::ANGLE_COUNTS_PER_REVOLUTION;
            const auto raw = (std::lround(std::remainder(position, 1.0F) * COUNTS) + COUNTS) % COUNTS;
            const auto speed = static_cast<std::uint16_t>(std::lround(std::clamp(rpm, -32768.0F, 32767.0F)));
            // 理想电流环：反馈上一拍发出的电流，复位清零。温度固定为 30 ℃。
            const std::uint16_t current = reset ? 0U : current_[i];
            const auto id = motor.model.profile.dialect.feedback_identifier_base + motor.device_id;
            if (!can_.inject(id,
                             {static_cast<std::uint8_t>(raw >> 8),
                              static_cast<std::uint8_t>(raw),
                              static_cast<std::uint8_t>(speed >> 8),
                              static_cast<std::uint8_t>(speed),
                              static_cast<std::uint8_t>(current >> 8),
                              static_cast<std::uint8_t>(current),
                              30U,
                              0U}))
            {
                return false;
            }
        }
        bus_.receive();
        return true;
    }

    bool transmit(hal::os::Microseconds now, Values &torque)
    {
        bus_.transmit(now);
        hal::can::Frame frame{};
        if (!can_.pop_sent(frame) || frame.length != 8U || can_.sent_count() != 0U)
        {
            return false;
        }
        for (std::size_t i = 0; i < COUNT; ++i)
        {
            const auto &motor = config_.motors[i];
            const auto &spec =
                motor.model.profile.dialect.commands[static_cast<std::size_t>(protocol::DjiEsc::CommandKind::CURRENT)];
            if (frame.identifier != spec.group_one_control_identifier)
            {
                return false;
            }
            const std::size_t slot = 2U * (motor.device_id - 1U);
            current_[i] = static_cast<std::uint16_t>((frame.data[slot] << 8U) | frame.data[slot + 1U]);
            const float ratio = protocol::DjiEsc::control_ratio(static_cast<std::int16_t>(current_[i]), spec);
            torque[i] = ratio * motor.model.maximum_torque_newton_meter() * motor.mechanics.gear_ratio *
                        static_cast<float>(motor.mechanics.direction);
        }
        return true;
    }

  private:
    device::DjiMotor::Config make_config(const device::DjiMotor::Model &model,
                                         const std::array<std::uint8_t, COUNT> &ids,
                                         const std::array<device::JointMechanics, COUNT> &mechanics)
    {
        device::DjiMotor::Config config{};
        config.count = COUNT;
        for (std::size_t i = 0; i < COUNT; ++i)
        {
            config.motors[i] = {&joints_[i], model, ids[i], mechanics[i]};
        }
        return config;
    }

    mock::can::Bus can_{};
    device::CanBus bus_{can_};
    std::array<device::Joint, COUNT> joints_{};
    std::array<std::uint16_t, COUNT> current_{};
    device::DjiMotor::Config config_;
    device::DjiMotor driver_;
};

} // namespace infantry_chassis

#endif
