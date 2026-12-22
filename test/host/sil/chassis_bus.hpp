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

/** 电机实际怎么装的：输入第 i 个电机的电调 ID、方向、零位。 */
template <std::size_t Count>
struct Assembly
{
    std::array<std::uint8_t, Count> ids{};
    std::array<device::JointMechanics, Count> mechanics{};
};

// 一路 CAN 的几台电调（不超过一个控制帧）。仿真只扮演电调端，主控端沿用固件驱动与关节换算。
// 电调端按档案扮演实物：控制值的字节序、指令方向（command_sign）、转速单位（speed_raw_per_rpm）。
// 不给 assembly 时按固件参数装配，输入输出是关节坐标；给了就按它换算，用来仿真"固件参数与实车不符"。
template <std::size_t Count>
class EscBus
{
  public:
    static constexpr std::size_t COUNT{Count};
    static_assert(COUNT <= protocol::DjiEsc::DEVICES_PER_FRAME, "一路总线只模拟一个控制帧");
    using Values = std::array<float, COUNT>;

    EscBus(const device::DjiMotor::Model &model,
           const std::array<std::uint8_t, COUNT> &ids,
           const std::array<device::JointMechanics, COUNT> &mechanics)
        : EscBus{model, ids, mechanics, Assembly<COUNT>{ids, mechanics}}
    {
    }

    EscBus(const device::DjiMotor::Model &model,
           const std::array<std::uint8_t, COUNT> &ids,
           const std::array<device::JointMechanics, COUNT> &mechanics,
           const Assembly<COUNT> &assembly)
        : assembly_{assembly}, config_{make_config(model, ids, mechanics)}, driver_{bus_, config_}
    {
    }

    bool init(std::array<device::Joint *, COUNT> &joints)
    {
        for (std::size_t i = 0; i < COUNT; ++i)
        {
            joints[i] = &joints_[i];
            if (config_.motors[i].device_id > protocol::DjiEsc::DEVICES_PER_FRAME)
            {
                return false;
            }
        }
        return bus_.init() && driver_.init();
    }

    [[nodiscard]] const device::Joint &joint(std::size_t index) const
    {
        return joints_[index];
    }

    bool receive(const Values &angle, const Values &rate, bool reset)
    {
        for (std::size_t i = 0; i < COUNT; ++i)
        {
            const auto &motor = config_.motors[i];
            const auto &m = assembly_.mechanics[i];
            // MuJoCo 是关节坐标，反馈帧用转子坐标。先还原装配方向、零位，再过原生减速箱。
            const float ratio = static_cast<float>(m.direction) * m.gear_ratio;
            const float turns = motor.model.gear_ratio / (2.0F * math::PI);
            const float position = (m.zero_offset_rad + ratio * angle[i]) * turns;
            const auto &profile = motor.model.profile;
            const float speed_raw = rate[i] * ratio * turns * 60.0F * profile.speed_raw_per_rpm;
            constexpr auto COUNTS = protocol::DjiEsc::ANGLE_COUNTS_PER_REVOLUTION;
            const auto raw = (std::lround(std::remainder(position, 1.0F) * COUNTS) + COUNTS) % COUNTS;
            const auto speed = static_cast<std::uint16_t>(std::lround(std::clamp(speed_raw, -32768.0F, 32767.0F)));
            // 理想电流环：反馈上一拍发出的电流（换到反馈方向），复位清零。温度固定为 30 ℃。
            const auto current =
                static_cast<std::uint16_t>(reset ? 0 : static_cast<int>(current_[i]) * profile.command_sign);
            const auto id = motor.model.profile.dialect.feedback_identifier_base + assembly_.ids[i];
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
            const std::size_t slot = 2U * (assembly_.ids[i] - 1U);
            const bool high_first =
                motor.model.profile.dialect.control_byte_order == protocol::DjiEsc::ByteOrder::HIGH_FIRST;
            const unsigned first = frame.data[slot];
            const unsigned second = frame.data[slot + 1U];
            current_[i] = static_cast<std::int16_t>(high_first ? (first << 8U) | second : (second << 8U) | first);
            const float ratio = protocol::DjiEsc::control_ratio(current_[i], spec);
            // 电调按反馈的正方向出力 command_sign × 控制值
            torque[i] = ratio * static_cast<float>(motor.model.profile.command_sign) *
                        motor.model.maximum_torque_newton_meter() * assembly_.mechanics[i].gear_ratio *
                        static_cast<float>(assembly_.mechanics[i].direction);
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

    Assembly<COUNT> assembly_;
    mock::can::Bus can_{};
    device::CanBus bus_{can_};
    std::array<device::Joint, COUNT> joints_{};
    std::array<std::int16_t, COUNT> current_{};
    device::DjiMotor::Config config_;
    device::DjiMotor driver_;
};

using ChassisBus = EscBus<4U>;

} // namespace infantry_chassis

#endif
