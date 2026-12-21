#ifndef IMU_LINK_IMU_LINK_HPP
#define IMU_LINK_IMU_LINK_HPP

#include "driver/protocol/imu_link/imu_link_messages.hpp"
#include "hal/os/clock.hpp"
#include "hal/uart.hpp"
#include "lib/estimate/imu_body_mapping.hpp"
#include "topics/imu.hpp"
#include "utils/math/quaternion.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

namespace imu_link
{

/** 外挂陀螺仪单向推流。由云台任务独占 UART，每轮只发布最新的合格姿态。 */
class ImuLink final
{
  public:
    struct Parameters
    {
        estimate::AxisMapping mounting; // 模块系 → 云台头系
        hal::os::Microseconds link_timeout_us;
        std::uint32_t baud_rate; // 仅用于估算传输时间
    };

    struct Config
    {
        hal::uart::Port *port;
        Parameters parameters;
    };

    /** 由 step 所在任务更新，供调试器读取。状态帧不参与判活。 */
    struct Report
    {
        bool connected;
        bool port_ready;
        hal::os::Microseconds last_attitude_us;
        std::uint32_t last_sample_index;
        std::uint32_t attitude_frames; // 通过消息检查且序号新的姿态
        std::uint32_t status_frames;
        // 按 ImuLinkCheck 下标统计，OK 包含重复帧。
        std::array<std::uint32_t, static_cast<std::size_t>(protocol::ImuLinkCheck::INCONSISTENT) + 1U> checks;
        std::uint32_t duplicates;
        std::uint32_t lost;
        protocol::ImuLinkStatus last_status;
        protocol::ImuLinkState last_state;
        protocol::ImuLinkFlags last_flags;
        protocol::BoardLinkFrameParser::Statistics frame_statistics;
    };

    [[nodiscard]] bool init(const Config &config) noexcept;
    void step(hal::os::Microseconds now) noexcept;

    [[nodiscard]] const Report &report() const noexcept
    {
        return report_;
    }

  private:
    bool receive(const protocol::BoardLinkFrameParser::Frame &frame,
                 hal::os::Microseconds now,
                 protocol::ImuLinkAttitude &latest) noexcept;
    void publish(const protocol::ImuLinkAttitude &value, hal::os::Microseconds now) noexcept;

    Config config_{};
    math::Quaternion head_to_module_{};
    hal::os::Microseconds transmission_us_{};
    protocol::BoardLinkFrameParser parser_{};
    topic::Publisher<topics::imu::Attitude> publisher_{};
    Report report_{};
    bool has_sample_{false};
};

} // namespace imu_link

#endif // IMU_LINK_IMU_LINK_HPP
