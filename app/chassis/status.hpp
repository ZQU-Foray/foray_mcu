#ifndef CHASSIS_STATUS_HPP
#define CHASSIS_STATUS_HPP

#include "chassis/chassis.hpp"
#include "driver/motor/joint.hpp"
#include "hal/os/clock.hpp"
#include "middleware/topic/topic.hpp"
#include "topics/chassis.hpp"
#include "topics/power.hpp"
#include "topics/referee.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

namespace chassis
{

/**
 * @brief 发布 `chassis.state`（最小版本：底盘还没有速度模式与状态机）。
 *
 * - phase 固定 DISABLED，速度为 0：状态机与轮速里程计在整车速度闭环（S2）加；
 * - 安全门锁住：任一关节被安全门禁止；
 * - 关节故障：离线或报故障，位序同协议（bit0–3 轮、bit4–7 舵，左上、左下、右下、右上）；
 * - 裁判系统在线：`referee.link` 的 connected；电流计在线：`POWER_METER_TIMEOUT_US` 内收到过 `power.measurement`；
 * - 功率受限：假（功率限制在 S4）。
 *
 * @note 与关节在同一个任务里、`Chassis` 之后调用（读关节状态不跨任务）。
 */
class Status final
{
  public:
    static constexpr hal::os::Microseconds POWER_METER_TIMEOUT_US{50000U}; // 电流计约 100 帧/s

    struct Config
    {
        std::array<device::Joint *, Chassis::WHEEL_COUNT> wheels{};
        std::array<device::Joint *, Chassis::STEER_COUNT> steers{};
    };

    struct Report
    {
        topics::chassis::State last{}; // 最近一次发布的内容
        std::uint32_t published{0U};
    };

    [[nodiscard]] bool init(const Config &config) noexcept;

    void step(hal::os::Microseconds now) noexcept;

    [[nodiscard]] const Report &report() const noexcept
    {
        return report_;
    }

  private:
    Config config_{};
    topic::Subscriber<topics::referee::Link> link_{topics::referee::link};
    topic::Subscriber<topics::power::Measurement> measurement_{topics::power::measurement};
    topic::Publisher<topics::chassis::State> publisher_{};
    bool referee_connected_{false};
    bool has_measurement_{false};
    hal::os::Microseconds measurement_received_us_{0U};
    Report report_{};
    bool initialized_{false};
};

} // namespace chassis

#endif // CHASSIS_STATUS_HPP
