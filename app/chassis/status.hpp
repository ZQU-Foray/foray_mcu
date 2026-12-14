#ifndef CHASSIS_STATUS_HPP
#define CHASSIS_STATUS_HPP

#include "chassis/types.hpp"
#include "driver/motor/joint.hpp"
#include "hal/os/clock.hpp"
#include "middleware/topic/topic.hpp"
#include "topics/chassis.hpp"
#include "topics/imu.hpp"
#include "topics/power.hpp"
#include "topics/referee.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

namespace chassis
{

/**
 * @brief 发布 `chassis.state`：阶段、实测速度、安全门、关节故障与两条外设链路的在线情况。
 *
 * - phase 取底盘能力的报告；手动模式（协议没有这个值）发 DISABLED；
 * - vx、vy 是轮速里程计；wz 优先用 IMU（有效、不是 SETTLING、`IMU_TIMEOUT_US` 内收到过），否则用里程计；
 * - 安全门锁住：任一关节被安全门禁止；
 * - 关节故障：离线或报故障，位序同协议（bit0–3 轮、bit4–7 舵，左上、左下、右下、右上），没有舵时 bit4–7 为 0；
 * - 裁判系统在线：`referee.link` 的 connected；电流计在线：`POWER_METER_TIMEOUT_US` 内收到过 `power.measurement`；
 * - 功率受限：假（功率限制在 S4）。
 *
 * @note 与关节在同一个任务里、底盘能力之后调用（读关节状态与底盘报告不跨任务）。
 */
class Status final
{
  public:
    static constexpr std::size_t MAX_WHEELS{4U};
    static constexpr std::size_t MAX_STEERS{4U};
    static constexpr hal::os::Microseconds POWER_METER_TIMEOUT_US{50000U}; // 电流计约 100 帧/s
    static constexpr hal::os::Microseconds IMU_TIMEOUT_US{20000U};         // 底盘 IMU 1 kHz 发布

    struct Config
    {
        std::array<device::Joint *, MAX_WHEELS> wheels{};
        std::array<device::Joint *, MAX_STEERS> steers{}; // 前 steer_count 个有效，其余为空
        const Summary *chassis{nullptr};                  // 底盘能力的报告：阶段与轮速里程计
        std::size_t steer_count{MAX_STEERS};              // 没有舵的底盘给 0
    };

    struct Report
    {
        topics::chassis::State last{}; // 最近一次发布的内容
        std::uint32_t published{0U};
        bool wz_from_imu{false}; // 最近一次发布的 wz 来自 IMU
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
    topic::Subscriber<topics::imu::Attitude> attitude_{topics::imu::attitude};
    topic::Publisher<topics::chassis::State> publisher_{};
    topics::imu::Attitude attitude_message_{};
    bool referee_connected_{false};
    bool has_measurement_{false};
    hal::os::Microseconds measurement_received_us_{0U};
    bool has_attitude_{false};
    hal::os::Microseconds attitude_received_us_{0U};
    Report report_{};
    bool initialized_{false};
};

} // namespace chassis

#endif // CHASSIS_STATUS_HPP
