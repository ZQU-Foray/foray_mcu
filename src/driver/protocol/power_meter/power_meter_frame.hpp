#ifndef DRIVER_PROTOCOL_POWER_METER_POWER_METER_FRAME_HPP
#define DRIVER_PROTOCOL_POWER_METER_POWER_METER_FRAME_HPP

#include <array>
#include <cstddef>
#include <cstdint>

// 电流计分电板串口协议的帧层：AA 55、flags、count、每路（状态 + 1~3 个 int32 小端）、CRC-8。
// flags：bit0 电压（mV）、bit1 电流（µA）、bit2 功率（mW）；每路字段按 bit 从小到大排列。
// 只处理内存里的字节：不碰外设、不分配内存、不阻塞；对象不是线程安全的，一个对象只归一个任务。

namespace protocol
{

/**
 * @brief 从连续的字节流里定界分电板帧（半帧、粘包、噪声、假同步都能恢复）。
 *
 * 用法：把读到的字节 push() 进来，再循环 pop() 取帧，直到返回 false。
 * 帧被拒时丢 1 字节重新找 AA 55；CRC 不符或长度越界的帧整帧丢掉并计数。
 */
class PowerMeterFrameParser final
{
  public:
    static constexpr std::uint8_t HEADER_0{0xAAU};
    static constexpr std::uint8_t HEADER_1{0x55U};
    static constexpr std::size_t MAX_CHANNELS{8U};
    static constexpr std::size_t MAX_CHANNEL_BYTES{13U};
    static constexpr std::size_t HEADER_SIZE{4U};
    static constexpr std::size_t MAX_FRAME_SIZE{HEADER_SIZE + MAX_CHANNELS * MAX_CHANNEL_BYTES + 1U};

    enum Flags : std::uint8_t
    {
        FLAG_VOLTAGE = 0x01U, // mV
        FLAG_CURRENT = 0x02U, // µA（有符号）
        FLAG_POWER = 0x04U,   // mW（有符号）
        FLAG_KNOWN = 0x07U
    };

    /** 一路数据。valid = 状态字节为 0；has_* 表示这一帧里带了哪几项。 */
    struct Channel final
    {
        bool valid{false};
        bool has_voltage{false};
        bool has_current{false};
        bool has_power{false};
        float voltage_v{0.0F};
        float current_a{0.0F};
        float power_w{0.0F};
    };

    struct Frame final
    {
        std::uint8_t flags{0U};
        std::uint8_t count{0U};
        std::array<Channel, MAX_CHANNELS> channels{};
    };

    /** 计数从 reset() 起累计，按 2^32 回绕。 */
    struct Statistics final
    {
        std::uint32_t received_bytes{0U};  // push() 接受的字节
        std::uint32_t discarded_bytes{0U}; // 重新同步时丢掉的字节
        std::uint32_t overflow_bytes{0U};  // 缓冲满而丢掉的字节（正常使用不会发生）
        std::uint32_t accepted_frames{0U}; // 通过长度与 CRC 的帧
        std::uint32_t rejected_crc{0U};    // CRC 不符
        std::uint32_t rejected_length{0U}; // flags/count 越界
    };

    void reset() noexcept;

    /** 追加字节。缓冲满时丢最旧的字节（计入 overflow_bytes），保证新字节进得来。 */
    std::size_t push(const std::uint8_t *data, std::size_t length) noexcept;

    /** 取下一帧；现有字节不够组成一帧时返回 false。 */
    bool pop(Frame &frame) noexcept;

    [[nodiscard]] const Statistics &statistics() const noexcept
    {
        return statistics_;
    }

  private:
    void compact() noexcept;

    std::array<std::uint8_t, MAX_FRAME_SIZE> buffer_{};
    std::size_t head_{0U};
    std::size_t tail_{0U};
    Statistics statistics_{};
};

} // namespace protocol

#endif // DRIVER_PROTOCOL_POWER_METER_POWER_METER_FRAME_HPP
