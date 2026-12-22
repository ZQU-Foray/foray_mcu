#ifndef DRIVER_PROTOCOL_SBUS_SBUS_HPP
#define DRIVER_PROTOCOL_SBUS_SBUS_HPP

#include <array>
#include <cstddef>
#include <cstdint>

namespace protocol
{

/**
 * @brief SBUS 字节流 → 帧。
 *
 * SBUS 没有校验，帧头 0x0F 又会出现在通道数据里，只看帧头、帧尾分不清真假帧头。可靠的边界是帧间空闲：
 * 一帧的 25 个字节连续发出，帧与帧之间至少空几毫秒。所以：
 *
 * - 只在 `mark_gap()`（线路空过）之后才开始认帧，空闲后的第一个字节必须是帧头；
 * - 收完一帧仍算对齐，紧跟着的下一帧可以直接接上；帧后的 0x00 是有的接收机附加的填充，跳过；
 * - 帧头或帧尾不对就丢掉后面的字节，等下一次空闲，不在数据里另找帧头。
 *
 * 帧尾除了标准的 0x00 与 SBUS2 的 0x04、0x14、0x24、0x34，也接受 0x01–0x0F：有的接收机在这里放循环序号。
 */
class SbusParser final
{
  public:
    static constexpr std::size_t FRAME_SIZE{25U};
    static constexpr std::size_t CHANNEL_COUNT{16U};
    static constexpr std::uint8_t START_BYTE{0x0FU};

    struct Frame final
    {
        std::array<std::uint16_t, CHANNEL_COUNT> channels{};
        bool digital_channel_17{false};
        bool digital_channel_18{false};
        bool frame_lost{false};
        bool failsafe{false};
    };

    struct Statistics final
    {
        std::uint32_t accepted_frame_count{0U};
        std::uint32_t rejected_frame_count{0U}; // 帧尾不对，或没收完线路就空了
        std::uint32_t discarded_byte_count{0U}; // 不属于任何合格帧的字节
    };

    SbusParser() = default;

    void reset() noexcept;

    /**
     * @brief 线路空过：丢掉没收完的半帧，下一个字节按帧头检查。
     * @note 使用者每轮读串口，一个字节都没读到时调用。轮询周期要大于一个字节的时间（120 µs），
     *       这样帧内不会出现读不到字节的一轮。
     */
    void mark_gap() noexcept;

    // 接受任意分段的连续字节流；第一次 mark_gap() 之前的字节全部丢弃。一次调用可解析多帧，latest_frame 返回
    // 最后一帧，返回值为本次调用成功解析的帧数。
    [[nodiscard]] std::size_t input(const std::uint8_t *data, std::size_t length, Frame &latest_frame) noexcept;

    [[nodiscard]] const Statistics &get_statistics() const noexcept
    {
        return statistics_;
    }

    // 仅解析一帧，不修改流解析器状态，供协议测试和离线数据使用。
    [[nodiscard]] static bool decode_frame(const std::array<std::uint8_t, FRAME_SIZE> &raw_frame,
                                           Frame &frame) noexcept;

  private:
    [[nodiscard]] static bool is_supported_end_byte(std::uint8_t byte) noexcept;

    std::array<std::uint8_t, FRAME_SIZE> buffer_{};
    std::size_t buffered_byte_count_{0U};
    bool aligned_{false}; // 下一个字节在帧边界上，或正在收一帧
    Statistics statistics_{};
};

} // namespace protocol

#endif
