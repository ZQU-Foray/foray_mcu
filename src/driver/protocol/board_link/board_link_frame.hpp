#ifndef DRIVER_PROTOCOL_BOARD_LINK_BOARD_LINK_FRAME_HPP
#define DRIVER_PROTOCOL_BOARD_LINK_BOARD_LINK_FRAME_HPP

#include <array>
#include <cstddef>
#include <cstdint>

// 板间链路（RS485）的帧层：帧头 5A A5、版本、类型、长度、u16 序号、载荷、CRC-16 帧尾（低字节在前）。
// 版本与类型只管载荷，帧头布局在任何版本都不变；帧层原样交出，由消息层判。
// 只处理内存里的字节：不碰外设、不分配内存、不阻塞，任务与宿主测试里都能用；
// 对象不是线程安全的，一个对象只归一个任务。

namespace protocol
{

/**
 * @brief 从连续的字节流里定界帧（半帧、粘包、噪声、假帧头都能恢复）。
 *
 * 用法：把读到的字节 push() 进来，再循环 pop() 取帧，直到返回 false。
 * 帧被拒时只丢 1 字节重新找帧头：长度字节本身可能错，不能按它跳过整帧。
 */
class BoardLinkFrameParser final
{
  public:
    static constexpr std::uint8_t MAGIC_0{0x5AU};
    static constexpr std::uint8_t MAGIC_1{0xA5U};
    static constexpr std::size_t HEADER_SIZE{7U}; // 帧头 2、版本、类型、长度、序号 2
    static constexpr std::size_t CRC_SIZE{2U};
    static constexpr std::size_t MAX_PAYLOAD_SIZE{48U};
    static constexpr std::size_t MAX_FRAME_SIZE{HEADER_SIZE + MAX_PAYLOAD_SIZE + CRC_SIZE};

    /** 一帧：载荷拷进 payload，只有前 length 个字节有效。 */
    struct Frame final
    {
        std::uint8_t version{0U};
        std::uint8_t type{0U};
        std::uint16_t sequence{0U};
        std::uint8_t length{0U};
        std::array<std::uint8_t, MAX_PAYLOAD_SIZE> payload{};
    };

    /** 计数从 reset() 起累计，按 2^32 回绕。 */
    struct Statistics final
    {
        std::uint32_t received_bytes{0U};  // push() 接受的字节
        std::uint32_t discarded_bytes{0U}; // 找帧头、CRC 错、长度越界、缓冲溢出时丢掉的字节
        std::uint32_t overflow_bytes{0U};  // 缓冲满丢掉的最旧字节（正常用法不会发生）
        std::uint32_t accepted_frames{0U}; // 通过全部校验的帧
        std::uint32_t rejected_crc{0U};    // 帧尾 CRC 不符
        std::uint32_t rejected_length{0U}; // 长度字节超过 MAX_PAYLOAD_SIZE
    };

    BoardLinkFrameParser() = default;

    void reset() noexcept;

    /**
     * @brief 追加字节。缓冲满时丢最旧的字节（计入 overflow_bytes），保证新字节进得来。
     * @return 接受的字节数；data 为空或 length 为 0 时返回 0。
     */
    std::size_t push(const std::uint8_t *data, std::size_t length) noexcept;

    /**
     * @brief 取下一帧。
     * @return true：取到一帧（frame 被覆盖）；false：现有字节不够组成一帧。
     */
    bool pop(Frame &frame) noexcept;

    [[nodiscard]] const Statistics &statistics() const noexcept
    {
        return statistics_;
    }

  private:
    void compact() noexcept;

    // 两帧最长帧：调用方读完一块就 pop 干净，正常情况剩下的半帧不超过一帧
    std::array<std::uint8_t, 2U * MAX_FRAME_SIZE> buffer_{};
    std::size_t head_{0U}; // 有效字节从 head_ 到 tail_
    std::size_t tail_{0U};
    Statistics statistics_{};
};

/**
 * @brief 组一帧写进 out，返回帧长。
 * @return 帧长；length 超过上限、payload 为空而 length 非零、out 为空、capacity 不够时返回 0，不写。
 */
std::size_t encode_board_link_frame(std::uint8_t version,
                                    std::uint8_t type,
                                    std::uint16_t sequence,
                                    const std::uint8_t *payload,
                                    std::size_t length,
                                    std::uint8_t *out,
                                    std::size_t capacity) noexcept;

} // namespace protocol

#endif // DRIVER_PROTOCOL_BOARD_LINK_BOARD_LINK_FRAME_HPP
