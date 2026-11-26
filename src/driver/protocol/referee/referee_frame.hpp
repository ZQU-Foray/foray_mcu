#ifndef DRIVER_PROTOCOL_REFEREE_REFEREE_FRAME_HPP
#define DRIVER_PROTOCOL_REFEREE_REFEREE_FRAME_HPP

#include "driver/protocol/referee/referee_commands.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

// 裁判系统串口协议的帧层：SOF 0xA5、data_length（小端）、seq、CRC8 帧头，
// 命令码、数据段，最后是 CRC16 帧尾（低字节在前）。
// 只处理内存里的字节：不碰外设、不分配内存、不阻塞，任务与宿主测试里都能用；
// 对象不是线程安全的，一个对象只归一个任务。

namespace protocol
{

/**
 * @brief 从连续的字节流里定界帧（半帧、粘包、噪声、假同步都能恢复）。
 *
 * 用法：把读到的字节 push() 进来，再循环 pop() 取帧，直到返回 false。
 * 帧被拒时丢 1 字节重新找 SOF；CRC 正确但命令未知的帧整帧丢掉，只计数。
 */
class RefereeFrameParser final
{
  public:
    static constexpr std::uint8_t START_BYTE{0xA5U};
    static constexpr std::size_t HEADER_SIZE{5U}; // SOF、data_length（2）、seq、CRC8
    static constexpr std::size_t COMMAND_SIZE{2U};
    static constexpr std::size_t TAIL_SIZE{2U}; // CRC16
    static constexpr std::size_t MAX_DATA_LENGTH{REFEREE_MAXIMUM_DATA_LENGTH};
    static constexpr std::size_t MAX_FRAME_SIZE{HEADER_SIZE + COMMAND_SIZE + MAX_DATA_LENGTH + TAIL_SIZE};

    /** 一帧：数据段拷进 data，长度由 data_length 给出（其余字节为 0）。 */
    struct Frame final
    {
        std::uint8_t sequence{0U};
        RefereeCommand command{RefereeCommand::GAME_STATUS};
        std::uint16_t data_length{0U};
        std::array<std::uint8_t, MAX_DATA_LENGTH> data{};
    };

    /** 计数从 reset() 起累计，按 2^32 回绕。 */
    struct Statistics final
    {
        std::uint32_t received_bytes{0U};    // push() 接受的字节
        std::uint32_t discarded_bytes{0U};   // 重新同步时丢掉的字节
        std::uint32_t overflow_bytes{0U};    // 缓冲满而丢掉的字节（正常使用不会发生）
        std::uint32_t accepted_frames{0U};   // 通过全部校验、长度与命令都合法的帧
        std::uint32_t rejected_crc8{0U};     // 帧头 CRC8 不符
        std::uint32_t rejected_crc16{0U};    // 帧尾 CRC16 不符
        std::uint32_t rejected_length{0U};   // 数据段长度越界或与命令不符
        std::uint32_t unknown_commands{0U};  // CRC 正确但命令不在表里
    };

    RefereeFrameParser() = default;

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

    std::array<std::uint8_t, MAX_FRAME_SIZE> buffer_{};
    std::size_t head_{0U}; // 有效字节从 head_ 到 tail_
    std::size_t tail_{0U};
    Statistics statistics_{};
};

} // namespace protocol

#endif // DRIVER_PROTOCOL_REFEREE_REFEREE_FRAME_HPP
