#ifndef UTILS_CRC_CRC32_HPP
#define UTILS_CRC_CRC32_HPP

#include <cstddef>
#include <cstdint>

namespace crc
{

/** CRC-32/ISO-HDLC 的初值。分段计算时第一次传入它。 */
inline constexpr std::uint32_t CRC32_INITIAL{0xFFFFFFFFU};

/**
 * @brief 分段计算 CRC-32/ISO-HDLC：上一步的返回值接上下一段。
 * @param state 上一次 crc32_update 的返回值；第一段传 CRC32_INITIAL
 * @param data 数据缓冲区
 * @param len 数据长度（字节）
 * @return 中间结果；最后一段之后还要异或 0xFFFFFFFF 才是校验值（crc32_calc 就是这么做的）。
 * @note 分段算与一次算的结果相同。data 为空且 len 非零时原样返回 state。
 */
std::uint32_t crc32_update(std::uint32_t state, const std::uint8_t *data, std::size_t len);

/**
 * @brief 计算 CRC-32/ISO-HDLC 校验值（查表法，反射多项式 0xEDB88320）
 * @param data 数据缓冲区
 * @param len  数据长度（字节）
 * @return 32 位 CRC 校验值；data 为空且 len 非零时返回 0
 */
std::uint32_t crc32_calc(const std::uint8_t *data, std::size_t len);

} // namespace crc

#endif
