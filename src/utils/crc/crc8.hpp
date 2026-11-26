#ifndef UTILS_CRC_CRC8_HPP
#define UTILS_CRC_CRC8_HPP

#include <cstddef>
#include <cstdint>

namespace crc
{

/**
 * @brief 计算 CRC-8 校验值（查表法）
 * @param data 数据缓冲区
 * @param len  数据长度（字节）
 * @return 8 位 CRC 校验值；data 为空且 len 非零时返回 0
 */
uint8_t crc8_calc(const uint8_t *data, size_t len);

/**
 * @brief 计算 CRC-8/MAXIM 校验值（查表法，反射多项式 0x8C，xorout 0x00）
 *
 * 生成多项式 x^8 + x^5 + x^4 + 1（0x31 反射成 0x8C），输入输出都反射；
 * 裁判系统串口协议的帧头校验用这一种，init 由调用方给（协议里是 0xFF）。
 *
 * @param data    数据缓冲区
 * @param len     数据长度（字节）
 * @param initial 初值（协议用 0xFF）
 * @return 8 位 CRC 校验值；data 为空且 len 非零时返回 0
 */
uint8_t crc8_maxim_calc(const uint8_t *data, size_t len, uint8_t initial);

} // namespace crc

#endif
