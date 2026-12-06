#include "utils/crc/crc32.hpp"
#include <array>

namespace crc
{
namespace
{

constexpr uint32_t table_entry(uint32_t value)
{
    for (uint8_t bit = 0; bit < 8; bit++)
    {
        value = (value & 1U) ? static_cast<uint32_t>((value >> 1) ^ 0xEDB88320U) : static_cast<uint32_t>(value >> 1);
    }
    return value;
}

constexpr auto TABLE = []
{
    std::array<uint32_t, 256> table{};
    for (uint16_t i = 0; i < 256; i++)
    {
        table[i] = table_entry(static_cast<uint32_t>(i));
    }
    return table;
}();

} // namespace

uint32_t crc32_update(uint32_t state, const uint8_t *data, size_t len)
{
    if (data == nullptr && len != 0U)
    {
        return state;
    }
    while (len--)
    {
        state = TABLE[(state ^ *data++) & 0xFFU] ^ (state >> 8);
    }
    return state;
}

uint32_t crc32_calc(const uint8_t *data, size_t len)
{
    if (data == nullptr && len != 0U)
    {
        return 0U;
    }
    // init = 0xFFFFFFFF，最后再异或 xorout = 0xFFFFFFFF
    return crc32_update(CRC32_INITIAL, data, len) ^ 0xFFFFFFFFU;
}

} // namespace crc
