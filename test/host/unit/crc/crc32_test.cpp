// utils_crc 的 CRC-32/ISO-HDLC：标准 check 值、分段与一次算相同、空缓冲的约定。
#include "utils/crc/crc32.hpp"

#include <array>
#include <cassert>
#include <cstdint>

namespace
{

void matches_standard_check_value()
{
    // CRC 参数目录中 CRC-32/ISO-HDLC 的 check 值：对 ASCII "123456789" 计算
    const std::uint8_t text[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
    assert(crc::crc32_calc(text, sizeof(text)) == 0xCBF43926U);
}

void segmented_matches_one_pass()
{
    std::array<std::uint8_t, 200> data{};
    for (std::size_t index = 0U; index < data.size(); ++index)
    {
        data[index] = static_cast<std::uint8_t>(index * 7U + 3U);
    }
    const std::uint32_t whole = crc::crc32_calc(data.data(), data.size());
    // 分三段：1 + 98 + 101
    std::uint32_t state = crc::CRC32_INITIAL;
    state = crc::crc32_update(state, data.data(), 1U);
    state = crc::crc32_update(state, data.data() + 1U, 98U);
    state = crc::crc32_update(state, data.data() + 99U, 101U);
    assert((state ^ 0xFFFFFFFFU) == whole);
    // 任意切法都对
    std::uint32_t another = crc::CRC32_INITIAL;
    for (std::size_t index = 0U; index < data.size(); ++index)
    {
        another = crc::crc32_update(another, data.data() + index, 1U);
    }
    assert((another ^ 0xFFFFFFFFU) == whole);
}

void empty_input_is_neutral()
{
    assert(crc::crc32_calc(nullptr, 0U) == 0U);
    assert(crc::crc32_calc(nullptr, 1U) == 0U);
    // 分段时空的一段不改变结果
    const std::uint8_t text[] = {'a', 'b', 'c'};
    const std::uint32_t state = crc::crc32_update(crc::CRC32_INITIAL, text, sizeof(text));
    assert(crc::crc32_update(state, nullptr, 0U) == state);
    assert(crc::crc32_update(state, nullptr, 3U) == state);
}

} // namespace

int main()
{
    matches_standard_check_value();
    segmented_matches_one_pass();
    empty_input_is_neutral();
    return 0;
}
