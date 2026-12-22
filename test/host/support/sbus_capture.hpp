#ifndef SUPPORT_SBUS_CAPTURE_HPP
#define SUPPORT_SBUS_CAPTURE_HPP

#include <cassert>
#include <cstddef>
#include <cstdint>
#include <fstream>
#include <string>
#include <vector>

namespace support
{

/** 线路上连续发出的一段字节：一帧，加上接收机可能附加的填充。 */
using SbusBurst = std::vector<std::uint8_t>;

/** 读 test/data/sbus 的实测数据：每行一段，十六进制。 */
inline std::vector<SbusBurst> load_sbus_capture(const char *path)
{
    std::ifstream file{path};
    assert(file.is_open());
    std::vector<SbusBurst> bursts;
    std::string line;
    while (std::getline(file, line))
    {
        SbusBurst burst;
        for (std::size_t index = 0U; index + 1U < line.size(); index += 2U)
        {
            burst.push_back(static_cast<std::uint8_t>(std::stoul(line.substr(index, 2U), nullptr, 16)));
        }
        assert(burst.size() >= 25U);
        bursts.push_back(burst);
    }
    return bursts;
}

} // namespace support

#endif
