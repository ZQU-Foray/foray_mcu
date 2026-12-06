// record::Recorder：开始、抽样、录满、中途重来、没有缓冲时不录。
#include "middleware/record/recorder.hpp"

#include <array>
#include <cassert>
#include <cstddef>
#include <cstdint>

namespace
{

struct Sample
{
    std::uint32_t time_us;
    float value;
};

constexpr std::size_t CAPACITY{8U};

void no_request_records_nothing()
{
    record::Recorder<Sample> recorder;
    std::array<Sample, CAPACITY> buffer{};
    recorder.init(buffer.data(), buffer.size());
    for (std::uint32_t index = 0U; index < 10U; ++index)
    {
        recorder.push(Sample{index, static_cast<float>(index)});
    }
    assert(recorder.control().count == 0U);
    assert(recorder.control().sequence == 0U);
}

void records_the_requested_count()
{
    record::Recorder<Sample> recorder;
    std::array<Sample, CAPACITY> buffer{};
    recorder.init(buffer.data(), buffer.size());
    recorder.request(5U, 1U);
    for (std::uint32_t index = 0U; index < 10U; ++index)
    {
        recorder.push(Sample{index, static_cast<float>(index)});
    }
    assert(recorder.control().count == 5U);
    assert(recorder.control().target == 5U);
    assert(recorder.control().sequence == 1U);
    assert(recorder.control().request == 0U); // 读过就清掉
    for (std::uint32_t index = 0U; index < 5U; ++index)
    {
        assert(buffer[index].time_us == index);
    }
}

void request_larger_than_capacity_stops_at_capacity()
{
    record::Recorder<Sample> recorder;
    std::array<Sample, CAPACITY> buffer{};
    recorder.init(buffer.data(), buffer.size());
    recorder.request(100U, 1U);
    for (std::uint32_t index = 0U; index < 50U; ++index)
    {
        recorder.push(Sample{index, 0.0F});
    }
    assert(recorder.control().target == CAPACITY);
    assert(recorder.control().count == CAPACITY);
}

void decimation_samples_every_nth()
{
    record::Recorder<Sample> recorder;
    std::array<Sample, CAPACITY> buffer{};
    recorder.init(buffer.data(), buffer.size());
    recorder.request(3U, 3U);
    for (std::uint32_t index = 0U; index < 9U; ++index)
    {
        recorder.push(Sample{index, 0.0F});
    }
    // 每 3 次 push 录一条：0、3、6
    assert(recorder.control().count == 3U);
    assert(buffer[0].time_us == 0U);
    assert(buffer[1].time_us == 3U);
    assert(buffer[2].time_us == 6U);
}

void zero_decimation_means_every_push()
{
    record::Recorder<Sample> recorder;
    std::array<Sample, CAPACITY> buffer{};
    recorder.init(buffer.data(), buffer.size());
    recorder.request(4U, 0U);
    for (std::uint32_t index = 0U; index < 6U; ++index)
    {
        recorder.push(Sample{index, 0.0F});
    }
    assert(recorder.control().every == 1U);
    assert(recorder.control().count == 4U);
}

void restart_midway_starts_over()
{
    record::Recorder<Sample> recorder;
    std::array<Sample, CAPACITY> buffer{};
    recorder.init(buffer.data(), buffer.size());
    recorder.request(6U, 1U);
    for (std::uint32_t index = 0U; index < 3U; ++index)
    {
        recorder.push(Sample{index, 0.0F});
    }
    assert(recorder.control().count == 3U);
    // 录到一半再请求：从头开始，sequence 加 1
    recorder.request(2U, 2U);
    for (std::uint32_t index = 10U; index < 20U; ++index)
    {
        recorder.push(Sample{index, 0.0F});
    }
    assert(recorder.control().sequence == 2U);
    assert(recorder.control().count == 2U);
    assert(recorder.control().target == 2U);
    assert(buffer[0].time_us == 10U); // 抽样间隔 2：10、12
    assert(buffer[1].time_us == 12U);
}

void without_buffer_nothing_is_recorded()
{
    record::Recorder<Sample> recorder;
    recorder.init(nullptr, CAPACITY);
    recorder.request(3U, 1U);
    for (std::uint32_t index = 0U; index < 5U; ++index)
    {
        recorder.push(Sample{index, 0.0F});
    }
    assert(recorder.control().count == 0U && recorder.control().sequence == 0U);
    // 容量 0 也一样
    std::array<Sample, 1> buffer{};
    recorder.init(buffer.data(), 0U);
    assert(recorder.buffer() == nullptr && recorder.capacity() == 0U);
    recorder.request(3U, 1U);
    recorder.push(Sample{0U, 0.0F});
    assert(recorder.control().count == 0U);
}

void control_is_constexpr_initialized()
{
    // 作全局对象的成员时常量初始化：构造必须 constexpr，否则多出全局构造
    constexpr record::Recorder<Sample> RECORDER{};
    static_assert(RECORDER.capacity() == 0U, "容量默认 0");
    static_assert(RECORDER.control().decimation == 1U, "默认每次 push 都录");
}

} // namespace

int main()
{
    no_request_records_nothing();
    records_the_requested_count();
    request_larger_than_capacity_stops_at_capacity();
    decimation_samples_every_nth();
    zero_decimation_means_every_push();
    restart_midway_starts_over();
    without_buffer_nothing_is_recorded();
    control_is_constexpr_initialized();
    return 0;
}
