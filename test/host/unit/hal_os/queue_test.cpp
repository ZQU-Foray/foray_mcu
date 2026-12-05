// hal::os::Queue 的语义，用 platform_mock 的实现验证：
// 先进先出、满与空时的 NO_WAIT 与带超时的等待、环形缓冲回绕后内容不乱、跨线程唤醒、size()。
#include "hal/os/queue.hpp"
#include "mock_os.hpp"

#include <atomic>
#include <cassert>
#include <chrono>
#include <cstdint>
#include <thread>

namespace
{

using hal::os::NO_WAIT;
using hal::os::Queue;
using hal::os::WAIT_FOREVER;

// 构造函数是 constexpr：能定义 constexpr 对象
[[maybe_unused]] constexpr Queue<std::uint8_t, 4U> CONSTANT_INITIALIZED{};

// 元素带填充（1 + 4 字节，按 4 字节对齐后有 3 字节空余），确认按字节拷贝不丢字段
struct Item
{
    std::uint8_t tag;
    float value;
};

Item make_item(std::uint8_t tag)
{
    return Item{tag, static_cast<float>(tag) * 0.5F};
}

void check_item(const Item &item, std::uint8_t tag)
{
    assert(item.tag == tag);
    assert(item.value == make_item(tag).value);
}

// 等到有 count 个线程在阻塞等待里睡下；5 s 真实时间内没等到就失败
void wait_for_sleepers(std::uint32_t count)
{
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds{5};
    while (mock::waiting_count() != count)
    {
        assert(std::chrono::steady_clock::now() < deadline);
        std::this_thread::yield();
    }
}

// 给等待者一段真实时间，让它有机会（错误地）返回
void let_waiter_run()
{
    std::this_thread::sleep_for(std::chrono::milliseconds{20});
}

void init_once_and_uninitialized_operations_fail()
{
    mock::reset();
    Queue<Item, 3U> queue;
    Item item{};
    assert(queue.send(make_item(1U), NO_WAIT) == false); // 没 init 就用
    assert(queue.receive(item, NO_WAIT) == false);
    assert(queue.size() == 0U);

    assert(queue.init());
    assert(!queue.init()); // 第二次
    assert(queue.size() == 0U);
}

void first_in_first_out()
{
    mock::reset();
    Queue<Item, 3U> queue;
    assert(queue.init());

    assert(queue.send(make_item(1U), NO_WAIT));
    assert(queue.send(make_item(2U), NO_WAIT));
    assert(queue.size() == 2U);

    Item item{};
    assert(queue.receive(item, NO_WAIT));
    check_item(item, 1U);
    assert(queue.receive(item, NO_WAIT));
    check_item(item, 2U);
    assert(!queue.receive(item, NO_WAIT));
}

void full_and_empty_without_waiting()
{
    mock::reset();
    Queue<Item, 3U> queue;
    assert(queue.init());

    for (std::uint8_t tag = 1U; tag <= 3U; ++tag)
    {
        assert(queue.send(make_item(tag), NO_WAIT));
    }
    assert(queue.size() == 3U);
    assert(!queue.send(make_item(4U), NO_WAIT)); // 满了

    Item item{};
    for (std::uint8_t tag = 1U; tag <= 3U; ++tag)
    {
        assert(queue.receive(item, NO_WAIT));
        check_item(item, tag);
    }
    assert(!queue.receive(item, NO_WAIT)); // 空了
}

void ring_wraps_and_keeps_contents()
{
    mock::reset();
    Queue<Item, 3U> queue;
    assert(queue.init());

    // 送取各 10 次：环形缓冲回绕了好几圈，内容不能乱
    Item item{};
    for (std::uint8_t round = 0U; round < 10U; ++round)
    {
        assert(queue.send(make_item(static_cast<std::uint8_t>(round + 1U)), NO_WAIT));
        assert(queue.receive(item, NO_WAIT));
        check_item(item, static_cast<std::uint8_t>(round + 1U));
        assert(queue.size() == 0U);
    }
}

void another_thread_wakes_receiver()
{
    mock::reset();
    Queue<Item, 3U> queue;
    assert(queue.init());

    std::atomic<bool> received{false};
    std::thread receiver{[&]()
                         {
                             Item item{};
                             if (queue.receive(item, WAIT_FOREVER))
                             {
                                 assert(item.tag == 9U);
                                 received.store(true);
                             }
                         }};
    wait_for_sleepers(1U);
    assert(!received.load());

    assert(queue.send(make_item(9U), NO_WAIT));
    receiver.join();
    assert(received.load());
    assert(queue.size() == 0U);
}

void send_timeout_follows_test_time()
{
    mock::reset();
    Queue<Item, 1U> queue;
    assert(queue.init());
    assert(queue.send(make_item(1U), NO_WAIT));

    std::atomic<bool> done{false};
    std::atomic<bool> result{true};
    std::thread sender{[&]()
                       {
                           result.store(queue.send(make_item(2U), 1000U));
                           done.store(true);
                       }};
    wait_for_sleepers(1U);

    mock::advance_us(999U); // 差 1 µs
    let_waiter_run();
    assert(!done.load());

    mock::advance_us(1U);
    sender.join();
    assert(!result.load());

    // 取走一个之后又有空位了，再发就不会等
    Item item{};
    assert(queue.receive(item, NO_WAIT));
    assert(queue.send(make_item(2U), NO_WAIT));
}

} // namespace

int main()
{
    init_once_and_uninitialized_operations_fail();
    first_in_first_out();
    full_and_empty_without_waiting();
    ring_wraps_and_keeps_contents();
    another_thread_wakes_receiver();
    send_timeout_follows_test_time();
    return 0;
}
