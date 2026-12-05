// platform_mock 对 OS 对象误用的检查：每个场景都应该打印原因并 abort()。
// ctest 把被信号终止的进程一律算失败，所以这里接住 SIGABRT 正常退出；
// ctest 按场景各登记一次，用 PASS_REGULAR_EXPRESSION 检查打印的原因（见 test/host/CMakeLists.txt）。
//   mutex_relock：             同一个线程锁两次互斥
//   mutex_unlock_not_owner：   不是持有者放锁
//   mutex_in_critical：        在 CriticalSection 内取互斥
//   queue_receive_in_critical：在 CriticalSection 内收队列
#include "hal/os/critical_section.hpp"
#include "hal/os/mutex.hpp"
#include "hal/os/queue.hpp"
#include "mock_os.hpp"

#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace
{

hal::os::Mutex g_mutex;
hal::os::Queue<std::uint32_t, 2U> g_queue;

void exit_on_abort(int /*signal_number*/)
{
    std::_Exit(EXIT_FAILURE);
}

void mutex_relock()
{
    static_cast<void>(g_mutex.init());
    static_cast<void>(g_mutex.lock(hal::os::WAIT_FOREVER));
    static_cast<void>(g_mutex.lock(hal::os::WAIT_FOREVER)); // 在这里 abort()
}

void mutex_unlock_not_owner()
{
    static_cast<void>(g_mutex.init());
    g_mutex.unlock(); // 在这里 abort()
}

void mutex_in_critical()
{
    static_cast<void>(g_mutex.init());
    const hal::os::CriticalSection section;
    static_cast<void>(g_mutex.lock(hal::os::NO_WAIT)); // 在这里 abort()
}

void queue_receive_in_critical()
{
    static_cast<void>(g_queue.init());
    const hal::os::CriticalSection section;
    std::uint32_t item = 0U;
    static_cast<void>(g_queue.receive(item, hal::os::NO_WAIT)); // 在这里 abort()
}

} // namespace

int main(int argc, char **argv)
{
    if (argc != 2)
    {
        std::fprintf(stderr,
                     "用法：%s mutex_relock|mutex_unlock_not_owner|mutex_in_critical|queue_receive_in_critical\n",
                     argv[0]);
        return 2;
    }
    static_cast<void>(std::signal(SIGABRT, exit_on_abort));
    mock::reset();
    const char *scenario = argv[1];
    if (std::strcmp(scenario, "mutex_relock") == 0)
    {
        mutex_relock();
    }
    else if (std::strcmp(scenario, "mutex_unlock_not_owner") == 0)
    {
        mutex_unlock_not_owner();
    }
    else if (std::strcmp(scenario, "mutex_in_critical") == 0)
    {
        mutex_in_critical();
    }
    else if (std::strcmp(scenario, "queue_receive_in_critical") == 0)
    {
        queue_receive_in_critical();
    }
    else
    {
        std::fprintf(stderr, "未知场景：%s\n", scenario);
        return 2;
    }
    // 走到这里说明误用没有被拦住
    std::fprintf(stderr, "场景 %s 没有 abort()\n", scenario);
    return 0;
}
