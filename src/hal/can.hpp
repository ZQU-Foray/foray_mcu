#ifndef HAL_CAN_HPP
#define HAL_CAN_HPP

#include "hal/callback.hpp"
#include "hal/os/clock.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

// 硬件契约：Classic CAN 总线。接口由 port 实现，宿主测试由 platform/mock 实现；对象由各板的 board.hpp 给出。

namespace hal::can
{

inline constexpr std::size_t MAX_DATA_LENGTH{8U};

enum class IdentifierType : std::uint8_t
{
    STANDARD = 0U, // 11 位，0x000–0x7FF
    EXTENDED = 1U  // 29 位，0x00000000–0x1FFFFFFF
};

enum class SendResult : std::uint8_t
{
    QUEUED = 0U,           // 已放进硬件发送队列
    QUEUE_FULL = 1U,       // 硬件发送队列已满，这一帧没有发
    NOT_READY = 2U,        // 总线没有启动（hal::init() 失败或还没调用）
    BUS_OFF = 3U,          // 正处于 Bus-Off，等待自动恢复
    INVALID_ARGUMENT = 4U, // 标识符超出范围或长度超过 MAX_DATA_LENGTH
    ERROR = 5U
};
inline constexpr std::size_t SEND_RESULT_COUNT{6U};

enum class ReceiveResult : std::uint8_t
{
    RECEIVED = 0U,
    EMPTY = 1U, // 软件接收队列为空
    NOT_READY = 2U,
    BUS_OFF = 3U, // 队列为空且正处于 Bus-Off
    INVALID_ARGUMENT = 4U,
    ERROR = 5U
};

struct Frame final
{
    std::uint32_t identifier{0U};
    IdentifierType identifier_type{IdentifierType::STANDARD};
    std::uint8_t length{0U};
    std::array<std::uint8_t, MAX_DATA_LENGTH> data{};
    // 接收：帧放进软件接收队列的时刻（在中断里取 hal::os::now_us()）；发送时忽略
    hal::os::Microseconds received_us{0U};
};

/** 计数从 hal::init() 起累计，按 2^32 回绕。 */
struct Statistics final
{
    std::uint32_t rx_dropped_count{0U};             // 软件接收队列满或帧格式不支持而丢弃的帧
    std::uint32_t rx_hardware_loss_event_count{0U}; // 硬件接收 FIFO 溢出的次数（丢了多少帧未知）
    std::uint32_t bus_off_count{0U};                // 进入 Bus-Off 的次数
};

/**
 * @brief 一条 CAN 总线（抽象接口；Classic CAN，最多 8 字节数据）。
 *
 * - 发送：send() 把一帧放进硬件发送队列就返回，不等总线应答；
 * - 接收：port 在中断里把收到的帧放进软件接收队列，接收方用 receive() 取。软件队列只有一个消费者，
 *   所以每条总线只有一个接收方，它在初始化阶段用 claim_receiver() 占住总线；
 * - port 接收全部标准帧与扩展帧（不做硬件过滤），远程帧与 CAN FD 帧丢弃并计入 rx_dropped_count；
 * - 收到的帧带接收时刻 received_us：port 在中断里把帧放进软件队列时写入；
 * - 进入 Bus-Off 后 port 自动发起恢复（按 ISO 11898 等待 128 × 11 个隐性位后重新加入总线），每次计入 bus_off_count。
 *
 * 全部函数都是必选能力。不能拷贝：驱动在构造时拿引用，Config 里存指针。
 */
class Bus
{
  public:
    Bus(const Bus &) = delete;
    Bus &operator=(const Bus &) = delete;

    /**
     * @brief 总线已启动且不在 Bus-Off。
     * @note 任务与框架中断里都能调用，不阻塞。
     */
    [[nodiscard]] virtual bool is_ready() const noexcept = 0;

    /**
     * @brief 占住这条总线的接收：每条总线只有第一次调用成功。
     * @return 已被占用时返回 false。
     * @note 在初始化阶段由接收方调用一次（任务里），成功后才能 receive()。只发不收的一方不用调用。
     */
    [[nodiscard]] virtual bool claim_receiver() noexcept = 0;

    /**
     * @brief 把一帧放进硬件发送队列，不阻塞。
     * @note 在任务里调用；多个任务可以向同一条总线发送（port 用临界区保护硬件队列）。
     */
    [[nodiscard]] virtual SendResult send(const Frame &frame) noexcept = 0;

    /**
     * @brief 从软件接收队列取一帧，不阻塞。
     * @note 只有 claim_receiver() 成功的一方在任务里调用。
     */
    [[nodiscard]] virtual ReceiveResult receive(Frame &frame) noexcept = 0;

    /**
     * @brief 登记接收通知：有帧放进软件接收队列后，在框架中断里调用 callback(context)。
     *        帧仍要用 receive() 取；通知只用来叫醒接收任务（如 Signal::notify()）。
     * @param callback 传 nullptr 取消登记。
     * @return 登记成功返回 true。
     * @note 在任务里调用，一般在初始化阶段。
     */
    [[nodiscard]] virtual bool set_receive_notification(Callback callback, void *context) noexcept = 0;

    /**
     * @brief 读统计计数的一致快照。
     * @note 在任务里调用，不阻塞。
     */
    [[nodiscard]] virtual Statistics statistics() const noexcept = 0;

  protected:
    constexpr Bus() noexcept = default;
    ~Bus() = default; // 非虚析构：对象不经基类删除；虚析构会把 operator delete 与 malloc 链接进固件
};

} // namespace hal::can

#endif // HAL_CAN_HPP
