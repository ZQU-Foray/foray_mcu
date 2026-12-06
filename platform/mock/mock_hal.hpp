#ifndef PLATFORM_MOCK_MOCK_HAL_HPP
#define PLATFORM_MOCK_MOCK_HAL_HPP

#include "hal/can.hpp"
#include "hal/gpio.hpp"
#include "hal/nvs.hpp"
#include "hal/pwm.hpp"
#include "hal/spi.hpp"
#include "hal/uart.hpp"
#include "hal/usb_cdc.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <mutex>

// hal 外设的替身类：每类外设一个，派生对应的 hal 接口。
// 测试建替身对象（mock::pwm::Channel pwm;），交给被测的驱动或能力，再经替身自己的成员函数注入输入、检查输出。
// 新建的对象就是初始状态，状态各自保存，测试之间不共享。SPI 的设备挂在一条替身总线（mock::spi::Bus）上。
// 全部函数线程安全；模拟中断的函数（trigger_interrupt、inject、complete 等）在调用线程里直接执行登记的回调，
// 不持有替身内部的锁。

namespace mock::can
{

/** 接收队列与发送记录最多保存的帧数，超出时与真实 port 一样丢弃并计数。 */
inline constexpr std::size_t QUEUE_CAPACITY{64U};

/**
 * hal::can::Bus 的替身对象。新建时：已启动、不在 Bus-Off、接收方未占用、队列与发送记录为空、统计为 0、
 * send() 返回 QUEUED。参数检查、结果优先级与 DM-MC02 的 port 一致。全部函数线程安全。
 */
class Bus final : public hal::can::Bus
{
  public:
    Bus() = default; // std::deque 的默认构造可能分配内存

    [[nodiscard]] bool is_ready() const noexcept override;
    [[nodiscard]] bool claim_receiver() noexcept override;
    [[nodiscard]] hal::can::SendResult send(const hal::can::Frame &frame) noexcept override;
    [[nodiscard]] hal::can::ReceiveResult receive(hal::can::Frame &frame) noexcept override;
    [[nodiscard]] bool set_receive_notification(hal::Callback callback, void *context) noexcept override;
    [[nodiscard]] hal::can::Statistics statistics() const noexcept override;

    /** 设置总线是否已启动；未启动时 is_ready() 为 false，send()、空队列的 receive() 返回 NOT_READY。 */
    void set_ready(bool ready) noexcept;

    /** 模拟 Bus-Off：is_ready() 为 false，send() 与空队列的 receive() 返回 BUS_OFF。 */
    void set_bus_off(bool bus_off) noexcept;

    /** 强制 send() 返回 result（如 QUEUE_FULL）。只有 QUEUED 会把帧记进发送记录。 */
    void set_send_result(hal::can::SendResult result) noexcept;

    /**
     * 模拟收到一帧：received_us 写为当时的模拟时刻，放进接收队列，再在调用线程里调用登记的接收通知（不持锁）。
     * 队列满时丢弃、计入 rx_dropped_count，返回 false。
     */
    bool inject(const hal::can::Frame &frame) noexcept;

    /** 便利写法：注入一帧 8 字节的标准帧。 */
    bool inject(std::uint32_t identifier, const std::array<std::uint8_t, 8> &data) noexcept;

    /** 发送记录里的帧数（send() 返回 QUEUED 的帧，按发送顺序）。 */
    [[nodiscard]] std::size_t sent_count() const noexcept;

    /** 取出最早的一条发送记录；没有时返回 false。 */
    bool pop_sent(hal::can::Frame &frame) noexcept;

    /** 最后一次 QUEUED 的帧（不从记录里取出）；从没发过时返回 false。 */
    bool last_sent(hal::can::Frame &frame) const noexcept;

    /** 设置 statistics() 返回的计数（rx_dropped_count 在 inject() 丢帧时还会再加）。 */
    void set_statistics(const hal::can::Statistics &statistics) noexcept;

  private:
    mutable std::mutex mutex_;
    bool ready_{true};
    bool bus_off_{false};
    bool receiver_claimed_{false};
    hal::can::SendResult send_result_{hal::can::SendResult::QUEUED};
    std::deque<hal::can::Frame> received_{};
    std::deque<hal::can::Frame> sent_{};
    bool has_last_sent_{false};
    hal::can::Frame last_sent_{};
    hal::can::Statistics statistics_{};
    hal::Callback notification_{nullptr};
    void *context_{nullptr};
};

} // namespace mock::can

namespace mock::gpio
{

/**
 * hal::gpio::Pin 的替身对象。新建时：电平 LOW、可输出、有外部中断、没有登记回调。
 * 每个对象自己保存状态，测试之间不共享；全部函数线程安全。
 */
class Pin final : public hal::gpio::Pin
{
  public:
    Pin() noexcept = default;

    [[nodiscard]] hal::gpio::Level read() const noexcept override;
    [[nodiscard]] bool write(hal::gpio::Level level) noexcept override;
    [[nodiscard]] bool toggle() noexcept override;
    [[nodiscard]] bool set_interrupt(hal::Callback callback, void *context) noexcept override;

    /** 设置引脚能力，用来模拟板上只能输入或没有中断线的引脚。 */
    void set_capabilities(bool output, bool interrupt) noexcept;

    /** 设置输入电平（read() 读到的值）。 */
    void set_level(hal::gpio::Level level) noexcept;

    /** 当前电平：write()、toggle() 或 set_level() 最后设定的值。 */
    [[nodiscard]] hal::gpio::Level level() const noexcept;

    /** write() 与 toggle() 成功的次数。 */
    [[nodiscard]] std::uint32_t write_count() const noexcept;

    /** 模拟一次外部中断：在调用线程里调用登记的回调（不持锁）。没有登记时返回 false。 */
    bool trigger_interrupt() noexcept;

  private:
    mutable std::mutex mutex_;
    hal::gpio::Level level_{hal::gpio::Level::LOW};
    bool output_{true};
    bool interrupt_{true};
    std::uint32_t write_count_{0U};
    hal::Callback callback_{nullptr};
    void *context_{nullptr};
};

} // namespace mock::gpio

namespace mock::nvs
{

/** 区的大小与最小写对齐：4 KB、32 B（128 条记录，测试里能很快写满、触发压缩）。 */
inline constexpr std::size_t REGION_SIZE{4096U};
inline constexpr std::size_t WRITE_GRANULARITY{32U};

/**
 * hal::nvs::Region 的替身对象。新建时：擦除态（0xFF）、可用、写/擦结果正常、不忙、计数为 0。
 * 参数检查与 DM-MC02 的 port 一致：只能写在擦除态上、按 32 B 对齐、擦除是整区。全部函数线程安全。
 * 能模拟"存储器忙"（后台编程）与"别的调用占着芯片"，用来测重试路径。
 */
class Region final : public hal::nvs::Region
{
  public:
    Region() noexcept;

    [[nodiscard]] std::size_t size() const noexcept override;
    [[nodiscard]] std::size_t write_granularity() const noexcept override;
    [[nodiscard]] bool busy() const noexcept override;
    [[nodiscard]] hal::nvs::Result
    read(std::size_t offset, std::uint8_t *data, std::size_t length) const noexcept override;
    [[nodiscard]] hal::nvs::Result
    write(std::size_t offset, const std::uint8_t *data, std::size_t length) noexcept override;
    [[nodiscard]] hal::nvs::Result erase() noexcept override;

    /** 设置区是否可用；不可用时 read()/write()/erase() 返回 NOT_READY，busy() 为 false。 */
    void set_ready(bool ready) noexcept;

    /** 强制 write()/erase() 的返回值（OK = 正常执行；NOT_ERASED 只影响写检查之前）。 */
    void set_write_result(hal::nvs::Result result) noexcept;
    void set_erase_result(hal::nvs::Result result) noexcept;

    /**
     * @brief 之后每次成功的 write()，让接下来 polls 次 busy()/read()/write()/erase() 看到"忙"（模拟后台编程）。
     * @note 默认 0：写完立即空闲。看到"忙"一次就消耗一次计数；erase() 例外，遇到"编程中"时清掉计数再擦，
     *       相当于等它完成。
     */
    void set_program_polls(std::size_t polls) noexcept;

    /** 一直忙（模拟别的调用占着芯片），直到 force_busy(false)。erase() 在这时返回 BUSY。 */
    void force_busy(bool busy) noexcept;

    /** read()、write()、erase() 返回过 BUSY 的次数。 */
    [[nodiscard]] std::size_t busy_count() const noexcept;

    [[nodiscard]] std::size_t write_count() const noexcept;
    [[nodiscard]] std::size_t erase_count() const noexcept;

    /** offset 起 length 字节是否都是 0xFF（越界返回 false）。 */
    [[nodiscard]] bool is_erased(std::size_t offset, std::size_t length) const noexcept;

    /** 直接改一个字节：模拟位翻转、写到一半掉电。 */
    void poke(std::size_t offset, std::uint8_t value) noexcept;
    [[nodiscard]] std::uint8_t peek(std::size_t offset) const noexcept;

  private:
    /** 调用方持有 mutex_：答一次"忙"就消耗一次编程计数。 */
    [[nodiscard]] bool consume_busy() const noexcept;

    mutable std::mutex mutex_;
    bool ready_{true};
    hal::nvs::Result write_result_{hal::nvs::Result::OK}; // OK：正常写；其他：直接返回它
    hal::nvs::Result erase_result_{hal::nvs::Result::OK};
    std::size_t program_polls_{0U};        // 每次成功写之后要"忙"几次
    mutable std::size_t program_left_{0U}; // 还剩几次（busy() 是 const，计数用 mutable）
    bool forced_busy_{false};
    mutable std::size_t busy_count_{0U};
    std::size_t write_count_{0U};
    std::size_t erase_count_{0U};
    std::array<std::uint8_t, REGION_SIZE> bytes_{};
};

} // namespace mock::nvs

namespace mock::pwm
{

struct Output
{
    std::uint32_t frequency_hz;  // 最后一次 set() 的频率，从没 set() 过为 0
    std::uint16_t duty_permille; // 当前占空比，off() 之后为 0
    std::uint32_t set_count;     // set() 与 off() 成功的次数
};

/**
 * hal::pwm::Channel 的替身对象。新建时：已启动（is_ready() 为 true）、频率与占空比为 0。
 * 参数检查与 DM-MC02 的 port 一致，频率上限不检查。全部函数线程安全。
 */
class Channel final : public hal::pwm::Channel
{
  public:
    Channel() noexcept = default;

    [[nodiscard]] bool is_ready() const noexcept override;
    [[nodiscard]] hal::pwm::Result set(std::uint32_t frequency_hz, std::uint16_t duty_permille) noexcept override;
    [[nodiscard]] hal::pwm::Result off() noexcept override;

    /** 设置通道是否已启动；未启动时 set()、off() 返回 NOT_READY。 */
    void set_ready(bool ready) noexcept;

    [[nodiscard]] Output output() const noexcept;

  private:
    mutable std::mutex mutex_;
    bool ready_{true};
    Output output_{0U, 0U, 0U};
};

} // namespace mock::pwm

namespace mock::spi
{

class Device;

/**
 * 设备应答：替身在事务完成时调用它，由测试扮演设备——读 transmit、写 receive（各 length 字节）。
 * 阻塞事务在 transmit()/transfer() 里调用；异步事务在 Bus::complete() 里、回调之前调用。只发送的事务 receive 为空。
 */
using Responder = void (*)(void *context, const std::uint8_t *transmit, std::uint8_t *receive, std::size_t length);

/**
 * 一条替身 SPI 总线：总线上同时只能有一个异步事务，进行中时总线上的设备都得到 BUSY。
 * 设备在构造时挂到总线上；总线与它上面的设备共用一把锁。新建时没有进行中的事务、关闭立即完成模式。
 */
class Bus final
{
  public:
    Bus() noexcept = default;
    Bus(const Bus &) = delete;
    Bus &operator=(const Bus &) = delete;

    /** 立即完成模式：异步事务在 start_* 返回之前就完成并调用回调（模拟 DMA 完成中断抢在调用方之前）。 */
    void set_complete_immediately(bool enabled) noexcept;

    /** 有没有进行中的异步事务。 */
    [[nodiscard]] bool busy() const noexcept;

    /** 进行中的异步事务所属的设备；没有时为 nullptr。 */
    [[nodiscard]] const Device *active_device() const noexcept;

    /**
     * 结束进行中的异步事务：成功时调用应答函数、把数据拷进调用方的接收缓冲区，async_result() 变为 COMPLETED；
     * error 为 true 时不调用应答函数，结果为 ERROR。然后在调用线程里调用登记的回调（不持锁）。
     * 没有进行中的事务时返回 false。
     */
    bool complete(bool error = false) noexcept;

  private:
    friend class Device;

    struct Pending
    {
        Device *device{nullptr}; // 为空：没有进行中的事务
        std::array<std::uint8_t, hal::spi::MAX_ASYNC_LENGTH> transmit{};
        std::uint8_t *receive{nullptr};
        std::size_t length{0U};
        hal::Callback callback{nullptr};
        void *context{nullptr};
    };

    mutable std::mutex mutex_;
    Pending pending_{};
    bool complete_immediately_{false};
};

/**
 * hal::spi::Device 的替身对象，挂在一条替身总线上（总线要比设备活得久）。新建时：已初始化、支持异步与全双工、
 * 没有应答函数（接收全 0）、async_result() 为 NOT_READY。参数检查与结果优先级与 DM-MC02 的 port 一致：
 * 参数 → 初始化 → 总线占用 → 能力。全部函数线程安全。
 */
class Device final : public hal::spi::Device
{
  public:
    explicit Device(Bus &bus) noexcept : bus_{bus} {}

    [[nodiscard]] bool is_ready() const noexcept override;
    [[nodiscard]] hal::spi::Result
    transmit(const std::uint8_t *data, std::size_t length, hal::os::Microseconds timeout) noexcept override;
    [[nodiscard]] hal::spi::Result transfer(const std::uint8_t *transmit_data,
                                            std::uint8_t *receive_data,
                                            std::size_t length,
                                            hal::os::Microseconds timeout) noexcept override;
    [[nodiscard]] hal::spi::Result start_transmit(const std::uint8_t *data,
                                                  std::size_t length,
                                                  hal::Callback callback,
                                                  void *context) noexcept override;
    [[nodiscard]] hal::spi::Result start_transfer(const std::uint8_t *transmit_data,
                                                  std::uint8_t *receive_data,
                                                  std::size_t length,
                                                  hal::Callback callback,
                                                  void *context) noexcept override;
    [[nodiscard]] hal::spi::Result async_result() const noexcept override;

    /** 设置能力：未初始化时返回 NOT_READY；不支持异步或全双工的操作返回 UNSUPPORTED。 */
    void set_capabilities(bool ready, bool async, bool transfer) noexcept;

    void set_responder(Responder responder, void *context) noexcept;

    /** 开始过的事务数（阻塞与异步，不含被拒绝的）。 */
    [[nodiscard]] std::uint32_t transaction_count() const noexcept;

    /** 最后一次事务发出的字节（最多 hal::spi::MAX_ASYNC_LENGTH 个）；返回字节数。 */
    std::size_t last_transmit(std::uint8_t *data, std::size_t capacity) const noexcept;

  private:
    friend class Bus;

    [[nodiscard]] hal::spi::Result admit(bool async, bool transfer) const noexcept;
    void record_transmit(const std::uint8_t *data, std::size_t length) noexcept;
    [[nodiscard]] hal::spi::Result
    blocking(const std::uint8_t *transmit_data, std::uint8_t *receive_data, std::size_t length, bool transfer) noexcept;
    [[nodiscard]] hal::spi::Result start(const std::uint8_t *transmit_data,
                                         std::uint8_t *receive_data,
                                         std::size_t length,
                                         bool transfer,
                                         hal::Callback callback,
                                         void *context) noexcept;

    Bus &bus_; // 以下状态由 bus_ 的锁保护
    bool ready_{true};
    bool async_{true};
    bool transfer_{true};
    Responder responder_{nullptr};
    void *responder_context_{nullptr};
    hal::spi::Result result_{hal::spi::Result::NOT_READY};
    std::uint32_t transaction_count_{0U};
    std::array<std::uint8_t, hal::spi::MAX_ASYNC_LENGTH> last_transmit_{};
    std::size_t last_transmit_length_{0U};
};

} // namespace mock::spi

namespace mock::uart
{

/** 软件接收队列的容量（字节），超出时与真实 port 一样丢弃并计数。 */
inline constexpr std::size_t QUEUE_CAPACITY{256U};

/**
 * hal::uart::Port 的替身对象。新建时：已启动、可发送、队列与发送记录为空、没有进行中的发送、统计为 0、
 * 没有登记通知。参数检查与结果优先级与 DM-MC02 的 port 一致。全部函数线程安全；通知在调用线程里调用（不持锁）。
 */
class Port final : public hal::uart::Port
{
  public:
    Port() = default; // std::deque 的默认构造可能分配内存

    [[nodiscard]] bool is_ready() const noexcept override;
    [[nodiscard]] std::size_t read(std::uint8_t *data, std::size_t capacity) noexcept override;
    [[nodiscard]] hal::uart::WriteResult write(const std::uint8_t *data, std::size_t length) noexcept override;
    [[nodiscard]] bool set_receive_notification(hal::Callback callback, void *context) noexcept override;
    [[nodiscard]] bool set_write_notification(hal::Callback callback, void *context) noexcept override;
    [[nodiscard]] hal::uart::Statistics statistics() const noexcept override;

    /** 设置能力：未启动时 is_ready() 为 false、write() 返回 NOT_READY；不可发送时 write() 返回 UNSUPPORTED。 */
    void set_capabilities(bool ready, bool writable) noexcept;

    /** 模拟收到字节：放进接收队列（满了丢弃并计数），收下了至少一个字节就调用接收通知。返回收下的字节数。 */
    std::size_t inject(const std::uint8_t *data, std::size_t length) noexcept;

    /** 有没有进行中的发送（write() 返回 STARTED 之后、complete_write() 之前）。 */
    [[nodiscard]] bool write_pending() const noexcept;

    /** 结束进行中的发送并调用发送通知：成功计入 transmitted_byte_count，error 为 true 时计入 transmit_failure_count。 */
    bool complete_write(bool error = false) noexcept;

    /** 取出已开始发送的字节（按顺序），返回字节数。 */
    std::size_t take_written(std::uint8_t *data, std::size_t capacity) noexcept;

  private:
    mutable std::mutex mutex_;
    bool ready_{true};
    bool writable_{true};
    std::deque<std::uint8_t> received_{};
    std::deque<std::uint8_t> written_{};
    bool write_pending_{false};
    std::size_t pending_length_{0U};
    hal::uart::Statistics statistics_{};
    hal::Callback receive_notification_{nullptr};
    void *receive_context_{nullptr};
    hal::Callback write_notification_{nullptr};
    void *write_context_{nullptr};
};

} // namespace mock::uart

namespace mock::usb_cdc
{

/** 软件接收队列的容量（字节），超出时与真实 port 一样丢弃并计数。 */
inline constexpr std::size_t QUEUE_CAPACITY{4096U};

/**
 * hal::usb_cdc::Port 的替身对象。新建时：已初始化、未连接、队列与发送记录为空、没有进行中的发送、统计为 0、
 * 没有登记通知。参数检查与结果优先级与 DM-MC02 的 port 一致。全部函数线程安全；通知在调用线程里调用（不持锁）。
 */
class Port final : public hal::usb_cdc::Port
{
  public:
    Port() = default; // std::deque 的默认构造可能分配内存

    [[nodiscard]] bool is_ready() const noexcept override;
    [[nodiscard]] bool is_connected() const noexcept override;
    [[nodiscard]] std::size_t read(std::uint8_t *data, std::size_t capacity) noexcept override;
    [[nodiscard]] hal::usb_cdc::WriteResult write(const std::uint8_t *data, std::size_t length) noexcept override;
    [[nodiscard]] bool set_receive_notification(hal::Callback callback, void *context) noexcept override;
    [[nodiscard]] bool set_write_notification(hal::Callback callback, void *context) noexcept override;
    [[nodiscard]] hal::usb_cdc::Statistics statistics() const noexcept override;

    /**
     * 模拟主机打开或关闭端口。连上：清空接收队列、计入 connection_count；断开：清空接收队列、计入
     * disconnection_count，进行中的发送算失败并调用发送通知。
     */
    void set_connected(bool connected) noexcept;

    /** 模拟收到字节（只在连上时收下）：放进接收队列（满了丢弃并计数），收下了就调用接收通知。返回收下的字节数。 */
    std::size_t inject(const std::uint8_t *data, std::size_t length) noexcept;

    /** 有没有进行中的发送（write() 返回 STARTED 之后、complete_write() 之前）。 */
    [[nodiscard]] bool write_pending() const noexcept;

    /** 结束进行中的发送并调用发送通知（同 mock::uart::Port::complete_write()）。 */
    bool complete_write(bool error = false) noexcept;

    /** 取出已开始发送的字节（按顺序），返回字节数。 */
    std::size_t take_written(std::uint8_t *data, std::size_t capacity) noexcept;

  private:
    mutable std::mutex mutex_;
    bool connected_{false};
    std::deque<std::uint8_t> received_{};
    std::deque<std::uint8_t> written_{};
    bool write_pending_{false};
    std::size_t pending_length_{0U};
    hal::usb_cdc::Statistics statistics_{};
    hal::Callback receive_notification_{nullptr};
    void *receive_context_{nullptr};
    hal::Callback write_notification_{nullptr};
    void *write_context_{nullptr};
};

} // namespace mock::usb_cdc

#endif // PLATFORM_MOCK_MOCK_HAL_HPP
