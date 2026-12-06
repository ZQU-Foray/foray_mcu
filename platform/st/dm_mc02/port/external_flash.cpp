// 外部 Flash（OCTOSPI2，8 MB）上的一块区：hal::nvs 的实现。
// 只走间接模式与单线命令（1-1-1，24 位地址）：快速读 0Bh（8 个空周期）、写使能 06h、页编程 02h、
// 64 KB 块擦除 D8h、读状态 05h、读 JEDEC ID 9Fh、软复位 66h 再 99h。
// OCTOSPI2 的内核时钟是 D1HCLK 240 MHz、ClockPrescaler 2（生成区），SCK 120 MHz：W25Q 的普通读 03h
// 只到 50 MHz，所以读用 0Bh。生成区不改。
//
// 不等待：发出页编程后立即返回，芯片在后台编程；OCTOSPI 的自动轮询（等状态寄存器 1 的 WIP 清零）
// 在中断里清掉"编程中"。几个区共用一颗芯片：在临界区里抢"正在用"标志，抢不到或芯片在编程就返回 BUSY，
// 不用互斥量（boot_init() 里还不能用 OS 对象，高优先级任务也不该被低优先级的保存拖住）。
//
// 覆盖 HAL 弱符号的回调写在文件末尾：本文件 include octospi.h，它带进 HAL 头，回调的定义因此是 C 符号。
#include "hal/nvs.hpp"

#include "hal/os/clock.hpp"
#include "hal/os/critical_section.hpp"
#include "octospi.h" // hospi2；带进 stm32h7xx_hal.h
#include "peripherals.hpp"

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>

namespace port::nvs
{

/**
 * @brief 外部 Flash 的诊断：调试器与 bringup_probe.py 读。
 * @note 计数在中断与任务里都会写，偶尔少计一次不要紧，所以不用临界区。
 */
struct ExternalFlashDiagnostics
{
    // 9Fh 读到的三个字节。写成三个标量而不是数组：bringup_probe.py 按字段名逐个读出，
    // std::array 的元素在调试信息里是一个整体（_M_elems），读不出里面的字节。
    std::uint8_t jedec_manufacturer; // 厂商（W25Q 是 0xEF）
    std::uint8_t jedec_type;         // 类型（W25Q64JV 是 0x40）
    std::uint8_t jedec_capacity;     // 容量：2^n 字节（W25Q64JV 是 0x17，即 8 MB）
    std::uint8_t status_1;           // 05h：位 0 WIP，位 2–6 块保护
    std::uint8_t status_2;           // 35h：位 1 QE
    std::uint8_t status_3;           // 15h
    bool ready;                      // ID 合理，三个区可用
    std::uint32_t programs;          // 发出的页编程
    std::uint32_t last_program_us;   // 发出到中断报完成
    std::uint32_t max_program_us;
    std::uint32_t block_erases;  // 64 KB 块
    std::uint32_t last_erase_us; // 一个块
    std::uint32_t max_erase_us;
    std::uint32_t busy_returns; // 返回 BUSY 的次数
    std::uint32_t errors;       // HAL 调用失败、错误中断
    std::uint32_t timeouts;     // 自动轮询超时被放弃、启动期等不到芯片
};

ExternalFlashDiagnostics g_external_flash{};

} // namespace port::nvs

namespace
{

// 芯片：W25Q64JV 一类，8 MB。上板读到 JEDEC ID 后再核对型号。
constexpr std::uint32_t CHIP_SIZE{8U * 1024U * 1024U}; // 不用 FLASH_SIZE：HAL 的头里有同名宏
constexpr std::uint32_t PAGE_SIZE{256U};
constexpr std::uint32_t BLOCK_SIZE{64U * 1024U};
constexpr std::size_t WRITE_GRANULARITY{32U};
constexpr std::uint32_t HAL_TIMEOUT_MS{10U};
constexpr std::uint32_t ERASE_TIMEOUT_MS{3000U};                 // 64 KB 块擦除手册最长约 2 s
constexpr hal::os::Microseconds PROGRAM_TIMEOUT_US{20000U};      // 页编程手册最长约 3 ms
constexpr hal::os::Microseconds ERASE_WAIT_TIMEOUT_US{2500000U}; // 上一次擦除最长约 2 s
constexpr hal::os::Microseconds WAIT_SLICE_US{100U};             // 等 WIP 时两次读状态之间
constexpr hal::os::Microseconds RESET_WAIT_US{50U};              // tRST 约 30 µs
constexpr std::uint32_t READ_DUMMY_CYCLES{8U};
constexpr std::uint32_t POLLING_INTERVAL{0x20U}; // 两次轮询之间的时钟数，片选拉高约 0.27 µs
constexpr std::uint8_t ERASED_BYTE{0xFFU};

// 命令
constexpr std::uint8_t READ_FAST{0x0BU};
constexpr std::uint8_t WRITE_ENABLE{0x06U};
constexpr std::uint8_t PAGE_PROGRAM{0x02U};
constexpr std::uint8_t BLOCK_ERASE_64_KB{0xD8U};
constexpr std::uint8_t READ_STATUS_1{0x05U};
constexpr std::uint8_t READ_STATUS_2{0x35U};
constexpr std::uint8_t READ_STATUS_3{0x15U};
constexpr std::uint8_t READ_JEDEC_ID{0x9FU};
constexpr std::uint8_t RESET_ENABLE{0x66U};
constexpr std::uint8_t RESET_DEVICE{0x99U}; // 不用 RESET：HAL 的头里是 FlagStatus 的枚举值
constexpr std::uint8_t STATUS_1_WIP{0x01U};

struct Span
{
    std::uint32_t base;
    std::uint32_t size;
};

// 序号就是 board.hpp 里 ExternalRegion 的构造参数
constexpr std::array<Span, 3> REGIONS{{
    {0x000000U, 0x20000U}, // 0：NVS_BIAS
    {0x020000U, 0x20000U}, // 1：NVS_PARAM
    {0x7F0000U, 0x10000U}, // 2：NVS_TEST
}};

// 每个区的 base、size 都是 64 KB 块的整数倍，不超出芯片，互不重叠
constexpr bool regions_valid() noexcept
{
    for (std::size_t first = 0U; first < REGIONS.size(); ++first)
    {
        const Span &span = REGIONS[first];
        if (span.size == 0U || (span.base % BLOCK_SIZE) != 0U || (span.size % BLOCK_SIZE) != 0U ||
            span.base > CHIP_SIZE || span.size > CHIP_SIZE - span.base)
        {
            return false;
        }
        for (std::size_t second = first + 1U; second < REGIONS.size(); ++second)
        {
            const Span &other = REGIONS[second];
            if (span.base < other.base + other.size && other.base < span.base + span.size)
            {
                return false;
            }
        }
    }
    return true;
}
static_assert(regions_valid(), "外部 Flash 的区要按 64 KB 块对齐、不越界、不重叠");

std::atomic<bool> g_in_use{false};      // 一次调用正在用 OCTOSPI：临界区里抢
std::atomic<bool> g_programming{false}; // 页编程已发出，等自动轮询的中断
hal::os::Microseconds g_program_started_us{0U};

using hal::nvs::Result;

OSPI_RegularCmdTypeDef base_command(std::uint32_t instruction) noexcept
{
    OSPI_RegularCmdTypeDef command{};
    command.OperationType = HAL_OSPI_OPTYPE_COMMON_CFG;
    command.FlashId = HAL_OSPI_FLASH_ID_1;
    command.Instruction = instruction;
    command.InstructionMode = HAL_OSPI_INSTRUCTION_1_LINE;
    command.InstructionSize = HAL_OSPI_INSTRUCTION_8_BITS;
    command.InstructionDtrMode = HAL_OSPI_INSTRUCTION_DTR_DISABLE;
    command.AddressMode = HAL_OSPI_ADDRESS_NONE;
    command.AddressSize = HAL_OSPI_ADDRESS_24_BITS;
    command.AddressDtrMode = HAL_OSPI_ADDRESS_DTR_DISABLE;
    command.AlternateBytesMode = HAL_OSPI_ALTERNATE_BYTES_NONE;
    command.AlternateBytesSize = HAL_OSPI_ALTERNATE_BYTES_8_BITS;
    command.AlternateBytesDtrMode = HAL_OSPI_ALTERNATE_BYTES_DTR_DISABLE;
    command.DataMode = HAL_OSPI_DATA_NONE;
    command.DataDtrMode = HAL_OSPI_DATA_DTR_DISABLE;
    command.DummyCycles = 0U;
    command.DQSMode = HAL_OSPI_DQS_DISABLE;
    command.SIOOMode = HAL_OSPI_SIOO_INST_EVERY_CMD;
    return command;
}

bool send_command(OSPI_RegularCmdTypeDef command) noexcept
{
    return HAL_OSPI_Command(&hospi2, &command, HAL_TIMEOUT_MS) == HAL_OK;
}

Result flash_read(std::uint32_t address, std::uint8_t *data, std::uint32_t length) noexcept
{
    OSPI_RegularCmdTypeDef command = base_command(READ_FAST);
    command.AddressMode = HAL_OSPI_ADDRESS_1_LINE;
    command.Address = address;
    command.DataMode = HAL_OSPI_DATA_1_LINE;
    command.NbData = length;
    command.DummyCycles = READ_DUMMY_CYCLES;
    if (!send_command(command))
    {
        return Result::ERROR;
    }
    if (HAL_OSPI_Receive(&hospi2, data, HAL_TIMEOUT_MS) != HAL_OK)
    {
        return Result::ERROR;
    }
    return Result::OK;
}

bool read_jedec_id(port::nvs::ExternalFlashDiagnostics &diagnostics) noexcept
{
    std::array<std::uint8_t, 3> identifier{};
    OSPI_RegularCmdTypeDef command = base_command(READ_JEDEC_ID);
    command.DataMode = HAL_OSPI_DATA_1_LINE;
    command.NbData = static_cast<std::uint32_t>(identifier.size());
    if (!send_command(command))
    {
        return false;
    }
    if (HAL_OSPI_Receive(&hospi2, identifier.data(), HAL_TIMEOUT_MS) != HAL_OK)
    {
        return false;
    }
    diagnostics.jedec_manufacturer = identifier[0];
    diagnostics.jedec_type = identifier[1];
    diagnostics.jedec_capacity = identifier[2];
    return true;
}

bool read_status(std::uint8_t instruction, std::uint8_t &status) noexcept
{
    OSPI_RegularCmdTypeDef command = base_command(instruction);
    command.DataMode = HAL_OSPI_DATA_1_LINE;
    command.NbData = 1U;
    std::uint8_t value = 0U;
    if (!send_command(command))
    {
        return false;
    }
    if (HAL_OSPI_Receive(&hospi2, &value, HAL_TIMEOUT_MS) != HAL_OK)
    {
        return false;
    }
    status = value;
    return true;
}

bool write_enable() noexcept
{
    return send_command(base_command(WRITE_ENABLE));
}

bool page_program(std::uint32_t address, const std::uint8_t *data, std::uint32_t length) noexcept
{
    OSPI_RegularCmdTypeDef command = base_command(PAGE_PROGRAM);
    command.AddressMode = HAL_OSPI_ADDRESS_1_LINE;
    command.Address = address;
    command.DataMode = HAL_OSPI_DATA_1_LINE;
    command.NbData = length;
    if (!send_command(command))
    {
        return false;
    }
    // HAL 不改发送缓冲，只是原型没写 const
    return HAL_OSPI_Transmit(&hospi2, const_cast<std::uint8_t *>(data), HAL_TIMEOUT_MS) == HAL_OK;
}

bool block_erase(std::uint32_t address) noexcept
{
    OSPI_RegularCmdTypeDef command = base_command(BLOCK_ERASE_64_KB);
    command.AddressMode = HAL_OSPI_ADDRESS_1_LINE;
    command.Address = address;
    return send_command(command);
}

// 自动轮询：读状态 1，等 WIP（位 0）清零。命令配置先发给 OCTOSPI，自动轮询只配比较与间隔。
OSPI_RegularCmdTypeDef status_polling_command() noexcept
{
    OSPI_RegularCmdTypeDef command = base_command(READ_STATUS_1);
    command.DataMode = HAL_OSPI_DATA_1_LINE;
    command.NbData = 1U;
    return command;
}

OSPI_AutoPollingTypeDef status_polling() noexcept
{
    OSPI_AutoPollingTypeDef polling{};
    polling.Match = 0U;
    polling.Mask = STATUS_1_WIP;
    polling.MatchMode = HAL_OSPI_MATCH_MODE_AND;
    polling.AutomaticStop = HAL_OSPI_AUTOMATIC_STOP_ENABLE;
    polling.Interval = POLLING_INTERVAL;
    return polling;
}

bool claim() noexcept
{
    const hal::os::CriticalSection lock;
    if (g_in_use.load(std::memory_order_relaxed) || g_programming.load(std::memory_order_relaxed))
    {
        return false;
    }
    g_in_use.store(true, std::memory_order_relaxed);
    return true;
}

void release() noexcept
{
    g_in_use.store(false, std::memory_order_release);
}

// 自动轮询一直没报完成（芯片不应答、中断丢了）：放弃这次轮询，后面的调用照常。
// 这一次写的内容是否完整由记录层的 CRC 判断。
// 临界区里只碰标志，不调 HAL：HAL 的超时靠 TIM1 中断计时，临界区会把它挡住。
void recover_if_stuck() noexcept
{
    if (!g_programming.load(std::memory_order_acquire) ||
        !hal::os::has_elapsed(g_program_started_us, PROGRAM_TIMEOUT_US))
    {
        return;
    }
    {
        const hal::os::CriticalSection lock;
        if (g_in_use.load(std::memory_order_relaxed))
        {
            return;
        }
        g_in_use.store(true, std::memory_order_relaxed);
    }
    (void)HAL_OSPI_Abort(&hospi2); // 不在临界区里调：HAL 的超时靠 TIM1 中断计时，临界区会把它挡住
    g_programming.store(false, std::memory_order_release);
    ++port::nvs::g_external_flash.timeouts;
    release();
}

// 上一次复位前可能停在擦除里（最长约 2 s）：WIP 清零之前发的命令都不算数。
bool wait_until_wip_clear() noexcept
{
    const hal::os::Microseconds started = hal::os::now_us();
    for (;;)
    {
        std::uint8_t status = 0U;
        if (!read_status(READ_STATUS_1, status))
        {
            return false;
        }
        if ((status & STATUS_1_WIP) == 0U)
        {
            return true;
        }
        if (hal::os::has_elapsed(started, ERASE_WAIT_TIMEOUT_US))
        {
            return false;
        }
        const hal::os::Microseconds slice = hal::os::now_us();
        while (!hal::os::has_elapsed(slice, WAIT_SLICE_US))
        {
        }
    }
}

} // namespace

namespace port
{

bool init_external_flash() noexcept
{
    port::nvs::ExternalFlashDiagnostics &diagnostics = port::nvs::g_external_flash;
    diagnostics = port::nvs::ExternalFlashDiagnostics{};
    // 芯片可能停在上一次（调试器复位前）的编程或擦除里：先软复位（tRST 约 30 µs）
    if (!send_command(base_command(RESET_ENABLE)) || !send_command(base_command(RESET_DEVICE)))
    {
        ++diagnostics.errors;
        return true; // 读不到芯片也不让 hal::init() 失败：三个区都返回 NOT_READY，用它们的能力照常运行
    }
    const hal::os::Microseconds reset_started = hal::os::now_us();
    while (!hal::os::has_elapsed(reset_started, RESET_WAIT_US))
    {
    }
    // 复位前正在擦除的块可能还没擦完（软复位不打断它）：等 WIP 清零
    if (!wait_until_wip_clear())
    {
        ++diagnostics.timeouts;
    }

    if (!read_jedec_id(diagnostics))
    {
        ++diagnostics.errors;
        return true;
    }
    (void)read_status(READ_STATUS_1, diagnostics.status_1);
    (void)read_status(READ_STATUS_2, diagnostics.status_2);
    (void)read_status(READ_STATUS_3, diagnostics.status_3);
    // 厂商字节不是 0x00/0xFF（没接芯片时是这两种），容量字节在 23–31（2^23 = 8 MB）
    diagnostics.ready = diagnostics.jedec_manufacturer != 0x00U && diagnostics.jedec_manufacturer != 0xFFU &&
                        diagnostics.jedec_capacity >= 23U && diagnostics.jedec_capacity <= 31U;
    if (!diagnostics.ready)
    {
        ++diagnostics.errors;
    }
    return true;
}

} // namespace port

namespace port::nvs
{

std::size_t ExternalRegion::size() const noexcept
{
    return index_ < REGIONS.size() ? REGIONS[index_].size : 0U;
}

std::size_t ExternalRegion::write_granularity() const noexcept
{
    return index_ < REGIONS.size() ? WRITE_GRANULARITY : 0U;
}

bool ExternalRegion::busy() const noexcept
{
    return g_in_use.load(std::memory_order_acquire) || g_programming.load(std::memory_order_acquire);
}

Result ExternalRegion::read(std::size_t offset, std::uint8_t *data, std::size_t length) const noexcept
{
    if (index_ >= REGIONS.size())
    {
        return Result::UNSUPPORTED;
    }
    if (!g_external_flash.ready)
    {
        return Result::NOT_READY;
    }
    const Span &region = REGIONS[index_];
    if (data == nullptr || length == 0U || offset > region.size || length > region.size - offset)
    {
        return Result::INVALID_ARGUMENT;
    }
    recover_if_stuck();
    if (!claim())
    {
        ++g_external_flash.busy_returns;
        return Result::BUSY;
    }
    const Result result =
        flash_read(region.base + static_cast<std::uint32_t>(offset), data, static_cast<std::uint32_t>(length));
    release();
    if (result != Result::OK)
    {
        ++g_external_flash.errors;
    }
    return result;
}

Result ExternalRegion::write(std::size_t offset, const std::uint8_t *data, std::size_t length) noexcept
{
    if (index_ >= REGIONS.size())
    {
        return Result::UNSUPPORTED;
    }
    if (!g_external_flash.ready)
    {
        return Result::NOT_READY;
    }
    const Span &region = REGIONS[index_];
    if (data == nullptr || length == 0U || offset > region.size || length > region.size - offset)
    {
        return Result::INVALID_ARGUMENT;
    }
    if ((offset % WRITE_GRANULARITY) != 0U || (length % WRITE_GRANULARITY) != 0U ||
        (offset % PAGE_SIZE) + length > PAGE_SIZE)
    {
        return Result::NOT_ALIGNED;
    }
    recover_if_stuck();
    if (!claim())
    {
        ++g_external_flash.busy_returns;
        return Result::BUSY;
    }
    // 先读回目标（一条记录不超过 256 B，几 µs）：与内部 Flash 相同的 NOT_ERASED 语义，记录层不用改
    std::array<std::uint8_t, PAGE_SIZE> current{};
    if (flash_read(region.base + static_cast<std::uint32_t>(offset),
                   current.data(),
                   static_cast<std::uint32_t>(length)) != Result::OK)
    {
        release();
        ++g_external_flash.errors;
        return Result::ERROR;
    }
    for (std::size_t position = 0U; position < length; ++position)
    {
        if (current[position] != ERASED_BYTE)
        {
            release();
            return Result::NOT_ERASED;
        }
    }
    if (!write_enable() ||
        !page_program(region.base + static_cast<std::uint32_t>(offset), data, static_cast<std::uint32_t>(length)))
    {
        release();
        ++g_external_flash.errors;
        return Result::ERROR;
    }
    // 先置"编程中"再放芯片：中间没有空档让别人抢进来；置完再启动自动轮询，完成靠中断
    g_program_started_us = hal::os::now_us();
    g_programming.store(true, std::memory_order_relaxed);
    ++g_external_flash.programs;
    OSPI_RegularCmdTypeDef command = status_polling_command();
    OSPI_AutoPollingTypeDef polling = status_polling();
    if (!send_command(command))
    {
        g_programming.store(false, std::memory_order_release);
        release();
        ++g_external_flash.errors;
        return Result::ERROR;
    }
    if (HAL_OSPI_AutoPolling_IT(&hospi2, &polling) != HAL_OK)
    {
        g_programming.store(false, std::memory_order_release);
        release();
        ++g_external_flash.errors;
        return Result::ERROR;
    }
    release();
    return Result::OK;
}

Result ExternalRegion::erase() noexcept
{
    if (index_ >= REGIONS.size())
    {
        return Result::UNSUPPORTED;
    }
    if (!g_external_flash.ready)
    {
        return Result::NOT_READY;
    }
    // 前一次编程还没完成：先等它，到点放弃这次轮询
    const hal::os::Microseconds wait_started = hal::os::now_us();
    while (g_programming.load(std::memory_order_acquire))
    {
        if (hal::os::has_elapsed(wait_started, PROGRAM_TIMEOUT_US))
        {
            recover_if_stuck();
            break;
        }
    }
    if (!claim())
    {
        ++g_external_flash.busy_returns;
        return Result::BUSY;
    }
    const Span &region = REGIONS[index_];
    Result result = Result::OK;
    for (std::uint32_t done = 0U; done < region.size; done += BLOCK_SIZE)
    {
        const hal::os::Microseconds block_started = hal::os::now_us();
        if (!write_enable() || !block_erase(region.base + done))
        {
            result = Result::ERROR;
            break;
        }
        OSPI_RegularCmdTypeDef command = status_polling_command();
        OSPI_AutoPollingTypeDef polling = status_polling();
        if (!send_command(command))
        {
            result = Result::ERROR;
            break;
        }
        if (HAL_OSPI_AutoPolling(&hospi2, &polling, ERASE_TIMEOUT_MS) != HAL_OK)
        {
            (void)HAL_OSPI_Abort(&hospi2); // 轮询超时后 HAL 停在命令配置态，复位它
            ++g_external_flash.timeouts;
            result = Result::ERROR;
            break;
        }
        const std::uint32_t took = hal::os::now_us() - block_started;
        g_external_flash.last_erase_us = took;
        if (took > g_external_flash.max_erase_us)
        {
            g_external_flash.max_erase_us = took;
        }
        ++g_external_flash.block_erases;
    }
    release();
    if (result != Result::OK)
    {
        ++g_external_flash.errors;
    }
    return result;
}

} // namespace port::nvs

// 自动轮询匹配（状态寄存器的 WIP 清零）：页编程完成。
// 覆盖 HAL 弱符号的回调靠 HAL 头里的 C 声明继承 C 链接，否则被 C++ 改名、静默失效。
void HAL_OSPI_StatusMatchCallback(OSPI_HandleTypeDef *hospi)
{
    if (hospi != &hospi2)
    {
        return;
    }
    const std::uint32_t took = hal::os::now_us() - g_program_started_us;
    port::nvs::g_external_flash.last_program_us = took;
    if (took > port::nvs::g_external_flash.max_program_us)
    {
        port::nvs::g_external_flash.max_program_us = took;
    }
    g_programming.store(false, std::memory_order_release);
}

void HAL_OSPI_ErrorCallback(OSPI_HandleTypeDef *hospi)
{
    if (hospi != &hospi2)
    {
        return;
    }
    ++port::nvs::g_external_flash.errors;
    g_programming.store(false, std::memory_order_release);
}
