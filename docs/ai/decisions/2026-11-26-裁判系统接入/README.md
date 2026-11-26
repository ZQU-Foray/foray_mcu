# 裁判系统接入方案（Proposed，2026-11-26）

> **状态**：Accepted（2026-11-26，负责人指示先做 R1、R2）；**R1、R2 已实施并验证**，见 §4 的"实施记录"；R3–R6 按计划推进。对应 decision.md 的 Decision-20261126-01。
> **依据**：官方《RoboMaster 2027 机甲大师高校系列赛通信协议 V1.0.0（20261029）》（85 页）与[协议摘录](协议摘录.md)；本仓现状为 `dev` @ `4c76406`（2026-11-26）。
> **相关**：[架构 v2](../../architecture.md)、[框架使用指南](../../guide/框架使用指南.md)、[上位机接入现状](../../guide/上位机接入现状.md)、plan.md 的"输入与仲裁"与新的"裁判系统接入"一节。
> **收敛注记（2026-11-26）**：当时的 `referee_dm_mc02` 已并入底盘节点 `infantry_chassis_dm_mc02`（Decision-20261126-04）；文中固件尺寸/SHA 是当时的值，合并台架后需重新烧录复测。

---

## 0. 一页摘要

**要解决的问题**：2027 赛季协议已发布，本仓还没有一行裁判系统代码；协议把"机器人能看到什么、能发什么"重新定义了（2027 与 2025 的字段布局大改，公开的 RM 裁判系统库不能直接抄）。要决定的是**接入的边界、顺序与第一批功能**，不是"要不要做"。

**方案**：两条链路分两步接。

```text
电源管理模块 User 口（115200）                        图传发送端（921600，后做）
        │ 常规链路：比赛/血量/热量/功率/弹量/位置/事件           │ 图传链路：键鼠、自定义终端数据
        ▼                                                      ▼
┌───────────────────────────── app/referee（能力，零 RTOS）─────────────────────────────┐
│ 读 UART → 帧层定界（0xA5/CRC8/长度/CRC16）→ 消息表解码 → 快照 + 派生量               │
│ 发布 9 个小 topic（每个 ≤64 B）→ 仲裁、云台、以后的底盘/发射/自瞄使用                 │
│ 订阅 imu.attitude / gimbal.state / safety.stop → 画 HUD（0x0301）→ 按额度发回 UART     │
└──────────────────────────────────────────────────────────────────────────────────────┘
        ▲                                                      ▲
        │ src/driver/protocol/referee：纯字节编解码（不碰外设）  │ 同一套帧层与消息表
        └──────────── tool/referee/make_golden.py 独立生成标准帧，宿主测试逐字节核对 ─────┘
```

**关键结论**（每条都有证据，见后文）：

1. **不需要改 CubeMX**：生成区已经初始化了 6 个串口，其中 UART7、USART1、USART10 都是 115200 8N1、收发都有 DMA；`board::UART_10` 已经暴露成 hal 句柄。接常规链路最省的做法是先用它，**零生成区改动、零 port 改动**；实物接口不在它上面时，只加一行 `Mapping` 与一个 board 句柄。
2. **帧尾 CRC 已经有了**：`crc::crc16_calc` 就是协议要的 CRC-16/MCRF4XX。**帧头 CRC 没有**：现有 `crc::crc8_calc` 是 poly 0x07/init 0，协议要的是 CRC-8/MAXIM（反射 0x8C、init 0xFF）。这是最容易踩的坑。
3. **协议是"慢遥测"**：延迟 130–200 ms、丢包 <3%、频率 1–10 Hz。它只能做**监督、限幅、门控**，以及借 0x0301 把机器人自身状态画到选手端；不能进 1 kHz 控制环，也不能当安全硬路径（安全仍由急停与超时负责）。
4. **topic 有 64 B 上限**：不要把 118 B 的交互帧塞进 topic。原始快照留在能力里（EmberProbe 可看），对外只发 9 个小的语义 topic。
5. **2027 改了多处布局**（0x0003 从 32 B 绝对红蓝改成 24 B 己方/对方、0x0101 翻倍、0x0206 从 1 B 变 7 B 并删掉超热量/超功率扣血原因、0x0208/0x0209/0x020C/0x020D/0x020E 都变大、0x0302/0x0304 删除、0x0310/0x0311 与 0x0A0x 新增）：**自己按原文写表 + 独立生成器核对**，不抄公开库。
6. **第一批能立刻变现的五件事**：把机器人自身状态画到选手端（0x0301；选手端已有的血量/热量/弹量/倒计时**不重复画**）、比赛阶段与判罚联动、链路判活与降级、地图点选让云台转过去（0x0303 + 0x0203）、命中/受击反馈（0x0206/0x0207）。功率与热量闭环要等底盘/发射能力，见 §5。

**要你拍板的 8 件事**见 §7；我最想先确认的是 **Q1（先做常规链路）**、**Q2（先用 USART10 试）**、**Q6（裁判系统不进安全硬路径）**。

---

## 1. 这份协议给了什么（只讲与接入有关的）

### 1.1 四条链路

| 链路 | 物理 | 我们 | 数据 | 结论 |
|---|---|---|---|---|
| 常规链路 | 电源管理模块 User 口，**115200** | 收 + 少量发 | 比赛状态、血量、功率/热量、弹量、位置、场地事件、判罚、小地图交互 | **先做**，信息量最大 |
| 图传链路 | 图传发送端，**921600** | 收 + 少量发 | 键鼠（0x0304，2027 文档未列）、自定义终端 0x0310/0x0311 | **后做**，要改一个口的波特率 |
| 雷达无线链路 | 无线电，10 Hz | 只有雷达兵种 | 对方位置/血量/弹量/增益/密钥 | 兵种限定，先留接口 |
| 自定义终端 | 操作手 PC 上的 MQTT + Protobuf | **MCU 不参与** | 32 条指令，服务器转发 | PC 侧工作；MCU 只见 0x0311 的裸字节 |

**推论**：MCU 侧只有两个真正的接缝——常规链路（115200）与图传链路（921600）。MQTT/Protobuf/视频都不该进固件。

**谁解析、谁绘制**（把链路角色说清楚，免得设计跑偏）：

- 电源管理模块与图传发送端对 MCU 都是**透明转发**：MCU 收到的是裁判系统串口协议的原始帧（0xA5 帧头、命令码、CRC），解析、校验、组帧都在 MCU。
- **HUD 走常规链路**：MCU 用 0x0301 把图形发给服务器（115200 → 电源管理模块 User 口），服务器再转发给选手端，由**选手端绘制**。MCU 不画像素，只发图形描述。
- **键鼠走图传链路**：选手端的键鼠 → 图传接收端/发送端 → MCU 的 921600 串口（0x0304 或 0x0311，见 K3），解析与控制都在 MCU。
- 自定义终端的 MQTT/Protobuf 只在操作手 PC 与服务器之间；MCU 只在 921600 上看到 0x0310/0x0311 的裸字节。

### 1.2 数据规模与时延

- 常规链路稳态约 **0.95–1.1 kB/s**，占 115200 的 8%–10%（明细见[摘录 §6](协议摘录.md)）；突发是 0x0303 的 5 连发（约 260 B/s 持续 0.4 s）。
- `hal::Uart` 现有接收队列 256 B、DMA 缓冲 64 B：1 kB/s 下 256 B = 250 ms，任务 1–2 ms 轮询有 100 倍余量。64 B 缓冲会把长帧切成多段，解析器必须支持任意分段（现有 SBUS 解析器已经这么做）。
- 图传链路 921600 ≈ 92 kB/s：256 B 只有 2.8 ms 余量，**做图传时必须加大队列或把轮询压到 1 ms**。

### 1.3 写入只有两条路

- `0x0301`：数据段 ≤118 B（6 B 头 + ≤112 B 内容），频率 ≤30 Hz，且每 1000 ms 有字节额度（步兵 3720 B × λ，λ = 1 − 己方基地已损失血量/20000）。所有 UI 绘制、队内机器人通信、哨兵/雷达自主决策都走它。
- 地图/短消息：`0x0307`（≤1 Hz）、`0x0308`（≤3 Hz）；图传侧 `0x0310/0x0311`（≤50/75 Hz）。
- 其余命令全是服务器/主控→机器人，**只读**。

**推论**：接收侧做成"事件驱动的快照 + 按频率发布 topics"，发送侧做成"单写者 + 单帧在途 + 额度与最小间隔"，不需要队列与重传。

### 1.4 三个硬约束

| 约束 | 事实 | 实现办法 |
|---|---|---|
| 单位混乱 | 米/厘米/分米/毫米、度、秒、J、W、Hz；UI 是 11 位像素 | 驱动层按原文单位解码（字段名带 `_m`/`_mm`/`_deg`），能力层统一换成 SI 再发布；UI 层留在像素 |
| 位域 | 原文大量位域、还有"两个 u16 拼一个 u32"的字段 | **不用编译器位域、不用 `reinterpret_cast`**：显式 `word = a \| b << n` 与逐字节小端读写，`static_assert` 核对大小 |
| 带宽与速率 | 0x0301 ≤30 Hz、额度 3720 B/s × λ、0x0305 ≤5 Hz… | 发送调度里做令牌桶与每类最小间隔；超额丢帧并计数，不排队 |

### 1.5 与 2025 的差异

只列影响实现的，完整表在[摘录 §5](协议摘录.md)：0x0003 变 24 B 且**相对己方**、0x0101 变 8 B、0x0206 变 7 B（有命中坐标，但删掉超热量/超功率/超射速三种扣血原因）、0x0208 加堡垒储备、0x0209 变 6 B、0x020C/0x020D/0x020E 变大、0x0302/0x0304 删除、**相对 2025 新增** 0x0310/0x0311 与 0x0A0x。

**这不是"加几条命令"，是换了一代布局**。网上多数 RM 裁判系统库按 2025/2024 写（32 B 血量、1 B 受伤、4 B RFID），照抄会静默错位——错位不会报错，只会让热量、血量、弹量全错。

---

## 2. 现状盘点

### 2.1 已经有的（可以直接用，不重复造）

| 资产 | 位置 | 对本次接入的用处 |
|---|---|---|
| CRC-16/MCRF4XX | `src/utils/crc/crc16.{hpp,cpp}` | 帧尾校验，**直接可用**；注释里写明是裁判系统帧尾 |
| CRC 查表写法 | `src/utils/crc/crc8.cpp` | 编译期生成 256 项表，新增 CRC-8/MAXIM 照抄 |
| UART 契约 | `src/hal/uart.hpp` | DMA 空闲接收 + SPSC 队列 + 收发通知 + 统计；`MAX_WRITE_LENGTH` 256 |
| 板级串口 | `platform/st/dm_mc02/port/uart.cpp` | 6 个串口已由生成区初始化；port 里 2 个有 `Mapping` |
| 6 个串口的配置 | `cubemx/mc02_cpp.ioc`、`Core/Src/usart.c` | UART7/USART1/USART10 都是 115200 8N1 双向 + DMA；UART5 是 SBUS；USART2/3 是 1 Mbps RS485 |
| topic 机制 | `src/middleware/topic/topic.hpp` | 最新值、单发布者、中断可发布；消息 ≤64 B |
| 能力模式 | `app/remote`、`app/pc_link` | 构造注入句柄、`init(Parameters)`、`step(now)`、`Report`、`publisher_/subscriber_` |
| 宿主替身 | `platform/mock/mock_uart.cpp` | 注入接收、取发送记录、模拟完成与统计 |
| 标准帧做法 | `tool/robolink/make_golden.py` + `test/data/robolink/` | 独立实现生成向量、测试逐字节对照，本次照做 |
| 架构检查 | `tool/ci/arch_check.py` | 新 target 要登记白名单；`app/referee` 只依赖契约/工具/驱动/topic |

除此之外：本仓**没有**裁判系统代码、没有 2027 的布局表、没有 CRC-8/MAXIM、没有 0x0301 的组帧——这些是本次要新建的。

### 2.2 缺的

| 缺口 | 放哪（建议） | 说明 |
|---|---|---|
| CRC-8/MAXIM | `src/utils/crc/crc8.{hpp,cpp}` 加一个函数 | 与现有 `crc8_calc` 并存，各自注释清楚 init；测试锚点见[摘录 §1](协议摘录.md) |
| 帧层 + 消息表 + UI 编码 | `src/driver/protocol/referee/`（target `driver_protocol_referee`） | 纯字节、不碰外设；由黄金向量核对 |
| 能力 | `app/referee/`（target `app_referee`） | UART 收发、快照、派生量、topic、发送调度 |
| topics | `app/topics/referee.hpp` | 9 个小消息，进 `all.hpp` |
| 标准帧 | `tool/referee/make_golden.py`、`test/data/referee/golden_v1_0_0.txt` | 按 PDF 表独立实现，`--check` 给 CI |
| 台架 profile | `config/profiles/infantry_chassis_dm_mc02/` + `config/assembly/infantry_chassis_dm_mc02.cpp` | IMU + referee + 链路，先只读 |
| 回放工具 | `tool/referee/replay.py` | 把标准帧经 USB-TTL 打进板子，没有裁判系统也能测 |
| 口的选择 | `board.hpp` + port（仅当不用 USART10 时） | 见 §3.2 |

---

## 3. 接入设计

### 3.1 分层与 target

| 层 | 新增 | 依赖 | 不依赖 |
|---|---|---|---|
| utils | `crc8_maxim_calc`（暂定名，见 §3.3） | 标准库 | 其他层 |
| driver | `driver_protocol_referee`：`referee_frame`、`referee_messages`、`referee_ui` | `utils_crc`、标准库 | hal、topic、RTOS、app |
| app | `app_referee`：`Referee`、发送调度、HUD 布局 | `app_topics`、`middleware_topic`、`hal`、`hal_os`、`driver_protocol_referee`、`utils_math` | 其他能力、RTOS、platform |
| topics | `app_topics` 加 `topics/referee.hpp` | `middleware_topic`、`hal_os` | 能力实现、lib 类型 |
| config | 新 profile + 组合根 | 全部能力、profile、board | — |
| test | `test/host/unit/referee/` 5 个测试（crc8、frame、messages、ui、能力） | 被测 target、`platform_mock` | — |
| tool | `tool/referee/make_golden.py`、`replay.py` | Python 标准库 | — |

**为什么编解码放 driver、收发放 app**：与 SBUS 一样——`SbusParser` 是纯字节、`app/remote` 做 I/O 与 topic。这样帧层与消息表可以在宿主上穷举测试，不需要 mock，也不把 hal 拖进协议库。

**为什么不放 middleware**：middleware 收"与产品无关的运行期机制"（topic、状态机、链路会话）；裁判系统是**具体设备协议**，按架构 §2.3 属于 driver。

### 3.2 硬件与 port

**候选口**（生成区已经初始化，属性来自 `usart.c`）：

| 口 | 引脚 | 配置 | DMA | 现状 |
|---|---|---|---|---|
| USART10 | PE2/PE3 | 115200 8N1，双向 | RX/TX | **已暴露**为 `board::UART_10`（hal 句柄 1） |
| UART7 | PE7/PE8 | 115200 8N1，双向 | RX/TX | 生成区已初始化，port 未映射 |
| USART1 | PA9/PA10 | 115200 8N1，双向 | RX/TX | 生成区已初始化，port 未映射 |
| USART2/3 | PD5/PD6、PD9/PD8 | 1 Mbps **RS485**（有 DE 脚） | 有 | 调速要改生成区，不推荐 |
| UART5 | PC12/PD2 | 100 kbps 8E2、硬件反相、只收 | RX | SBUS，占用中 |

**推荐**：先按 **USART10** 接（`board::UART_10`，不需要动生成区与 port）；实物接口若在 UART7/USART1 上，再加一行：

```cpp
// board.hpp：inline constexpr hal::Uart UART_REFEREE{2U};（编号 = port 表下标），UART_COUNT 改为 3
// port/uart.cpp：加两个 .dma_buffer 缓冲（收 64 B、发 256 B），再加一行
//   Mapping{&huart7, g_uart7_receive_buffer, g_uart7_transmit_buffer},
```

**代价与预算**：

- DTCM：帧缓冲 320 B + 快照约 200 B + 9 个 topic 约 1 KB + 发送缓冲 127 B + HUD 编码 128 B ≈ **2.5 KB**；当前 `.bss` 103 KB / 128 KB，还剩约 25 KB，够（不需要 `.axi_bss`）。
- `.dma_buffer`：用 USART10 时 **0**；新增口时 +64 B 收 +256 B 发。
- FLASH：`text+rodata` 现在约 120 KB / 1 MB，够。

**必须核对的硬件事项**（见 §6）：DM-MC02 的哪个接插件是这几个 USART；电平是 3.3 V TTL 还是 5 V；是否共地；电源管理模块的 User 口是否已经被其他设备占用。

### 3.3 帧层（`referee_frame`）

**接口**（`push`/`pop`，不用回调，避免在驱动层引入函数对象）：

```cpp
class FrameParser final
{
  public:
    static constexpr std::uint8_t SOF{0xA5U};
    static constexpr std::size_t HEADER_SIZE{5U};
    static constexpr std::size_t TAIL_SIZE{2U};
    static constexpr std::size_t MAX_DATA_LENGTH{300U};
    static constexpr std::size_t MAX_FRAME_SIZE{HEADER_SIZE + 2U + MAX_DATA_LENGTH + TAIL_SIZE};

    struct Frame final
    {
        std::uint8_t sequence;
        std::uint16_t cmd_id;
        std::uint16_t length;                    // 数据段长度
        std::array<std::uint8_t, MAX_DATA_LENGTH> data;
    };
    struct Statistics final { /* frames, crc8, crc16, length, unknown, discarded, overflow */ };

    std::size_t push(const std::uint8_t *data, std::size_t length) noexcept; // 喂字节，返回吃下的
    bool pop(Frame &frame) noexcept;                                         // 取一帧（已知命令）
};

[[nodiscard]] std::uint8_t crc8_maxim_calc(const std::uint8_t *data, std::size_t length, std::uint8_t initial);
```

**行为**：

1. 找 `0xA5`，收满 5 B 帧头，校验 CRC8；失败丢 1 字节重找（SBUS 的 `recover_after_rejected_frame` 同款）。
2. 读 `data_length`，`> MAX_DATA_LENGTH` 视为坏帧（计数、丢弃）。
3. 收满 `data_length + 9`，校验 CRC16（含帧尾，结果为 0 或与帧尾比对）。
4. 按命令表核对 `data_length`：精确长度不符 → `length` 计数、丢帧；0x0301 接受 6–118，0x0310/0x0311 精确；**未知 cmd_id → `unknown` 计数、丢帧**（前向兼容，不当作错误）。
5. `pop()` 一次取一帧；`step()` 里循环 `pop()` 到空，一次 UART 读里多帧全部处理（0x0303 的 5 连发就是一例）。

**为什么不用"一次解析一帧、只返回最后一帧"**（SBUS 的写法）：裁判系统一个读缓冲里常有 2–4 条不同命令，只留最后一帧会丢掉别的命令。

**CRC-8/MAXIM 的命名**：`utils/crc` 现有 `crc8_calc`（poly 0x07、init 0）；建议加 `crc8_maxim_calc(data, len, initial)`，用 `initial` 显式传 0xFF，两个函数各自注释"init 是多少、用在哪"，避免有人拿错。若负责人希望只保留一个入口，也可以把 `crc8_calc` 改成带 `initial` 参数的版本并同步改现有唯一调用点（当前没有调用点）。

### 3.4 消息层（`referee_messages`）

- 一个命令一个 `struct`，字段名带单位（`x_m`、`angle_deg`、`hit_x_mm`、`buffer_energy_j`），与原文的表一一对应；`decode_xxx(const std::uint8_t*, std::size_t, Xxx&) -> bool` 先核对长度再读。
- 小端读取与位段用内部自由函数：`read_u16_le`、`read_u32_le`、`read_float_le`、`bits(value, offset, width)`；**不用** `#pragma pack` 与位域（编译器布局不可移植，且 H7 有缓存/对齐问题）。
- 发送侧只有三类：`encode_interaction(...)`（0x0301，含 0x0101–0x0104/0x0110 子内容）、`encode_map_path(...)`（0x0307）、`encode_custom_message(...)`（0x0308）。
- 图形 15 B 的打包公式写在[摘录 §3.1](协议摘录.md)，测试用标准帧核对；`static_assert` 核对结构大小与偏移。

**快照 vs topic**：能力里保留 `Snapshot`（全部解码结果 + 每类最后接收时刻），给 EmberProbe/调试看；topic 只发消费方需要的字段（§3.7）。这样 118 B 的帧不必进 64 B 的 topic。

**派生量**（放在能力里，消费方不要各算一遍）：

| 派生量 | 公式 | 用途 |
|---|---|---|
| `hp_ratio` | `current_hp / maximum_hp` | 低血告警、撤退决策 |
| `shots_left_17mm` | `(heat_limit − heat_17mm) / heat_per_shot`（向下取整，≥0） | 发射许可、限射 |
| `sustained_fire_hz` | `cooling_per_s / heat_per_shot` | 发射频率上限 |
| `overheat_warn` | `heat_17mm + heat_per_shot > heat_limit` | 限射、HUD（限射提示） |
| `buffer_ratio` | 需要缓冲上限（规则常数，params） | 功率监督 |
| `link.connected` | 最近一帧在 `link_timeout_us`（建议 500 ms）内 | 降级判断 |

`heat_per_shot` 与缓冲上限都是**规则常数**（随赛季变），放 profile 的 `params.hpp`，不写死在能力里。

### 3.5 能力层（`app/referee`）

```cpp
class Referee final
{
  public:
    struct Parameters
    {
        std::uint8_t robot_id;                    // 0 = 从 0x0201 学
        std::uint16_t heat_per_shot_17mm;         // 规则常数
        std::uint16_t base_max_hp;                // 规则常数（算 λ 用）
        hal::os::Microseconds link_timeout_us{500000};
        bool enable_transmit{true};
        bool enable_hud{true};
    };
    struct Report { /* 每类命令计数、字节、拒收原因、tx 帧/字节/额度丢弃、link 状态 */ };

    constexpr explicit Referee(hal::Uart port) noexcept;
    [[nodiscard]] bool init(const Parameters &parameters) noexcept;
    void step(hal::os::Microseconds now) noexcept;
    [[nodiscard]] const Report &report() const noexcept;
    [[nodiscard]] const Snapshot &snapshot() const noexcept;   // 调试器可读
};
```

`step()` 的顺序：

1. 循环读 UART（每次 64 B），`push` 进解析器；再循环 `pop` 出帧，按 `cmd_id` 解码进快照；更新每类"最后收到时刻"。
2. 更新 link 状态与派生量。
3. 有更新就发布对应 topic（源本身就是 1–10 Hz，不额外限频；`referee.link` 另按 1 Hz 发布）。
4. 处理发送：HUD 到期就重画并组帧；一次性消息从 2 格队列取；调用发送调度。
5. 记录统计。

**去重**：

- `0x0303`：**按内容去重**——目标坐标、机器人 ID、键值、来源都相同就只计数、不再发布；内容一变就发布一次并把 `sequence` 加 1。服务器触发后的 5 连发与之后 1 Hz 的定频重发都被这一条吃掉，不需要额外的时间窗。
- `0x0206`：`hit_sequence` 没变就不重复发布（它也是"每发命中 +1"）。
- `0x0001`：`sync_timestamp_s` 在 NTP 未生效时可能是 0 或跳变；快照里保留原值，阶段判断用 `game_progress` 与 `stage_remain_time_s`，不用它做时间基准。

**订阅**：`imu.attitude`（IMU 状态 SETTLING/READY/DEGRADED）、`gimbal.state`（模式、实测与目标、关节角）、`safety.stop`（急停与未确认）。它们是 HUD 的内容来源——**选手端已经显示裁判系统的血量/热量/弹量/金币/阶段/增益/判罚，不重复画**；HUD 只画裁判系统不知道的机器人自身状态。不订阅 `pc_link.control` 等控制类 topic。订阅的 topic 没有发布者（台架 profile 只链接 referee）时按"没有数据"显示，不阻塞、不报错。

**不做**：能力不发 `safety.stop`、不发 `command.*`。安全与功能开关仍由仲裁决定（§5.1 的"职责"一列）。

### 3.6 发送调度（`app/referee` 内，单写者）

`hal::Uart` 的约定是"同一端口只应有一个发送方"，所以**所有 0x0301/0x0307/0x0308 都由 referee 能力发**，别的能力不碰这个口（以后要发消息就发 topic 请求，见 §7 Q5）。

- **单帧在途**：`write()` 返回 `STARTED`/`BUSY`；`BUSY` 只计数，下一轮再试。115200 下 127 B 要 **11 ms**，所以同一时刻只可能有一帧在路上。
- **令牌桶**：容量 = 1 s 额度，按 `dt` 补充；额度 = `3720 × λ × 0.8`（留 20% 余量），λ = 1 − (base_max_hp − ally_base_hp)/20000，夹在 [0.1, 1]；`base_max_hp` 未知时按 λ=1 且只用 50%。
- **每类最小间隔**：HUD 100 ms（10 Hz）、0x0308 333 ms、0x0307 1000 ms、队内消息 33 ms。
- **合并**：HUD 每期由最新快照重画（最新值语义，不排队）；一次性消息进 2 格 FIFO，满了丢最旧并计数。
- **失败**：`ERROR`/`NOT_READY` 计数并下轮重试；连续失败 N 次（如 100）把 HUD 暂停，避免占着 CPU。
- **HUD 画什么**：选手端自带裁判系统的信息（血量、热量、弹量、金币、比赛阶段与倒计时、增益、判罚、受击指示），再画一遍既浪费 0x0301 的额度，又可能让操作手看到两份不一致的数据（选手端 1–3 Hz 刷新，HUD 10 Hz）。HUD 只画**它看不到的机器人自身状态**：云台模式与是否自瞄接管、自瞄目标误差、IMU 状态与 yaw/pitch、安全门/急停、关节温度与故障码、摩擦轮目标/实测、我们自己估的功率与限幅、录制/诊断状态。
- **HUD 分组**：0x0301 的子内容 0x0104 一帧画 7 个图形（105 B 内容 + 6 B 头 + 9 B 帧 = 120 B）。注意子内容 0x0104 与裁判警告命令 0x0104 只是编号巧合。10 Hz 下每秒 70 个图形更新，14 个图形的 HUD 每个每秒刷新 5 次；关键数字可用 0x0103（5 个）单独一帧，保证 0.1 s 内刷新。

**身份**：发 0x0301/0x0307/0x0308 之前必须知道自己的机器人 ID——优先用 0x0201 里的 `robot_id`，其次用 `Parameters::robot_id`；两者都不知道就**不发**（计入 `report`，等下一帧）。选手端 ID 按附录二推：红方 `0x0100 + id`，蓝方 `0x0164 + (id − 100)`；发给选手端的 0x0301 只能用这个 ID，发错会被服务器丢掉。

### 3.7 topic 清单（建议）

全部 ≤64 B，单位 SI（UI 例外）；表里的字节数是估算，实施时以 `sizeof` 为准（`static_assert` 会卡住超过 64 B 的）。

| topic | 内容 | 字节 | 发布 | 订阅者（现在 / 以后） |
|---|---|---|---|---|
| `referee.match` | 类型、阶段、剩余秒、胜者、时间戳有效位 | 16 | 1 Hz | 仲裁（武装条件）、诊断 |
| `referee.self` | ID、等级、血量/上限/比例、冷却、热量上限、功率上限、初速上限、电源口状态、五项增益 | 36 | 10 Hz | 仲裁；发射/底盘 |
| `referee.power` | 缓冲能量、17/42 mm 热量、热量上限、冷却、剩余弹数、可持续射速 | 24 | 10 Hz | 发射、底盘 |
| `referee.ammo` | 17/42 mm 允许发弹量、金币、堡垒储备 | 12 | 10 Hz | 发射 |
| `referee.team` | 己方 1/3/4/7 血量、前哨、基地、对方基地、伤害差、双方控制度 | 28 | 3 Hz | 策略、诊断 |
| `referee.field` | 位置 x/y、朝向、RFID 两个 u32、场地事件两个 u32 | 40 | 1–3 Hz | 仲裁（点选）、导航 |
| `referee.events` | 最近命中（装甲/原因/序号/x/y）、最近射击（类型/射速/初速）、警告（等级/ID/次数）、计数 | 32 | 变化时 | 自瞄反馈、日志、仲裁（受击反应） |
| `referee.link` | 连接、最后帧时刻、帧数、各类拒收、发送字节、额度丢弃 | 24 | 1 Hz + 变化 | 仲裁、诊断 |
| `referee.map_command` | 目标 x/y、目标机器人 ID、键值、来源、序号、收到时刻 | 24 | 新指令 | 仲裁（指向/导航） |
| `referee.sentry` | 姿态、脱战、兑换计数、复活标志 | 24 | 1 Hz | **兵种限定，先不建** |
| `referee.radar` | 标记进度、双倍易伤、加固区 | 16 | 1 Hz | **兵种限定，先不建** |
| `referee.operator_input` | 复用 `topics::OperatorInput`（键鼠） | 40 | 30 Hz | 仲裁（第二部分） |

`referee.operator_input` 与 plan.md 里写的名字一致；发布者仍是 `app/referee`（图传口也归它），所以 topic 按发布者分文件的约定不变。

HUD **不在这个表里**：它由 referee 能力内部直接用快照与 `imu.attitude` / `gimbal.state` / `safety.stop` 画，不订阅 `referee.*` 这些 topic（同一个人既发又订没有意义）。

### 3.8 任务与优先级

```cpp
{"referee", 512U, 23U, common::every_ms(2U), {referee_step}},
```

- 优先级 23，低于遥控（25）与 CubeMX 默认任务（24）：裁判系统不参与控制，晚几毫秒没有影响；2 ms 轮询对 1 kB/s 有 100 倍余量。
- 栈 512 字：解析与 HUD 组帧都在栈上用小缓冲，不含大数组（大缓冲是成员）。
- 图传口以后若启用，把周期压到 1 ms 或把该口的接收队列加大（§3.2）。
- 不用 `hal::Uart::set_receive_notification` 去触发任务：那个通知在框架中断里，要接上就得把能力挂到 `Signal` 上，能力就得懂等待；2 ms 轮询的开销只有几微秒（读一次队列 + 解析），简单可靠。中断里只做"取字节进队列"（现在 port 就是这样）。

### 3.9 profile、params 与组合根

台架 profile `infantry_chassis_dm_mc02`（先只读）：直接复制 `infantry_gimbal_dm_mc02` 的组合根（IMU + 上位机链路已通），加一个 referee。

```cmake
set(PROFILE_ID infantry_chassis_dm_mc02)
set(BOARD st/dm_mc02)
set(CAPABILITIES actuator imu pc_link referee)
```

```cpp
// config/profiles/infantry_chassis_dm_mc02/params.hpp
inline constexpr referee::Referee::Parameters REFEREE{
    0U,    // robot_id：由 0x0201 学
    10U,   // heat_per_shot_17mm（按 2027 规则手册填）
    5000U, // base_max_hp（按 2027 规则手册填；0 表示不知道）
    500000U,
    true,
    true,
};
// config/assembly/infantry_chassis_dm_mc02.cpp
referee::Referee g_referee{board::UART_10};
// boot_init(): g_referee.init(params::REFEREE) && ...
// TASKS 里加一行；boot_run() 里 sample_stack_health
```

步兵 profile（`infantry_gimbal_dm_mc02`）在 R4/R5 再加 `referee`，并给仲裁加 `require_referee` 之类的参数（§7 Q6）。

### 3.10 构建、架构白名单与 CI

- `src/CMakeLists.txt`：

  ```cmake
  framework_library(driver_protocol_referee
      driver/protocol/referee/referee_frame.cpp
      driver/protocol/referee/referee_frame.hpp
      driver/protocol/referee/referee_messages.cpp
      driver/protocol/referee/referee_messages.hpp
      driver/protocol/referee/referee_ui.cpp
      driver/protocol/referee/referee_ui.hpp)
  target_link_libraries(driver_protocol_referee PRIVATE utils_crc)
  ```

- `app/CMakeLists.txt`：

  ```cmake
  app_library(app_referee
      referee/referee.cpp
      referee/referee.hpp
      referee/transmit.cpp
      referee/transmit.hpp)
  target_link_libraries(app_referee PUBLIC
      app_topics middleware_topic hal hal_os driver_protocol_referee utils_math)
  ```

- `app/topics/all.hpp` 的数组加新实例（数量要改）。
- `tool/ci/arch_check.py`：`WHITELIST["app"]` 加 `"referee"`；依赖图不用改（`app → driver` 已允许）。
- `test/host/CMakeLists.txt`：加 4 个 `host_test`，用 `target_compile_definitions` 传 `REFEREE_GOLDEN_PATH`（照 `robolink_*` 的写法）。
- CI 不加作业；`framework` 作业会自动把新 driver 拉进框架独立构建，`app_referee` 不在其中。

### 3.11 测试与证据链

| 层次 | 内容 | 证据 |
|---|---|---|
| CRC | 表 vs 附录；`"123456789"` check 0xA1（init 0）/0x0B（init 0xFF）；随机长度与逐位实现对照 | `test/host/unit/crc/crc8_test.cpp` |
| 帧层 | 标准帧全通过；在每个字节处截断、插入噪声、双 `0xA5`、长度非法、CRC8/CRC16 坏、未知命令、粘包、一次喂 1 B/64 B | `unit/referee/frame_test.cpp`（穷举 + 固定随机种子） |
| 消息层 | 每条命令的黄金向量逐字节解码/编码；边界值（0/最大值/负数/浮点）；0x0301 各子内容；图形 15 B | `unit/referee/messages_test.cpp` |
| 能力 | mock UART 注入：topic 发布与频率、去重（0x0303/0x0206）、link 超时、派生量、发送额度/最小间隔/BUSY、HUD 组帧 | `unit/referee/referee_test.cpp`（每场景一个进程，topic 单发布者） |
| 回放 | 标准帧经 `replay.py` 打进板子；EmberProbe 读 `report()`/`snapshot()` | 上板记录 |
| 上板 | 接电源管理模块：每秒字节/帧数与命令分布；拔线 link 掉、插回恢复；选手端看到 HUD | 上板记录 + 抓包 |

**黄金向量怎么做**（与 RoboLink 同一套）：`tool/referee/make_golden.py` 只照 `协议摘录.md` 的表写，CRC 用逐位实现（不抄 C++ 的表），生成 `test/data/referee/golden_v1_0_0.txt`；`--check` 核对文件与脚本一致，CI/提交前跑。测试逐字节对照，任何一处位序错了都会被抓到。

**故意改坏**：按本仓惯例，实施时对帧层/消息层各改坏 5–8 处（长度、CRC 覆盖范围、字节序、位偏移、去重条件），确认测试都能抓到，记录在 decision.md。

---

## 4. 分阶段实施

> 每步一个分支（从 `dev` 切），验证通过后快进合入并删除；每步都给出可构建、可验证、可回滚的边界。

| 步 | 内容 | 依赖 | 验证 | 回滚 |
|---|---|---|---|---|
| **R1** 帧层与标准帧 | `crc8_maxim_calc`、`referee_frame`、`make_golden.py`、`test/data/referee/`、帧层测试 | 无（纯宿主） | `ctest`、`make_golden.py --check`、故意改坏记录 | 删 target 与文件，无固件影响 |
| **R2** 只收 + 快照 + topics | `referee_messages`（接收部分）、`app/referee`（只读）、`topics/referee.hpp`、台架 profile | R1 | 宿主测试；上板 EmberProbe 看计数；`replay.py` 灌帧 | profile 不链接 `referee` 即回到现状 |
| **R3** HUD 发送（机器人自身状态） | `referee_ui`、发送调度、额度/速率、HUD 布局（云台/自瞄/IMU/安全门/温度/功率） | R2 | 宿主：发送字节/秒与 30 Hz 上限；上板：选手端屏幕 | `enable_hud = false` |
| **R4** 地图点选 → 云台 + 门控 | `0x0303` 解码与去重、`referee.map_command`、仲裁加"指向"与"比赛阶段/判罚"门控、`0x0203` 位置 | R2 | 宿主：方位角计算（含跨 ±π）；上板：选手端点地图，云台转过去 | 撤绑定，保留 topic |
| **R5** 与底盘/发射/自瞄联动 | 功率/热量监督、发射许可、命中反馈、弹量门控 | R2 + 底盘/发射/自瞄能力 | 宿主场景 + 上板 | 参数关掉 |
| **R6** 图传与兵种 | 921600 口、0x0311/0x0310、键鼠 → `referee.operator_input`；哨兵 0x020D/0x0120；雷达 0x020E/0x0121/0x0A0x | R2–R5 + 硬件 | 抓包 + 上板 | 不启用图传口 |

**R1 的验收**：`ctest` 全绿；`make_golden.py --check` 与文件一致；把 CRC8 的 init 改成 0、把 CRC16 的覆盖范围改成不含帧头、把长度表校验关掉——三种改坏都被测试抓到。

**R2 的验收**：板子接电源管理模块，`report().rx_bytes` 每秒约 1 kB、`frames` 每秒约 40–50、稳定后 `rejected` 为 0；拔掉串口 500 ms 后 `link.connected = 0`，插回 1 s 内恢复；`snapshot_` 里 0x0201 的 `robot_id` 与实车一致。

**R3 的验收**：选手端第一视角出现血量/热量/缓冲能量/弹量/倒计时；改参数后 0.2 s 内刷新；发送字节/秒在额度内（宿主测试与 `report()` 都能看）；关掉 `enable_hud` 后屏幕不再更新。

**实施记录（2026-11-26，R1、R2）**：

- R1：`utils_crc` 新增 `crc8_maxim_calc`；`driver_protocol_referee` 的 `referee_commands`（32 条命令与长度范围）与 `RefereeFrameParser`；`tool/referee/make_golden.py` 生成 39 条标准帧（含 CRC8/CRC16 坏帧、长度不符、超长帧头、未知命令、假 SOF、噪声在前）。宿主测试 `referee_frame`。
- R2：`referee_messages` 的 20 条接收解码；`app/referee`（只收）发布 9 个 topic，含派生量、0x0303 按内容去重、0x0206 按命中序号去重、500 ms 链路判活；台架 profile `infantry_chassis_dm_mc02`（`board::UART_10`，2 ms / 优先级 23）；`tool/referee/replay.py` 用于没有电源管理模块时灌帧。
- 验证：宿主 `ctest` 104/104；`make_golden.py --check` 一致；`format.py --check`、`arch_check.py scan` 通过（`naming.py` 只有 `app/common/task_runner.hpp` 的孤立头老问题，与本次无关）；三个现有固件 profile 的 `.bin` 与改动前逐字节相同（新代码不链接就不进镜像）；`infantry_chassis_dm_mc02` Debug 构建通过（DTCM 98 KB / 128 KB、FLASH 257 KB / 1 MB，Debug）。
- **故意改坏**：R1 改 CRC8 init、CRC16 覆盖范围、长度上限、未知命令判定、SOF 检查；R2 改地图去重、剩余弹数公式、判活条件、事件序号递增——9 处全部被测试抓到。
- 上板（2026-11-26，模拟裁判系统）：烧录器自带串口 → USART10，`replay.py` 灌 39 条标准帧 ×10 遍（12,000 B），`frames` 331、拒收 0、去重 9/9、判活按 500 ms 翻转；记录见 [2026-11-26-裁判系统R2上板验证](../2026-11-26-裁判系统R2上板验证/README.md)。真实电源管理模块待接。

---

## 5. 能用这些信息做什么

### 5.1 数据 → 功能总表

| 数据 | 能做什么 | 谁做 | 依赖 | 价值/成本 |
|---|---|---|---|---|
| （不依赖裁判数据）机器人自身状态 | HUD：云台模式/自瞄接管与目标误差/IMU 状态/安全门/关节温度/摩擦轮/功率估计/诊断——选手端都没有 | `app/referee`（画） | R3 | **高**/中 |
| 0x0001 阶段 + 0x0002 结果 + 0x0104 判罚 | 武装/解除条件（准备阶段才允许动、结算后锁定）；红牌/判负立即停火；阶段倒计时做超时保护 | 仲裁 | R2 | 高/低 |
| 0x0003 + 0x0201 血量 | 低血告警（蜂鸣器/灯条）、撤退提示；血量本身选手端已有，机器人侧只做告警与决策 | 仲裁、HUD（决策提示） | R2/R3 | 中/低 |
| 0x0201/0x0202 热量与冷却 | 剩余可发弹数、可持续射速、超热量前停射；本地热量模型与裁判值对账。HUD 只显示"限射中"这类决策，不重复热量数字 | 发射（以后）、HUD（决策提示） | R5 | **高**/中 |
| 0x0201/0x0202 功率与缓冲 | 底盘功率监督（缓冲能量保持在区间内）、超功率前降额；电源口状态自检 | 底盘（以后） | R5 | **高**/中高 |
| 0x0208 弹量/金币/堡垒储备 | 发射许可（没弹不许发）、经济决策；弹量金币选手端已显示，HUD 不重复 | 发射 | R5 | 中/低 |
| 0x0207 射速与初速 | 摩擦轮闭环的目标/上限（初速上限来自 0x0201）；超速自检 | 发射（以后） | R5 | 中/中 |
| 0x0206 命中/受击 | 受击方向（装甲 ID + 命中坐标）驱动云台/底盘反应、命中计数、自瞄命中率统计；选手端有受击指示，HUD 只在需要时补一个箭头 | 仲裁/云台/HUD（可选） | R2/R3 | 中/低 |
| 0x0203 位置/朝向 | 地图点选的方位计算、导航（以后）、IMU 世界系对齐（实验） | 仲裁、底盘 | R2/R4 | **高**/中 |
| 0x0303 小地图点选 | 云台手点谁/点哪，云台转过去；半自动的到点指令；键值当模式修饰 | 仲裁 → 云台/底盘 | R2/R4 | **高**/中 |
| 0x0101 场地事件 | 能量机关可激活/已激活、增益点与控制区状态、补给区；选手端大地图已显示，机器人侧用于策略与自动行为 | 策略 | R2 | 中/低 |
| 0x0204 增益 + 0x0209 RFID | RFID 点验证、地图定位辅助；增益效果用于策略（地形跨越、回血判断），数值选手端已显示 | 策略、诊断 | R2 | 中/低 |
| 0x0201 电源口状态 | 24 V 输出与自己的 `PowerOutputs` 对账：掉电、保险丝、线束问题的第一手证据 | 诊断 | R2 | 中/低 |
| 0x0201 `robot_id` / `level` | 固件与实车匹配自检：红蓝或编号刷错、等级与参数表不符时立刻报出来 | 诊断 | R2 | 中/低 |
| 0x020D/0x0120 哨兵 | 姿态切换、复活确认、远程兑换、脱战判定 | 哨兵策略 | R6 | 兵种 |
| 0x020E/0x0121/0x0A0x 雷达 | 双倍易伤、密钥、加固区、对方位置 | 雷达 | R6 | 兵种 |
| 0x0310/0x0311 自定义终端 | 场内调试/遥测通道、操作手 PC 的视觉目标、终端上的自定义文本/图表 | PC + MCU | R6 | 中/高 |
| 0x0301 队内自定义 | 雷达/哨兵把粗目标位置广播给步兵（自瞄前置） | 队内 | R2 后 | 中/中 |

### 5.2 第一批（R2–R4）就能变现的五件事

1. **HUD（0x0301）**：选手端已经显示裁判系统的血量/热量/弹量/倒计时/增益/判罚，**HUD 不重复这些**，只画它不知道的机器人自身状态。第一版建议 7 个图形：云台模式（HOLD/RATE/ABS/自瞄接管）、自瞄目标误差、IMU 状态 + yaw/pitch、安全门/急停、关节最高温度、摩擦轮目标与实测、我们估的功率与限幅。子内容 0x0104 一帧 7 个，10 Hz 一轮。
2. **比赛阶段联动（0x0001/0x0002/0x0104）**：`game_progress` 不是"比赛中"时不接受开火；红牌/判负时立刻停火并把安全门锁上（由仲裁执行）。注意 0x0104 是发给**被判罚方全体**的，`offending_robot_id` 可能是我方队友——要区分"自己吃了判罚"与"队友吃了判罚"（前者锁车，后者只提示）。台架上没有裁判系统时，用 profile 参数关掉这条门控，别让它妨碍调试。
3. **链路判活与降级（全部命令，按最近一帧）**：500 ms 没有帧 → `referee.link.connected = false`；依赖这条串口的功能（HUD 的发送、地图点选、门控）暂停，**但安全门与云台不受影响**。注意"裁判系统离线"**不能靠 HUD 提示**——HUD 也走这条串口，离线时它发不出去；要用板载蜂鸣器/灯条或上位机链路来提示。这一条决定了"比赛中裁判系统偶发丢包"不会让车瘫掉。
4. **地图点选 → 云台（0x0303 + 0x0203）**：云台手在选手端大地图上点一个位置，机器人收到目标坐标；用**机器人自己的位置与朝向**（0x0203）算出"相对当前 yaw 的转角"，云台按 `imu.attitude` 的当前 yaw 加这个转角转过去。用相对转角的好处是**不需要知道场地"正北"与 IMU 世界系的关系**，1 Hz 的位置/朝向误差对"转过去看一眼"足够（10 m 外 0.3 m 位置误差约 2°）。如果点的是对方机器人（`target_robot_id != 0`），步兵没有对方位置，只能把它当作"关注这个 ID"交给自瞄/视觉。
5. **命中/受击反馈（0x0206/0x0207）**：装甲 ID 换成车体方向（车体坐标系里 4 块装甲的位置在 params 里配），驱动云台/底盘的受击反应（选手端已有受击指示，HUD 只在需要时补一个箭头）；`hit_sequence` 去重后计数，配合 0x0207 的射速/初速做"打了多少发、中了多少发"的统计（自瞄调参的现成指标）。注意 0x0206 是裁判系统**本地判定**，实际是否受伤以服务器为准——受击反应可以立刻做，涉及战术决策（例如撤退）时宁可保守。

### 5.3 等底盘/发射/自瞄能力（R5）

- **功率监督**：`chassis_power_limit_w` 是上限，`buffer_energy_j` 是缓冲。协议只给 10 Hz 的缓冲能量，不给瞬时功率（0x0202 前 8 B 全保留），所以做法是"本地功率估计（电机指令折算）+ 缓冲能量的慢速反馈"：缓冲低于下限就降额，高于上限就放开。控制带宽只有约 2 Hz（10 Hz 采样 + 130–200 ms 延迟），**只能做监督，不能做快速限流**。
- **热量监督**：`heat_17mm` 10 Hz + 本地按发弹积分，算出剩余可发数与可持续射速；开火前判断"这一发打出去会不会超"，超了就停射（比超热量被判罚便宜）。注意 2027 的 0x0206 不再给"热量超限扣血"的原因，**违规只能自检**。
- **发射许可**：弹量、热量、比赛阶段、存活状态四个条件合成一个许可位，交给发射能力。
- **初速闭环**：`bullet_speed_limit_mps` 是上限，`initial_speed_mps` 是实测；摩擦轮的目标转速按实测修正。

### 5.4 兵种限定（R6）

- **哨兵**（0x020D + 0x0120 + 0x020B）：姿态（进攻/防御/移动/强化）与弱化剩余时间、脱战、免费/付费复活、远程兑换弹量与血量。可以做"自动复活 + 自动兑换 + 按血量/热量切姿态"的闭环，但注意所有兑换请求必须**单调递增**，乱改会被服务器判为不合法。
- **雷达**（0x020E + 0x0121 + 0x0A01–0x0A06 + 0x0305）：双倍易伤触发、干扰波密钥验证（ASCII）、装甲加固区；0x0305 是雷达向全队选手端上传位置（≤5 Hz，48 B），需要雷达侧自己组帧发。
- 这两块都不该现在做：没有兵种就没有验收条件；先把常规链路的通用部分做扎实。

### 5.5 跨用途

- **IMU 世界系对齐（实验）**：0x0203 的 `angle_deg` 是测速模块（场地定位）给出的绝对朝向，1 Hz。可以用"底盘朝向 = IMU yaw − yaw 关节角（符号按装配核对）"与它做慢速对齐，得到"场地系 ↔ IMU 世界系"的偏移，从而让视觉给的世界系目标、地图点选都变成绝对方向。风险：定位模块离线/跳变、量化噪声、滞后；建议只在低速/静止时更新，带离群剔除，并且**只做慢速修正，不覆盖 yaw 零点**。收益是自瞄与导航都用同一套世界系。这条先做实验（R2 之后可单独验），不急。
- **赛后回放**：把 0x0001/0x0003/0x0201/0x0202/0x0206/0x0207 按 10 Hz 存进 `.axi_bss`（5 min × 10 Hz × 24 B ≈ 72 KB；AXI 的 320 KB 已被云台录制占 160 KB，还剩约 160 KB），赛后用 Python 画热量/功率/血量曲线，复盘"为什么被罚超热量"。与云台录制的做法相同。
- **队内共享（0x0301 的 0x0200–0x02FF）**：雷达/哨兵把粗目标位置（12–20 B）广播给步兵，自瞄先用它做前置，再用视觉精修。带宽够（额度内），但需要队内约定子内容 ID，建议写进 `docs/` 的队内协议，别各写各的。

### 5.6 不建议做

- **在 MCU 上实现 MQTT/Protobuf**：自定义终端的协议栈属于操作手 PC，MCU 只搬 0x0311 的字节。把 protobuf 塞进固件会引入堆/异常/大依赖，违反本仓的 `-fno-exceptions`、无堆约束。如果队内自定义终端是自己写的，0x0311 的 60 字节里直接定自己的二进制格式（小端、定长），不必用 protobuf——两边都是自家代码，没必要引入编码层。
- **把裁判系统数据放进控制环**：130–200 ms 延迟 + 1–10 Hz，做反馈会振荡。
- **让安全依赖裁判系统**：安全仍是急停 + 指令超时 + 安全门；裁判系统只提供"事实"和"门控条件"，且门控可以按 profile 关掉。
- **把选手端已有的裁判系统数据再画一遍**：重复、占 0x0301 额度，还可能出现两份不一致（选手端 1–3 Hz、HUD 10 Hz）；HUD 只画机器人自身状态。
- **照抄公开的 RM 裁判系统库**：布局代差（§1.5）。
- **一开始就发 0x0310（300 B）**：超过 `MAX_WRITE_LENGTH`，要改契约常量与 `.dma_buffer`；等图传阶段再评估。
- **在能力外再开一个 0x0301 写者**：HAL 是单写者，两个写者会在 DMA 上打架。

### 5.7 优先级建议

```text
价值
 高 │  HUD(R3)        功率/热量监督(R5)      地图点选-云台(R4)
    │  阶段/判罚联动(R4)   【队内共享】          位置→世界系对齐
 中 │  命中反馈(R3)     弹量/初速(R5)         自定义终端(R6)
    │  RFID/增益        IMU 对齐实验           赛后回放
 低 │  飞镖/工程相关     雷达/哨兵(R6，兵种)    0x0305 上传
    └──────────────────────────────────────────────────────────
      低                     中                      高   成本
```

先做落在"高价值/低成本"格子的：HUD、阶段联动、地图点选、命中反馈；功率/热量监督价值最高但依赖底盘/发射能力，R5 再做。

---

## 6. 风险与待核对

| # | 事项 | 为什么 | 怎么核 | 不核的后果 |
|---|---|---|---|---|
| K1 | DM-MC02 上哪个接插件是 USART10 / UART7 / USART1 | 决定"零改动"是否成立 | 看板子丝印/原理图；用 `replay.py` 从 PC 往各口发帧，看 `report().rx_bytes` | 接错口，一动不动 |
| K2 | 电平（3.3 V/5 V TTL）与共地 | 电源管理模块 User 口的电平与 DM-MC02 IO 是否兼容 | 万用表/示波器量电平；不确定时串 100 Ω–1 kΩ 限流再试 | 损坏 IO 或收不到 |
| K3 | 2027 的键鼠到底走 0x0304 还是 0x0311 | 2027 文档删掉了 0x0302/0x0304，但"官方选手端"来源仍需一条路 | 接选手端抓图传口字节；问组委会/看选手端文档 | 键鼠功能做错方向 |
| K4 | 0x0308/0x0110 的 UTF-16 是 LE 还是 BE | 原文只提醒"注意大小端" | 上板发一句中文看显示 | 乱码 |
| K5 | 0x0203 的"正北"与场地 +Y 的关系 | 世界系对齐要用 | 把车摆在已知朝向，读 `angle_deg` | 对齐差 90°/180° |
| K6 | 场地坐标与己方/对方半场的符号 | 地图点选要算方位 | 同上，点地图上已知点看坐标 | 云台转向反了 |
| K7 | 规则常数：每发热量、基地/缓冲上限、血量上限 | 派生量与 λ 要用；协议不给 | 2027 规则手册 | 弹数/额度算错 |
| K8 | 0x0104 判罚时是否立刻锁车 | 规则与战术取舍 | 负责人/规则组确认 | 该停没停/不该停停了 |
| K9 | 图传口 921600 的缓冲与轮询 | 256 B 只有 2.8 ms 余量 | 上板压测丢字节计数 | 键鼠丢包、粘包 |
| K10 | 裁判系统在台架上是否可用 | 没有电源管理模块时只能回放 | 借用/购买；否则全部用 `replay.py` | 上板验证只能等比赛 |

---

## 7. 要你决定的 8 件事

| # | 问题 | 推荐 | 理由 |
|---|---|---|---|
| Q1 | 先做常规链路还是等图传一起做 | **先常规链路（R1–R4），图传 R6** | 常规链路信息量最大、零硬件改动；图传要改波特率与缓冲，且键鼠格式待核（K3） |
| Q2 | 接哪个口 | **先 USART10（`board::UART_10`），不通再换 UART7/USART1** | 零生成区、零 port 改动；后两者只需加一行映射（K1） |
| Q3 | topic 怎么拆 | **按 §3.7 拆 8 个（≤64 B），原始快照留在能力里** | 不碰 `MAX_MESSAGE_SIZE`，关中断时长短；调试用 EmberProbe 看快照 |
| Q4 | 0x0301 由谁发 | **referee 能力独占该口，HUD 自己画** | HAL 单写者；组帧只在一处；避免两个写者抢 DMA |
| Q5 | 别的能力要发消息怎么办 | **加 topic 请求（如 `referee.tx_request`），referee 统一调度** | 保持单写者与额度集中；现在没有这种需求，等 R6 再定 |
| Q6 | 裁判系统要不要参与安全 | **不参与硬路径**；只提供事实与门控条件，`require_referee` 按 profile 开关 | 比赛现场丢包/重启不能瘫车；台架也能调试 |
| Q7 | `referee.operator_input` 的发布者 | **仍是 `app/referee`（图传口归它）**，名字不变 | 与 plan.md 一致；topic 按发布者分文件的约定不破 |
| Q8 | 协议版本怎么管 | **把 V1.0.0 的字段表入 `docs/`，代码里 `PROTOCOL_VERSION` 常量，升级先改摘录与生成器** | 下一赛季改布局时，diff 从摘录开始，不靠记忆 |

如果 Q1–Q3、Q6 同意，R1 与 R2 可以立即开始，R1 是纯宿主工作，不占硬件。

---

## 8. 参考与复现

- 协议原文：`RoboMaster 2027 机甲大师高校系列赛通信协议 V1.0.0（20261029）.pdf`（85 页，2026-10-29）。本仓不收录 PDF，字段表见[协议摘录](协议摘录.md)。
- 对照：2025 赛季 V1.7.0 英文版（官方 CDN，`RoboMaster Referee System Serial Port Protocol V1.7.0（20250106）.pdf`），只用来核对差异。
- 本仓相关：`src/hal/uart.hpp`、`platform/st/dm_mc02/port/uart.cpp`、`platform/st/dm_mc02/board/board.hpp`、`src/utils/crc/`、`src/middleware/topic/topic.hpp`、`app/remote/`、`tool/robolink/make_golden.py`、`test/host/CMakeLists.txt`。
- 复现 CRC 锚点（Python，一分钟）：

  ```python
  TABLE = []
  for i in range(256):
      v = i
      for _ in range(8):
          v = (v >> 1) ^ 0x8C if v & 1 else v >> 1
      TABLE.append(v)

  def crc8(data, initial):
      crc = initial
      for byte in data:
          crc = TABLE[crc ^ byte]
      return crc

  assert crc8(b"123456789", 0x00) == 0xA1   # CRC-8/MAXIM 的 check
  assert crc8(b"123456789", 0xFF) == 0x0B
  ```
