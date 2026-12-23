# 架构判据与依赖规则（foray_mcu）

> **版本**：v2.26（2026-12-15）。修订记录见文末附录。
> **权威来源**：[decision.md](../../decision.md) 中的 Accepted 条目，v2 起以 Decision-20261027-01 为准。[评审报告 v1.0](reviews/2026-10-25-foray_mcu-架构评审报告.md) 是历史记录，与本文件冲突的部分以本文件为准。
> **修改流程**：新增或修改规则、例外、白名单，先在 decision.md 登记，再改本文件和对应的 CI 检查（§10）。

## 0. 怎么用

- **写新代码前**：按 §2 判定位置，按 §3 的机制写，按 §5 核对依赖。
- **评审 PR**：对照 §5 的规则表和 §7 的例外登记。违反规则又不在例外表里的改动，不合并。
- **已定、未实施的方向**（Decision-20261204-02，按 [plan.md](../../plan.md) 阶段 G 实施）：参数的通信口（G4b，协议未定，§3.10）。G5b、G5c 已取消（Decision-20261215-03）。G4b 落地之前，本文件描述的是现状：新代码按现状写，由 G4b 统一改。进度只记在 plan.md。

## 1. 原则与术语

### 1.1 原则

1. **以负责人的骨架为准重建**。迁移源只作参考与零件来源：写得好的算法和驱动（PID、VQF、EKF、BMI088、DJI 电机协议等）直接搬来，按新契约适配；不为保持旧结构做妥协。
2. **先框架，后能力**。框架（`src/` + `platform/` + `cmake/`）建成并验证好用之后，再在其上重建能力。
3. **按模块验证**。宿主单元测试、`test/data` 录制数据回放、实机检查清单。"与旧固件逐符号一致"的判据只用到 P2.5。
4. **框架不含产品**。`src/`、`platform/`、`cmake/` 不引用 `app/`、`config/`。框架要能给其他小项目（如 MSPM0 裸机）复用。
5. **静态与确定性**。无堆分配；C++17，`-fno-rtti -fno-exceptions -fno-threadsafe-statics`；热路径不用虚函数，唯一的例外是硬件契约的接口类（§3.1，每次调用多两次读内存）。

### 1.2 术语

| 术语 | 含义 |
|---|---|
| 框架 | `src/` + `platform/` + `cmake/`：与产品无关，能独立构建，能裸机构建 |
| 产品 | `app/` + `config/`：本仓的 RM 下位机固件 |
| 能力（capability） | 一类行为，如 imu、chassis、gimbal、remote、launch、link。一个能力对应一个 target |
| topic | 一种数据的发布/订阅通道：最新值语义，单发布者（§3.4） |
| profile | 兵种 × 板：用哪块板、链接哪些能力、什么参数。只含数据 |
| assembly（组合根） | 按 profile 构造对象、注入参数、定义任务表、实现启动入口；只被最终固件链接 |
| 契约 | `src/hal`（硬件资源）、`src/hal/os`（临界区、时基、信号）、`src/boot`（启动入口）中的接口头 |
| port | 某块板对契约的 C++ 实现，可以直接使用厂商 HAL |
| board | 某块板的物理资源对象（hal 接口的实现）、能力常量、引脚、链接脚本 overlay |
| 生成区 | CubeMX 产生的文件（`cubemx/`）：只能重新生成；USER CODE 区只允许写启动入口调用（§6） |

## 2. 目录与分层

### 2.1 目录总览

```text
foray_mcu/
├── src/                      框架：与产品、板都无关；零 RTOS；只靠 platform/mock 就能在宿主机构建
│   ├── hal/                  硬件契约（每类外设一个抽象接口类）：can、gpio、nvs、pwm、spi、uart、usb_cdc，callback、init
│   │   └── os/               OS 契约：单调时基、临界区、信号（等待/唤醒）；线程、互斥、队列、定时器（只给调度器，规则 20）
│   ├── boot/                 启动入口 boot.h（extern "C"）：生成区只调它
│   ├── utils/                无领域含义的基础件：math、crc、concurrency（SPSC 队列、最新值邮箱）
│   ├── middleware/           给能力用的运行期机制与服务：建立在契约与基础件之上
│   │   ├── scheduler/        任务运行器：按组合根的任务表运行任务；有线程的实现建线程，裸机上在主循环里轮询
│   │   ├── topic/            topic 机制：最新值、单发布者、可在中断里发布、可阻塞等待
│   │   ├── robolink/         上位机链路协议 RoboLink v0.2：组帧、解析、消息编解码、连接会话
│   │   ├── param/            可调参数：字段表与编译期核对、参数组、登记表、Flash 快照存储（§3.10）
│   │   ├── record/           录制缓冲：控制块 + 组合根给的缓冲，调试器导出（§3.10）
│   │   └── fsm/              通用状态机
│   ├── lib/                  领域算法：control（pid、slope、heater_control、state_feedback）、estimate（vqf、eso 等）、filter、kinematics、component
│   ├── driver/               设备驱动与设备协议：can_bus（CAN 总线分发）、motor（joint；dji、dm）、bmi088、buzzer、ws2812、protocol/{dji,dm,sbus}
│   └── third_party/          vendor 进来的外部生成头（预留，现在为空）
├── platform/                 厂商 / 板两级
│   ├── st/                   厂商：ST
│   │   ├── common/           ST 各板共用：board/（实现类的声明）、port/（Notifier、hal2/ 的 HAL2 外设实现）
│   │   ├── dm_mc01/          DM-MC01（STM32C593）：同样的目录，port/ 只有映射表、入口与 FreeRTOS 的接入
│   │   └── dm_mc02/          DM-MC02（STM32H723）：board.cmake + CMakeLists.txt
│   │       ├── cubemx/       CubeMX 生成物（冻结）
│   │       ├── port/         hal 与 hal/os 中和芯片相关部分的 C++ 实现（时基、临界区、OS 实现的板级钩子）、HAL 回调
│   │       └── board/        board.hpp：物理资源对象、外设个数、能力常量；peripherals.hpp：实现类的声明；overlay.ld：自定义段
│   ├── os/                   OS 契约按 OS 的实现，与芯片无关：freertos/（每块板用自己的 FreeRTOS 头编一份）、baremetal/；板级钩子的声明 os_port.hpp
│   └── mock/                 hal 与 hal/os 的宿主替身：测试控制时间、注入外设输入、检查输出（mock_hal.hpp）
├── app/                      产品：RM 能力
│   ├── topics/               本产品全部 topic 的清单（消息类型 + topic 实例），集中一处
│   ├── actuator/             安全门：按 safety.stop 集中禁止关节出力（§3.8）
│   └── <capability>/         imu、chassis、gimbal、remote、launch、pc_link……（框架验收后重建）
├── config/
│   ├── profiles/<兵种>_<角色>_<板>/   profile.cmake（选板、选角色、选能力、选 OS）+ params.hpp（constexpr 参数）
│   └── assembly/             组合根：每个 profile 一个源文件
├── test/host/、test/data/    宿主测试、录制数据
├── tool/                     烧录、调试、CI 检查、新增能力的脚手架（scaffold）；将来的 topic 清单生成器
└── docs/
```

### 2.2 代码放哪里

按顺序问，第一个回答"是"的问题决定位置：

1. **是 CubeMX 或厂商产生的吗？** → `platform/<厂商>/<board>/cubemx/`，只能重新生成；厂商库同理，不手改。
2. **直接调用厂商 HAL、寄存器或 RTOS 实现吗？** → 实现契约的放 `platform/<厂商>/<board>/port/`；OS 契约中与芯片无关、只调 RTOS 的实现放 `platform/os/<OS>/`；板的物理资源、能力常量、引脚放 `platform/<board>/board/`。
3. **描述某个兵种 × 板吗**（用哪些能力、什么参数）？→ 数据放 `config/profiles/`；对象构造、参数注入、任务表、启动入口的实现放 `config/assembly/`。
4. **是 RM 专用的吗？** → 行为放 `app/<capability>/`；产品的 topic 定义放 `app/topics/`。
5. **与产品和板都无关吗？**
   - 没有领域含义、哪一层都可能用（数学、容器、并发原语、校验）→ `src/utils/`；
   - 领域算法（控制、估计、滤波、运动学、执行器骨架）→ `src/lib/`；
   - 设备驱动与设备协议 → `src/driver/`；
   - 给能力用的运行期机制与服务（发布/订阅、状态机、任务调度、可调参数、录制、链路协议；将来的调试遥测）→ `src/middleware/<名>/`。topic 只有机制，不含任何具体 topic。

   只有一个产品用的，留在 `app/`，不为尚未出现的项目预先抽象。
6. **只为测试而存在？** → `test/`。**构建之外的工具**（烧录、调试、生成、检查）→ `tool/`。

### 2.3 框架（`src/`）子层

| 子层 | 内容 | 可以依赖 | 不得依赖 |
|---|---|---|---|
| `hal/` | 硬件资源契约（§3.1） | 标准库、`hal/os` | 厂商头、RTOS、其他层 |
| `hal/os/` | 单调时基、临界区、信号；线程、互斥、队列、定时器（§3.2，后四个只给调度器，规则 20） | 标准库 | 同上 |
| `boot/` | 启动入口声明（§3.3） | 标准库 | 同上 |
| `utils/` | 数学（向量、四元数、矩阵）、CRC、并发原语（`concurrency`：SPSC 队列、最新值邮箱 seqlock）。每个子目录一个 target `utils_<名>` | 标准库 | 其他所有层（包括迁移期的构建开关 `legacy_build_options`） |
| `middleware/` | 给能力用的运行期机制与服务：`topic`（§3.4）、`fsm`（通用状态机）、`robolink`（上位机链路协议，§3.9）、`scheduler`（任务运行器，§3.5）、`param`（参数组、登记表与 Flash 存储，§3.10）、`record`（录制缓冲，§3.10）；将来按需加调试遥测，新增先登记 | `utils`、`hal/os`、中间件内部（无环）；传输与存储类服务另可依赖 `hal`（现在只有 `param` 用 `hal::nvs`） | `driver`、`lib`、`app`、RTOS |
| `lib/` | 领域算法；层内无环（`component` → `control`）；数学基础在 `utils/math` | 标准库、`utils`、`lib` 内部 | `hal`、`driver`、`middleware` |
| `driver/` | 设备驱动与设备协议 | `hal`、`hal/os`、`lib`、`utils`、驱动内部 | `middleware`、`app`、RTOS |
| `third_party/` | vendor 的外部生成头，固定版本 + sha256 | 标准库 | 手工修改 |

- 驱动不发布 topic：驱动要能脱离本产品的 topic 清单复用，由能力把驱动的数据发布出去。
- topic 只依赖 `utils` 与 `hal/os`，裸机与宿主测试都能用。
- `middleware` 只收与产品无关、给能力用的运行期机制与服务（topic、状态机等）。硬件契约、无领域基础件、算法、设备驱动各有其层，不放这里，避免它变成杂物间。
- driver 与 lib 不依赖 middleware：状态机是给能力组织模式与流程用的；驱动内部的少量状态自己处理（Decision-20261027-02）。

### 2.4 产品（`app/`、`config/`）

| 位置 | 内容 | 可以依赖 | 不得依赖 |
|---|---|---|---|
| `app/topics/` | 全部 topic 的消息类型与实例（§3.4） | `middleware/topic`、标准库 | 能力实现、RTOS、`lib` 类型（消息只用标准标量与定长数组） |
| `app/<capability>/` | 能力实现（§3.5） | `hal`、`hal/os`、`utils`、`middleware`、`lib`、`driver`、`app/topics` | RTOS、`platform`（含 `board.hpp`）、`config`、其他能力 |
| `config/profiles/` | `profile.cmake` 与 `params.hpp`（§3.6） | 能力的配置类型头、标准库 | 任何逻辑代码 |
| `config/assembly/` | 组合根（§3.6） | 全部能力、`middleware/scheduler`、profile、`board.hpp`、`boot`；OS 实现（按 profile 的 `OS` 链接，只在链接期） | RTOS 头；被固件以外的任何 target 依赖 |

## 3. 关键机制

### 3.1 硬件契约 `src/hal`

契约 v1 于 F2 第 5 步定稿（Decision-20261101-01）；G2 把写法改为命名空间 + 自由函数 + 不透明句柄（Decision-20261204-03），G2b 改为虚接口（Decision-20261204-04）。两次都只改写法，函数、参数、返回值与语义不变。

- **写法：抽象接口类 + 平台实现类 + 对象注入**。每类外设一个命名空间 `hal::<外设>`，里面是结果枚举、POD 结构与一个抽象接口类，接口的成员函数全是纯虚函数。port、mock、host_sim 各派生一个实现类；组合根把实现对象注入驱动与能力，驱动拿接口的引用调用：

  ```cpp
  // src/hal/can.hpp（节选）
  namespace hal::can
  {
  inline constexpr std::size_t MAX_DATA_LENGTH{8U};
  enum class SendResult : std::uint8_t { QUEUED, QUEUE_FULL, NOT_READY, BUS_OFF, INVALID_ARGUMENT, ERROR };
  struct Frame { /* … */ };

  class Bus
  {
    public:
      Bus(const Bus &) = delete;
      Bus &operator=(const Bus &) = delete;

      [[nodiscard]] virtual bool claim_receiver() noexcept = 0; // 每条总线一个接收方
      [[nodiscard]] virtual SendResult send(const Frame &frame) noexcept = 0;
      [[nodiscard]] virtual ReceiveResult receive(Frame &frame) noexcept = 0;
      [[nodiscard]] virtual bool set_receive_notification(Callback callback, void *context) noexcept = 0;
      [[nodiscard]] virtual Statistics statistics() const noexcept = 0;

    protected:
      constexpr Bus() noexcept = default;
      ~Bus() = default; // 非虚析构（规则 19）
  };
  }

  // platform/st/dm_mc02/board/peripherals.hpp：实现类的声明，不含厂商类型
  namespace port::can
  {
  class Bus final : public hal::can::Bus
  {
    public:
      constexpr explicit Bus(std::uint8_t index) noexcept : index_{index} {}
      [[nodiscard]] hal::can::SendResult send(const hal::can::Frame &frame) noexcept override;
      // …
    private:
      std::uint8_t index_; // port 外设表的下标
  };
  }

  // platform/st/dm_mc02/board/board.hpp
  inline port::can::Bus CAN_1{0U}; // constexpr 构造：常量初始化，放在 .data，没有全局构造

  // 组合根把对象注入驱动；驱动存引用，调用时 bus_.send(frame)
  device::CanBus g_can_1{board::CAN_1};
  ```

- **外设与接口类**：

  | 命名空间 | 接口类 | 说明 |
  |---|---|---|
  | `hal::gpio` | `Pin` | 输入、输出、外部中断 |
  | `hal::pwm` | `Channel` | 频率与占空比都可以改 |
  | `hal::can` | `Bus` | Classic CAN |
  | `hal::spi` | `Device` | 总线 + 片选 |
  | `hal::uart` | `Port` | 字节流 |
  | `hal::usb_cdc` | `Port` | 虚拟串口字节流 |
  | `hal::nvs` | `Region` | 可整区擦除的 Flash 区；写不等待，忙时返回 `BUSY` |

  `hal::uart::Port` 与 `hal::usb_cdc::Port` 的读写成员函数同名同参数（`read`、`write`、`WriteResult`）：处理字节流的模板直接调用 `port.read(…)`。两者仍是两个接口，统一成一个字节流接口等 G4 再定。
- **接口类的约束**（规则 19）：
  - 析构函数是 `protected` 的非虚析构：对象不经基类指针删除；虚析构会生成引用 `operator delete` 的删除析构函数，把堆链接进固件；
  - 不能拷贝：驱动在构造时拿引用；`Config` 里要在 `init()` 时赋值的，存指针，`init()` 里检查不为空；
  - 只有 `platform/`（port、mock、host_sim）派生接口类。别处要包装外设（如录制、故障注入），先在 decision.md 登记例外。
- **实现对象**：
  - **port**：实现类只存 port 外设表的下标（`std::uint8_t`）；收发队列、统计、通知等状态仍在 port 的表里，成员函数在 `port/<外设>.cpp` 实现。类的声明在 `board/peripherals.hpp`（不含厂商类型），对象在 `board.hpp` 里定义；两个头只给组合根与本板的 port（规则 1）。表长有 `static_assert` 核对 `board.hpp` 的个数，port 里的越界检查留作防御；
  - **mock**：替身类（`mock::can::Bus`）带自己的状态，新建就是初始状态，测试之间不共享，没有 `reset()`。控制函数是替身的成员函数（`bus.inject(frame)`、`bus.pop_sent(frame)`）。SPI 的替身设备挂在一条替身总线（`mock::spi::Bus`）上，同总线的设备互相占用；
  - **host_sim**：`host_sim::usb_cdc::Port`（`platform/host_sim/host_usb_cdc.hpp`，PTY），组合点建一个对象注入 `PcLink`。
- **运行开销**：每次调用经虚表多两次读内存；port 的函数本来就跨文件调用、不内联，差别只在这里。每个外设对象多一个虚表指针（DM-MC02 共 20 个对象），每个实现类一张虚表。
- **`hal::nvs` 是块设备**（Decision-20261125-03；G4 改成不等待，Decision-20261205-02）：一个对象 = 一块可整区擦除的 Flash 区，语义不隐藏物理约束：
  - `write()` 只能写在擦除态上、按 `write_granularity()` 对齐、一次不跨 256 B 页；数据交给存储器就返回 `OK`，编程在后台完成；
  - 存储器正在编程、擦除，或另一个调用正在用这颗芯片时，`busy()` 为 true，`read()`、`write()` 返回 `BUSY`（什么都没做，以后再试）。`busy()` 在任务与框架中断里都能调用；`read()` 只在任务里调用；
  - `erase()` 整区、阻塞到擦完、只在启动期调用；
  - 启动期（`boot_init()`，单线程、中断开着）可以用 `hal::nvs::wait_until_idle()` 忙等；任务里遇到 `BUSY` 下一拍再试，不等。几个区共用一颗芯片时，由实现在临界区里抢"正在用"标志，不用互斥量；
  - 掉电时最后一次写可能不完整，记录层用 CRC 兜住。日志式记录（`estimate::BiasStore`、`param::Store`）建在它上面；`src/lib` 不直接依赖 `hal`，`BiasStore` 的存储后端是函数指针（`BiasStore::Storage`，写返回 `OK`、`BUSY`、`FAILED`），由能力接到 `hal::nvs::Region`；
  - DM-MC02 的三个区都在外部 Flash（OCTOSPI2，8 MB）上，内部 Flash 只放程序：`NVS_BIAS`（`0x000000` 起 128 KB，零偏记录）、`NVS_PARAM`（`0x020000` 起 128 KB，参数快照）、`NVS_TEST`（`0x7F0000` 起 64 KB，bringup 自检）。实现只用间接模式与单线命令，发出页编程后由自动轮询的中断清掉"编程中"；读不到芯片时三个区都返回 `NOT_READY`，不让启动失败。烧录不碰外部 Flash，重刷固件不清记录。
- **单例不是对象**：全板只有一份的函数是自由函数：`hal::init()`、`hal::os::now_us()`。hal/os 不用虚接口：OS 对象多（任务、`Signal`、topic 的等待槽），照 `hal::os::Signal` 的写法，具体类，由 FreeRTOS、裸机或 mock 在链接期提供实现（Decision-20261204-04 第 6 点）。
- **设备不进契约**：契约头不枚举"这台车有哪些设备"。`board.hpp` 给出物理资源对象（`board::CAN_1`、`board::SPI_IMU_GYRO`）；整车用哪个资源、接哪个设备，由组合根注入驱动。
- **能力分级**：每个函数注明必选还是可选。可选能力不支持时返回 `UNSUPPORTED`（或 `false`），板级用 `board.hpp` 的 `constexpr` 常量声明（如 `board::SPI_ASYNC`）。要求可选能力的驱动给出编译期常量（`device::Bmi088::REQUIRES_SPI_ASYNC`），组合根 `static_assert`；能回退的驱动在运行期回退（WS2812 遇到 `UNSUPPORTED` 改用阻塞发送）。
- **类型**：只用 `enum class`、POD 结构与抽象接口类，放在外设的命名空间里（`hal::can::Frame`），枚举只定义一份；不出现厂商或 RTOS 类型。时间参数用 `hal::os::Microseconds`。
- **回调**：`hal::Callback`（`void (*)(void *context) noexcept`，`src/hal/callback.hpp`），在框架中断里执行，只做取数据、发布 topic、`Signal::notify()`。
- **文档**：每个函数注明在任务还是中断里调用、是否阻塞。
- **初始化**：`hal::init()` 由 port 实现，组合根在 `boot_init()` 里调用；生成区不直接调用 port，只有 USB 生成桩例外（Q8 方案①，§6）。
- **没有采用的写法**：自由函数 + 不透明句柄（G2 的写法，被 Decision-20261204-04 取代）、`enum class` 句柄、模板句柄 `Handle<Tag>`、运行期按名字查找外设，理由见 Decision-20261204-03 与 Decision-20261204-04。

### 3.2 OS 契约 `src/hal/os`

契约 v1 于 F1 第 3 步定稿（Decision-20261031-01～03）；G3 补上线程、互斥、队列、定时器，实现移到 `platform/os`（Decision-20261205-01）。

- **时基**（`clock.hpp`）：
  - `now_us()` 返回 `Microseconds`（`std::uint32_t`），单位固定 1 µs，按 2^32 回绕（约 71.6 分钟）；任务、中断里都能调用；
  - 换算辅助 `elapsed_us`、`has_elapsed`、`to_seconds` 是 `constexpr`，两个时刻一律用无符号差比较；
  - 数据新鲜度用 `Freshness`（`constexpr`）：过期一次就锁存为失效，下一次收到才恢复，每轮都要调 `update`；只比时刻差的判断在断更超过半个回绕周期后会重新成立，不能用来判新鲜（Decision-20261223-02）；
  - topic 的时间戳、`Signal` 的超时都用这个单位。周期级计数器与忙等延时不进 v1。
- **框架中断与框架线**：每块板一条框架线，RTOS 板与 RTOS 允许调用中断 API 的最高优先级相同（DM-MC02 为优先级 5）。不高于这条线的中断是框架中断，可以使用框架；线以上的中断不得调用 RTOS，也不得使用框架（`hal::os`、topic），只能自己处理数据，再经框架中断或任务转交。
- **`CriticalSection`**（`critical_section.hpp`）：
  - RAII 守卫，构造时保存原状态并屏蔽全部框架中断，析构时恢复，可嵌套；任务与框架中断里都能用；
  - Cortex-M3/M4/M7 用 BASEPRI，Cortex-M0+ 用 PRIMASK，Cortex-R5 屏蔽 IRQ；
  - 临界区内不得阻塞，不得调用 RTOS API 与 `Signal`。
- **`Signal`**（`signal.hpp`）：二值信号，`notify()` 留下一个通知，`wait(timeout) -> bool` 取走它，没有时睡眠到通知或超时：
  - 通知不丢：`notify()` 早于 `wait()` 时，下一次 `wait()` 立即返回 true；多次 `notify()` 合并成一次；
  - 一次一个等待者：每次 `wait()` 时登记、返回时注销。不同任务可以先后等同一个 `Signal`，一个任务可以先后等多个；
  - true 只说明"上次取走之后有过 `notify()`"，调用方醒来后重新检查条件；
  - `notify()` 在任务与框架中断里都能调用，`wait()` 只在任务里；超时常量 `NO_WAIT`、`WAIT_FOREVER`（在 `clock.hpp`，所有会阻塞的调用共用）；
  - `constexpr` 构造，可以常量初始化。
- **线程与周期睡眠**（`thread.hpp`）：
  - `Thread::start(name, entry, argument, priority, stack, stack_words)`：栈由调用方给（静态存储）；`stack_free_words()` 读栈的历史最少剩余；
  - `Priority` 为 1–31，数字越大越高，与 RTOS 优先级一一对应；栈不小于 `MIN_STACK_WORDS`（128 字）；
  - `threads_supported()`：有内核的实现为 true，裸机为 false；
  - `PeriodicSleep`：`start(period)` 以现在为起点，`sleep()` 睡到下一个周期点。周期点按周期累加，错过的不睡、返回 false（与 `xTaskDelayUntil` 同语义）；`sleep_for(duration)`；
  - `begin_main_loop()`、`idle()` 只给运行器的裸机路径：进入主循环前、没有就绪任务时各调用；裸机实现在这里打开框架中断、推进软件定时器，其他实现是空函数。
- **互斥**（`mutex.hpp`）：`Mutex`（`init()`、`lock(timeout)`、`unlock()`），带优先级继承、不能递归，只在任务里用；RAII 的 `MutexLock`。
- **队列**（`queue.hpp`）：`Queue<T, N>`（T 可平凡拷贝，按字节拷贝）：`init()`、`send(item, timeout)`、`receive(item, timeout)`、`size()`，多对多、可阻塞；框架中断里只能 `send(item, NO_WAIT)`。
- **定时器**（`timer.hpp`）：`Timer`（`init(callback, context)`、`start(period, periodic)`、`stop()`）。回调在定时器上下文里执行（RTOS 是定时器任务，DM-MC02 上优先级 2，低于全部框架任务；裸机是运行器主循环空闲时），不得阻塞。
- **OS 对象的共同写法**（Decision-20261205-01 第 1 点）：
  - 具体类，函数体在链接期由实现提供，不用虚接口（Decision-20261204-04 第 6 点）；
  - `constexpr` 构造、全部成员零初值，全局对象在 `.bss`；不可拷贝、不可移动。`init()`、`start()` 之后实现一直引用对象，所以对象要是静态存储（全局或 `static`）；
  - 实现私有的状态放在契约里的定长字节数组（线程 128 B、互斥与队列 96 B、定时器 64 B），各实现用 `static_assert` 核对放得下；
  - 互斥、队列、定时器的 `init()` 与 `Thread::start()` 在 `boot_init_rtos()` 里或任务里调用，**不在 `boot_init()` 里**：FreeRTOS 在内核启动前进出临界区后不恢复 BASEPRI，后面的代码会收不到框架中断（§3.3）；
  - 超时都用 `Microseconds`，实际等待不少于给的时长，按实现的调度粒度向上取整；误用（临界区内阻塞、中断里取互斥等）在实现里断言。
- **谁能用**：时基、临界区、`Signal` 谁都能用；线程、互斥、队列、定时器只给 `src/middleware/scheduler`、`platform/`、`test/` 与登记过的模块（规则 20）。能力只有 `init`/`step`，线程由任务表决定。
- **实现**：
  - **和芯片相关的在板级 port**（`platform/<厂商>/<board>/port/os`）：时基用板上的 32 位定时器分频到 1 MHz（DM-MC02 为 TIM2，调试暂停时冻结）；临界区；两个只给 OS 实现用的板级钩子 `port::os::critical_section_active()`、`port::os::unmask_framework_interrupts()`，声明在 `platform/os/os_port.hpp`（DM-MC02 上是"BASEPRI 不为 0"与"BASEPRI 清零"）。
  - **和芯片无关的按 OS 放在 `platform/os/`**：
    - `freertos/`：`Signal` 用 1 号任务通知槽（槽数由板级 CMake 的编译宏设为 2，Decision-20261031-10），判断中断用 `xPortIsInsideInterrupt()`；线程、互斥、队列、定时器都用静态创建。板级 CMake 调用 `add_os_freertos(<板>)`，用这块板的 FreeRTOS 头与配置编一份 `os_freertos_impl_<板>`；
    - `baremetal/`：单线程、协作式。不能建线程；`Signal` 与队列是临界区保护的标志与环形缓冲，带超时的等待忙等（会卡住主循环，运行器只用 `NO_WAIT`）；互斥只查误用；定时器挂在链表上由 `idle()` 推进；不做低功耗。只用标准库与 `hal::os` 的时基、临界区和两个板级钩子，框架构建与 M0+ 构建都编译它。
  - profile 的 `OS` 决定固件链接哪一份（§3.6）。
  - `platform/mock`：时间由测试推进，临界区是一把进程内的锁，`Signal`、互斥、队列用条件变量并检查误用；线程是 `std::thread`；定时器在推进时间的线程里回调；`threads_supported()` 可以切成 false，测试运行器的裸机路径。

### 3.3 启动入口 `src/boot`

```c
bool boot_init(void);       // main.c：外设初始化后、内核初始化前
bool boot_init_rtos(void);  // freertos.c：创建任务（裸机实现上在这里进入主循环，不返回）
void boot_run(void);        // 默认任务：留给 assembly 的周期工作（可为空）
```

- `src/boot/boot.h` 用 `extern "C"` 声明，实现在 `config/assembly`。
- `boot_init()` 在内核初始化之前，只做不调 RTOS 的初始化（`hal::init()`、各能力的 `init()`、运行器的 `init()`）；OS 对象的 `init()` 放在 `boot_init_rtos()`（§3.2）。裸机实现上 `boot_init_rtos()` 就是主循环，`boot_run()` 不会被调用。
- CubeMX 生成的 `main.c`、`freertos.c` 只在 USER CODE 区调用这三个函数。CubeMX 再生成时会保留 USER CODE 区；这是生成区唯一允许的手工内容（§6）。

### 3.4 topic（`src/middleware/topic`）

**语义**：

| 项 | 规定 |
|---|---|
| 数据 | 每个 topic 一种消息类型；发布覆盖旧值，订阅者读最新一份。不排队，不保证每条都收到；丢了几次可以观测 |
| 发布者 | 每个 topic 只有一个发布者（指一个固件之内：板间链路两端转发的 `safety.stop`、`command.chassis`、`chassis.state` 在两个节点上由不同的能力发布；`gimbal.state` 由两轴云台或折叠云台发布，组合根只装其中一个。允许的位置列在 `arch_check.py` 的 `NODE_PUBLISHERS`，Decision-20261203-04、Decision-20261220-04）。`claim_publisher()` 每个 topic 只能成功一次，在初始化阶段调用，返回无效句柄则 `boot_init()` 失败；句柄可移动、不可拷贝 |
| 中断 | 框架中断里可以发布、可以 `update()`，不能 `wait()`；框架线以上的中断不得使用 topic（§3.2，见下方"读写竞态"） |
| 订阅 | `Subscriber` 记住自己读到的版本，一个上下文一个。`update(msg) -> bool`：有没读过的新数据才拷贝；`wait(msg, timeout) -> bool`：有没读过的就立即返回，否则睡到下一次发布或超时，只在任务里用；用 `wait()` 的先在初始化阶段 `enable_wait()` 占一个等待槽 |
| 消息 | 可平凡拷贝，不超过 `topic::MAX_MESSAGE_SIZE`（暂定 64 字节），都由 `static_assert` 检查；只用标准整数、浮点、`bool` 与定长数组 |
| 观测 | `TopicBase` 的 `name()`、`publish_count()`、`last_publish_us()`；订阅者的 `lost_count()`。调试通道经清单里的 `const TopicBase *` 数组列出全部 topic |
| 不做 | 队列、多发布者、运行期发现、回调式订阅（回调会在发布者的上下文里执行，中断里不可控） |

**实现要点**：
- 存储用单写者 seqlock（`utils/concurrency` 的 `LatestValue`）：只用原子读写与内存屏障，没有原子读改写，Cortex-M0+ 也能用（规则 13）。
- **读写竞态**（Decision-20261029-02）：读端遇到写入中途会重试，直到写端写完；如果读端在写入中途抢占了写端，单核上写端再也轮不到运行，读端无限重试。所以发布时用 `hal::os::CriticalSection` 包住写入：写入期间框架中断与任务切换都被屏蔽，读端抢占不了写端。任务之间因此没有优先级限制，框架中断里也能读。代价是每次发布关一次框架中断，时长约等于一次消息拷贝，所以消息有大小上限。临界区只屏蔽框架中断（§3.2），线以上的中断既不能发布也不能读 topic。
- 等待槽：每个 topic 固定 `WAIT_SLOTS`（4）个，用 `TopicBase::add_waiter(signal)` 登记：订阅者经 `enable_wait()` 登记自己的 `Signal`，任务运行器按 topic 触发任务时直接登记（Decision-20261031-12）。发布时在临界区外逐个 `notify()`。没有登记就 `wait()` 的，发布叫不醒它，只能睡到超时。
- 只用原子读写与内存屏障：每个计数都只有一个写者，用"读一次、写一次"更新（规则 13）。
- `Topic`、`Subscriber`、`Publisher` 的构造函数都是 `constexpr`，作全局对象时常量初始化，不依赖全局构造顺序。
- 只有头文件：`src/middleware/topic/topic.hpp`，target `middleware_topic`（Decision-20261031-05）。

**清单**：
- 产品的全部 topic 集中定义在 `app/topics/`，按发布者所属的能力分文件、分命名空间；约定与示例见 [`app/topics/README.md`](../../app/topics/README.md)。`app/topics/all.hpp` 列出全部 topic，给调试通道用。
- topic 的单位是"一种数据"，归发布它的能力所有。一个能力可以发布多个 topic（如 `topics::imu::attitude`、`topics::imu::raw`），也可以订阅任何 topic。
- 框架验证好用之后，清单改为从描述文件生成（生成器放 `tool/`）。

  ```cpp
  // app/topics/imu.hpp（示意）
  namespace topics::imu
  {
  struct Attitude
  {
      float quaternion[4];
      float euler_rad[3];
      hal::os::Microseconds timestamp_us;
  };
  inline topic::Topic<Attitude> attitude{"imu.attitude"};  // Topic 的构造函数是 constexpr，保证常量初始化
  }
  ```

**多个来源**：同一种数据有多个来源时（如遥控和上位机都能给云台指令），加一个仲裁能力：订阅各来源的 topic，按优先级与超时发布唯一的指令 topic。优先级规则因此显式、可测。

### 3.5 能力与任务

**能力**：
- 每个能力是一个 target `app_<capability>`。对外提供：
  - `Config`：POD，包含参数与驱动对象引用；
  - `init(const Config &) -> bool`；
  - `step(now)`。
- 输入输出只经 topic 与注入的驱动对象。能力零 RTOS，宿主测试直接调用 `step()`。
- 能力之间不 include 彼此的头，共享的只有 `app/topics`。

**任务**（Decision-20261031-12；G3 移入框架，Decision-20261205-01）：
- 任务表在 assembly：`constexpr std::array<scheduler::TaskSpec, N> TASKS`。每行包含：
  - 名称；
  - 栈（字，不小于 `hal::os::MIN_STACK_WORDS`）；
  - 优先级（`hal::os::Priority`，1–31，数字越大越高）；
  - 触发方式：`scheduler::every_ms(周期)`；`scheduler::on_topic(topic)`（topic 每次发布后运行一轮）；`scheduler::on_topic(topic, 超时 ms)`（另外在超过这么久没有发布时也运行一轮，Decision-20261101-03）；
  - 按顺序调用的 step 列表，最多 8 个。每个 step 是 `void (*)(hal::os::Microseconds now)`，组合根用普通函数调能力的 `step(now)`；同一轮的各 step 拿到同一个 `now`。

  ```cpp
  constexpr std::array<scheduler::TaskSpec, 2> TASKS{{
      {"heartbeat", 256U, 25U, scheduler::every_ms(1U), {heartbeat_step}},
      {"monitor", 256U, 26U, scheduler::on_topic(topics::bringup::heartbeat), {monitor_step}},
  }};
  scheduler::TaskRunner<TASKS> g_runner;
  ```
- 任务运行器 `scheduler::TaskRunner<TASKS>`（`src/middleware/scheduler`，只经 `hal/os` 碰 OS）：
  - 任务表在编译期检查；栈、线程控制块与等待用的 `Signal` 都是成员，静态分配，在 `.bss`；
  - `init()`、`start()`、`sample_stack_health()` 分别在 `boot_init`、`boot_init_rtos`、`boot_run` 里调用。组合根不用为 OS 改代码；
  - **有线程的实现**（FreeRTOS、mock）：每个任务一个 `hal::os::Thread`；周期任务用 `PeriodicSleep`，topic 任务用 `Signal`。周期不是实现调度粒度的整数倍时 `start()` 返回 false，一个线程都不建；
  - **裸机实现**：`start()` 不返回，在这里按任务表轮询。协作式、不抢占：每一圈从高优先级往低找第一个就绪的任务（同优先级按表的顺序，顺序在编译期排好），跑它一轮 step；周期点按周期累加，错过的照 FreeRTOS 的规则补跑；topic 任务用 `Signal::wait(NO_WAIT)` 判断，加上超时；进入轮询前调 `begin_main_loop()`，没有就绪任务时调 `idle()`。任务延迟的上限是最长一轮 step 的耗时；
  - 记录每个任务的运行轮数、单轮最长耗时、错过周期次数、因超时运行的轮数、剩余栈（裸机不采样，留 0）。
- 中断里只做"取数据 + 发布 topic"，计算放在任务里。示范见 `app/bringup/imu_check.cpp`：两个数据就绪中断与 SPI 完成中断在临界区内更新计数、取快照，在临界区外发布 `bringup.imu_event`；IMU 任务按它触发（Decision-20261101-03）。
- **能力的 `Config` 分两部分**：组合根注入的依赖（驱动对象、引脚等 hal 接口的指针）与 profile 给的 `Parameters`（只含数据，写在 `params.hpp`）。`params.hpp` 看不到 `board.hpp` 与驱动对象（规则 1、4），由组合根组装：

  ```cpp
  // config/assembly/bringup_dm_mc02.cpp
  g_imu_check.init(bringup::ImuCheck::Config{&g_imu, &g_heater, &board::IMU_ACCEL_INTERRUPT,
                                             &board::IMU_GYRO_INTERRUPT, params::IMU});
  ```

### 3.6 profile 与组合根

- **profile = 兵种 × 角色 × 板**，目录 `config/profiles/<兵种>_<角色>_<板>/`。一个兵种一台车，但一台车可以有云台/底盘两个节点；特性不单独建 profile，只改对应节点的 profile。`bringup_dm_mc02` 只做框架检查。
  - `profile.cmake`：`PROFILE_ID`、`BOARD`、`CAPABILITIES`（链接哪些能力 target）；`OS`（`freertos`，不写时的默认；或 `baremetal`，板卡在 `board.cmake` 的 `BOARD_OS` 里声明支持哪几种）；`BASE`（继承一层：组合根与 `params.hpp` 用被继承的 profile 的。写法是 `include` 它的 `profile.cmake`，再改 `PROFILE_ID` 与 `OS`，如 `bringup_baremetal_dm_mc02`；被继承的 profile 自己不能再有 `BASE`，Decision-20261205-01）。
  - `params.hpp`：`constexpr` 参数（PID、电机型号与 ID、机械尺寸、IMU 安装方向等）。可以 include 能力的配置类型头，只含数据。
- 唯一的构建开关是 `-DPROFILE=<名称>`。
- **assembly**：每个 profile 一个源文件 `config/assembly/<profile>.cpp`（出现第二个 profile 后再抽公共部分；有 `BASE` 的 profile 用被继承的那一份）。它负责：
  - 构造驱动与能力对象；
  - 把 board 的外设对象与 params 注入驱动与 `Config`；
  - 定义任务表；
  - 实现启动入口。
- **能力裁剪**：profile 不链接某个能力，它就不进镜像。不用 `#if`。
- **框架验证**用 `bringup_dm_mc02` profile：不含 RM 能力，链接 `app_bringup`（心跳与监视；IMU、CAN、SBUS、USB、指示的外设检查，CAN1 上的达妙电机检查，Decision-20261102-02），只演示并检查框架（plan.md F2–F4，Decision-20261031-12、Decision-20261101-03）。`profile.cmake` 的 `CAPABILITIES` 决定组合根链接哪些 `app_<能力>`。

### 3.7 板级 `platform/<厂商>/<board>/`

- "厂商 / 板"两级（Decision-20261101-04）：`platform/st/dm_mc02`。板目录名即板标识（`BOARD_ID`，target 名的后缀）；profile 的 `BOARD` 写 `platform/` 下的路径（`st/dm_mc02`）。`board.cmake` 声明 CPU、支持的 OS（`BOARD_OS`）与烧录配置。
- `cubemx/` 放生成物；`port/` 放 C++ 实现的 hal 与 hal/os 中和芯片相关的部分（每个外设一个 `.cpp`；`port/os` 是时基、临界区与 OS 实现的两个板级钩子）、HAL 回调、port 私有的 `port.hpp`（外设初始化、中断通知 `Notifier`）；`board/` 放 `board.hpp`、链接脚本 overlay。
- `board.hpp`（命名空间 `board`）只 include `hal/*.hpp` 与 `peripherals.hpp`：物理资源对象、每类外设的个数、能力常量。`peripherals.hpp` 声明 port 的实现类（`port::can::Bus` 等，不含厂商类型）。两个头只有组合根与本板的 port 能看到（`board_<板>` 的 include 路径只开到 `board/`，规则 1）。port 的外设表按初始化列表推导长度，`static_assert` 与 `board.hpp` 的个数核对。
- port 里与中断共享的状态用 `hal::os::CriticalSection` 保护（DM-MC02 的外设中断都在优先级 5，即框架线上）；接收队列用 `concurrency::SpscQueue`。
- port 与 board 用 OBJECT 库：port 里有覆盖 HAL 弱符号的回调，放进静态库会被链接器静默丢弃。
- 同厂商的板共用的代码放 `platform/<厂商>/common`（Decision-20261208-01）。`common` 不是板，没有自己的 target，源文件编进各板的 `port_<板>`：
  - `common/board/stm32_peripherals.hpp`：CAN、GPIO、PWM、SPI、UART 的实现类声明，可见范围与 `board.hpp` 相同；
  - `common/port/hal2/`：HAL2 系列（STM32C5）的外设实现、时基与临界区。每块板在自己的 `port/board_map.hpp` 里填映射表（条目类型见 `map_types.hpp`），用 `static_assert` 核对表长。
  - DM-MC02（HAL1）只共用声明与 `Notifier`，外设实现在自己的 `port/`：它是唯一的 HAL1 板，不再计划抽出 HAL1 的共用实现（Decision-20261215-03）。
- `platform/mock` 实现 hal 与 hal/os，只供宿主测试。它是测试替身，不构成 `src` 对 `platform` 的依赖。替身类在 `mock_hal.hpp`（`mock::can::Bus`、`mock::spi::Device`、`mock::gpio::Pin` 等）：测试建替身对象注入被测代码，再经替身的成员函数（`bus.inject(frame)`、`device.set_responder(…)`、`pin.trigger_interrupt()`）注入输入、检查输出；SPI 由测试登记设备应答函数，异步事务由测试经 `mock::spi::Bus::complete()` 决定何时完成。

### 3.8 电机：关节、CanBus 与品牌驱动（Decision-20261102-03）

- **能力只用关节** `device::Joint`（`src/driver/motor/joint.hpp`）：状态与指令都用 SI 单位，方向、外接传动、零点、指令超时在 `JointMechanics` 里。能力不知道品牌与型号。
- **每条 CAN 总线一个 `device::CanBus`**（`src/driver/can_bus`）：这条总线唯一的接收方，按帧 ID 把帧分给登记的驱动；登记时检查 ID 区间重叠。它不只服务电机，别的 CAN 设备也登记在这里。hal 契约不变（D9）。
- **品牌驱动**（`DjiMotor`、`DmMotor`）：一条总线上的同一品牌电机放进同一个驱动，登记到 `CanBus`，经 `JointLink` 写关节状态、取关节指令。
  - DJI 可以混接 C610、C620、GM6020（电流模式），初始化时查反馈 ID 与控制帧格的冲突；
  - 达妙启动时回读核对，通过后才能使能。
- **型号是数据**：每个品牌目录里的 `*_models.hpp`（`device::dji::M3508`、`device::dm::DM_J4310`），没有通用的型号枚举。
- **线程**：一条总线只归一个任务（D3）。总线的收（`CanBus::receive()`）、能力的控制计算、总线的发（`CanBus::transmit(now)`）在同一个任务里按 step 顺序执行，关节不做跨任务同步，控制环里不经 topic。
- **负载**：组合根用 `static_assert(can_load_percent(<驱动>::frames_per_second(…)) <= 80U)` 检查每条总线。
- **安全**：
  - `app/actuator` 的 `SafetyGate` 订阅 `safety.stop`：急停、或发布者超时时禁止它管的关节（`Joint::set_inhibited()`），要操作者重新确认才放开（D7）；发布者是仲裁 `command::Arbiter`（遥控的拨杆 → 运行功能，Decision-20261105-03）；
  - 关节的指令超时由驱动执行，超时按 0 力矩发。
- **时间戳**：帧带接收时刻（`hal::can::Frame::received_us`，Decision-20261102-04）。与本轮的 now 比较时用有符号差：时间戳可能比 now 晚一点。
- **性能**：1 kHz 控制环的上板对照见 `docs/ai/decisions/2026-11-02-电机控制环基准/README.md`。

### 3.9 上位机链路：RoboLink（Decision-20261103-01）

- **协议**：RoboLink v0.2，以 `foray_interfaces` 提交 `5973436` 的 `protocol/robolink.md` 为准。单位全 SI，时间是 MCU 的单调 µs（`hal::os::now_us()`）。
- **`src/middleware/robolink`**（只依赖 `utils_crc`，不依赖 hal）：
  - `wire`：帧层与槽位层。`FrameBuilder` 组帧，`FrameParser` 从字节流里定界（半帧、粘包、假同步），`check_frame()` 核对整帧；
  - `messages`：8 条消息的载荷，按协议的"缺失/无效语义"拒收或改写；
  - `session`：握手、判活、序号、发送调度与计数。调用方喂收到的字节、取要发的帧、告诉它发没发出去。
- **核对**：`tool/robolink/make_golden.py` 只照协议文本生成标准帧 `test/data/robolink/golden_v0_2.txt`，宿主测试逐字节对照；`tool/robolink/pc_crosscheck.cpp` 用 PC 端的编解码核对同一批标准帧。改协议先改生成器。
- **能力 `app/pc_link`**：用 `hal::usb_cdc` 收发，`imu.attitude` → `GIMBAL_ATTITUDE`，发布收到的控制快照 `pc_link.control`。第一版只记账，不执行控制快照。

### 3.10 可调参数与录制（Decision-20261205-02）

**可调参数**（`src/middleware/param`，target `middleware_param` → `hal`（nvs 契约）、`hal_os`、`utils_crc`）：
- **能力这边**：
  - 可调字段放进一个结构 `Tunable`，作为 `Parameters` 的一个成员。只放 `float`、`std::uint32_t`、`std::int32_t`（布尔用 0/1 的 `std::uint32_t`），可平凡拷贝、标准布局。安全参数（总限幅、力矩与转速上限、超时）不放进去，只从 `params.hpp` 来；
  - 能力头里一张手写的字段表 `TUNABLE_FIELDS`：名字相对组名写（`yaw.angle.kp`、`speed[3].ki`），偏移用 `offsetof`（`std::array` 的元素用 `param::element_offset()`）。紧跟一句 `static_assert(param::check_fields<Tunable>(TUNABLE_FIELDS))`：每 4 字节恰好一项、偏移对齐、名字合法且不重复，漏写、重叠都编不过；字段的类型写对没有核对不了；
  - `param::Group<Tunable>` 是能力的成员（构造是 `constexpr`，不产生全局构造）。`init(defaults)` 设默认值；能力每拍 `take(candidate)`（`sequence_` 变了才在临界区里拷出 `pending_`），整块检查后 `accept()`，或 `reject(当前生效的值)`（`rejected_count_` 加 1，`pending_` 改回）。整块生效、整块拒绝，与原来的 `Tuning` 相同；
  - 能力只认识 `Group`，不认识登记表与组名。
- **登记表** `param::Registry`（组合根的 `g_param`，最多 16 组、256 个字段）：
  - 组合根在各能力 `init()` 之后调 `g_param.init({&board::NVS_PARAM})`、`add("<组名>", 能力.parameters())`、`load()`。组名由组合根给，同一能力的两个实例用不同的名字；
  - 字段的键是"组名.字段名"加类型的 FNV-1a 32 位哈希，`add()` 时查重，冲突时 `boot_init()` 失败。字段改名、删掉或改了类型，旧值自动作废；
  - `load()` 读最新的快照，把"默认值 + 存过的差异"写进各组的 `pending_` 并要求生效，能力在第一拍检查、生效；被拒绝时保持默认值，报告里记下是哪一组；
  - 给通信口（G4b）留的接口：按名字查、按下标列、读、写、`commit(组)`、请求保存与恢复默认。
- **存储** `param::Store`（登记表内部用）：
  - 只存与默认值不同的字段：没调过的字段跟着 `params.hpp` 走；恢复默认就是存一份空快照；
  - 32 B 一条，一次保存是一份快照（`BEGIN`、若干 `ENTRIES`、带整份 CRC-32 的 `END`），追加写、运行期不擦除；载入取最后一份完整的快照，写到一半的（掉电、作废）被忽略；
  - 写满时保存返回 `FULL`，下次启动压缩（整区擦除、重写一份）；日志写坏时也在启动时压缩。启动期读不出来（芯片不应答、一直忙）不算写坏：这次上电不用这一区，也不压缩。
- **参数任务**：任务表加一行最低优先级的 `param`（`every_ms(10)`，栈 512 字），调 `g_param.step(now)`：
  - 处理保存与恢复默认的请求，每轮最多写一条 32 B，遇到 `BUSY` 下一轮再写；
  - 保存的是已生效的值：各组都处理完最新的 `sequence_` 才开始写；写的途中有组要求生效，这一份作废、重来。
- **调试器的用法**（G4b 之前）：改 `g_<能力>.parameters_.pending_.<字段>`，再把 `g_<能力>.parameters_.sequence_` 加 1，看 `applied_sequence_`、`rejected_count_`；保存把 `g_param.control.save_request` 加 1，恢复默认把 `g_param.control.reset_request` 加 1，结果看 `g_param.report_`。

**录制缓冲**（`src/middleware/record`，只有头文件，target `middleware_record`）：
- `record::Recorder<Sample>` 是能力的成员，缓冲由组合根给（`Config` 里的指针与容量）；能力每有一份新数据就 `push(sample)`；
- 调试器写控制块 `control_.decimation`（每几次 `push()` 录一条）与 `control_.request`（条数）开始一段；`count`、`target`、`every`、`sequence` 由 `Recorder` 写；
- 导出仍经调试器：按变量路径与 DWARF 读缓冲，CSV 的列名就是 `Sample` 的字段名。

**新增能力的脚手架**：`tool/scaffold/new_capability.py <名字> [--tunable] [--topic <名字>] [--profile <profile>] [--dry-run]` 生成能力、宿主测试与 topic 的骨架，改 CMake、白名单与 profile 的接触点；组合根要加的几行由脚本打印，手工加（框架使用指南 §4）。

## 4. target 依赖图

箭头指向被依赖方。

```text
EXECUTABLE  firmware_<profile>
 ├─ STATIC    assembly_<profile>        config/assembly/<profile>.cpp
 │   ├─ INTERFACE profile_<profile>     config/profiles/<profile>（params.hpp）
 │   ├─ INTERFACE boot                  src/boot
 │   ├─ INTERFACE middleware_scheduler  src/middleware/scheduler（任务运行器）→ hal_os、middleware_topic
 │   ├─ STATIC    app_<capability>      app/<capability>
 │   │   ├─ INTERFACE app_topics        app/topics → middleware_topic
 │   │   ├─ 库       middleware_topic   src/middleware/topic → utils、hal_os
 │   │   ├─ STATIC  middleware_param   src/middleware/param → hal、hal_os、utils_crc
 │   │   ├─ INTERFACE middleware_record src/middleware/record（只有头文件）
 │   │   ├─ STATIC  driver_<device>     src/driver → hal、hal_os、lib、utils
 │   │   ├─ STATIC  lib_<pkg>           src/lib → utils
 │   │   ├─ STATIC  utils_<名>          src/utils（只依赖标准库；只有头文件的是 INTERFACE，如 utils_concurrency）
 │   │   └─ INTERFACE hal、hal_os        src/hal（实现在 port）
 │   ├─ OBJECT    os_freertos_impl_<board> 或 os_baremetal   platform/os：按 profile 的 OS 链接一份 → hal_os（FreeRTOS 的另依赖 os_freertos_<board>）
 │   └─ OBJECT    board_<board>         platform/<厂商>/<board>/board（board.hpp、链接脚本）→ hal
 └─ OBJECT    port_<board>              platform/<厂商>/<board>/port → board、hal、hal_os、utils、mx_generated、rtos、usb（OBJECT）
   DM-MC01 的 port 另依赖 boot（main() 在 port 里），没有 usb；rtos 的内核源码在 platform/os/third_party/freertos
   FreeRTOS 头 os_freertos_<board>（INTERFACE）只给 platform 的 target（port、os_freertos_impl_<board>）

宿主测试：test_<name> → 被测 target + platform_mock（裸机实现的测试链接 os_baremetal 与假的板级钩子，不链接 platform_mock）
框架独立构建（preset framework、framework-m0plus，-DFRAMEWORK_ONLY=ON）：
  只配置 src/、platform/os（os_baremetal，另包成静态库 check_os_baremetal 给原子检查；宿主上另加 platform/mock）
  与 check_templates（test/framework，实例化只有头文件的模板，含 Queue、TaskRunner 与 Recorder），
  不含 app/、config/、test/host 与板卡，不提供 RTOS 头
```

- 只有最终固件可以链接 `assembly_*`。
- 间接依赖的 OBJECT 库用 `cmake/targets.cmake` 的 `link_object_library()` 把目标文件传到固件。
- target 名不带项目前缀（Decision-20261026-06）。
- CMake 文件按层组织，一层一个 `CMakeLists.txt`（Decision-20261026-07）。

## 5. 依赖规则

### 5.1 执行方式

每个 target 用 PRIVATE include 之后，大部分规则由 CMake 本身保证：看不到的头就 include 不了。`tool/ci/` 的脚本补下面几类检查（在哪里跑见 §5.3）：
- **依赖图**：`cmake --graphviz` 导出后，由 `tool/ci/arch_check.py graph` 检查；
- **文本扫描**：由 `arch_check.py scan` 完成；
- **框架独立构建**：在只含框架文件的副本里构建（宿主与 Cortex-M0+），M0+ 的静态库由 `arch_check.py atomics` 检查原子库调用；
- **符号**：HAL 回调未被 C++ 改名，固件里没有 `operator delete` 与 `__cxa_pure_virtual`。生成区清单与 vendor 头的哈希校验还没有实现（§6）。

### 5.2 规则表

| # | 规则 | 主要检查方式 | 生效 |
|---|---|---|---|
| 1 | `app` 不得链接或看见 `port_*`、`board_*`（含 `board.hpp`、`peripherals.hpp`）、生成区、`assembly_*` | 依赖图 + 文本扫描（只有组合根与本板的 port 可以 include `board.hpp` 与 `peripherals.hpp`） | 已执行（`board.hpp` 自 F2 第 5 步，`peripherals.hpp` 自 G2b） |
| 2 | `src` 不得 include 或链接 `platform` 实现、`app`、`config`；必须能只靠 `platform/mock` 在宿主机构建 | 依赖图；框架独立构建 | 已执行（框架独立构建自 F1） |
| 3 | 契约头（`src/hal` 含 `os`、`src/boot`）只用标准库头；类型只用 enum class、POD 与抽象接口类；不出现厂商与 RTOS 名 | 文本扫描 | 已执行 |
| 4 | `config/profiles` 只含数据：`params.hpp` 只能 include 能力的配置类型头与标准库头 | 文本扫描（include 只能指向 `app/` 下能力目录的头与标准库头） | 已执行（F2，Decision-20261101-03） |
| 5 | 只有最终固件可以链接 `assembly_*` | 依赖图 | 已执行 |
| 6 | 测试不得链接 port、board、生成区、assembly | 依赖图 | 已执行 |
| 7 | 生成区只在 USER CODE 区调用 `boot_*`（及 USB 生成桩调用的板级接口 `UsbCdcPort_*`，Q8 方案①）；不得 include `app`、`config` 的头。生成工程没有 USER CODE 区的板（DM-MC01），由 port 的 `main()` 调用 `boot_*` | 文本扫描（include 只能指向生成区自己的头、厂商 HAL 头、`boot/boot.h` 与本板 port 的 `UsbCdc.h`）；USER CODE 的改动行登记在 decision.md | 已执行（F2 第 4 步，Decision-20261031-11） |
| 8 | 禁止 `file(GLOB)` 收集源码；禁止全局 `include_directories()`；每个 target 显式声明 PRIVATE/PUBLIC/INTERFACE | 文本扫描 | 已执行 |
| 9 | `app/`、`src/` 中不用 `#if` 做裁剪（头文件保护与 `__cplusplus` 除外） | 文本扫描 | 已执行（X-14 在 F2 第 5 步关闭，没有放行） |
| 10 | RTOS 头只在 `platform/` 与生成区；`src/`、`app/`、`config/` 一律只经 `hal/os` | 依赖图（`os_freertos_<board>` 只给 platform 的 target）+ 文本扫描（`src/`、`app/`、`config/` 不得 include RTOS 头） | 已执行（F2 第 4 步，Decision-20261031-13；G3 收紧到组合根，Decision-20261205-01） |
| 11 | 上位机链路协议 RoboLink 的组帧、链路 CRC 与消息编解码只在 `src/middleware/robolink` 一处，由独立生成的标准帧逐字节核对；其他代码不得自己组帧（Decision-20261103-01，取代"只用 vendor 的 `lower_link.hpp`"） | 文本扫描（`utils/crc/crc32.hpp` 只能由 `src/middleware/robolink`、`src/middleware/param` 与测试 include；`param` 用同一个 CRC-32 校验参数快照，不组帧，Decision-20261205-02）+ 宿主测试对照标准帧 | 已执行（阶段 A，2026-11-03；G4 放行 `param`） |
| 12 | `app`、`src`、`platform`、`config` 的一级目录有白名单（§5.4），新增先登记 | 文本扫描 | 已执行 |
| 13 | 不用 `std::atomic` 的读改写（`fetch_*`、`exchange`、`compare_exchange_*`）；并发只用 `utils` 原语与 topic | 文本扫描 + Cortex-M0+ 库调用检查（整个框架） | 已执行（F1；X-08、X-17 在 F2、F3 关闭，没有放行） |
| 14 | 框架与能力开启 `-Wdouble-promotion`，没有豁免 | 编译选项（`framework_library`、`utils_library`、`app_library`） | 已执行（F3，Decision-20261101-02） |
| 15 | 框架（`src/`、`platform/`、`cmake/`）不得引用产品的路径或 target | 文本扫描 + 框架独立构建 | 已执行 |
| 16 | C 链接只允许 §9.3 列出的几处；覆盖 HAL 弱符号的 `.cpp` 必须 include 对应 HAL 头 | `nm` 检查 `HAL_*Callback`：port 定义的回调都是强符号，没有被 C++ 改名的回调；文本扫描：`extern "C"` 只出现在 §9.3 的位置 | 已执行（回调自 F2 第 1 步，C 链接位置自 F2 第 5 步） |
| 17 | topic 只在 `app/topics` 定义；每个 topic 一个发布者（一个固件之内，跨节点与同一能力的互斥实现见 `NODE_PUBLISHERS`）；消息可平凡拷贝，只用标准标量与定长数组 | `static_assert` + 初始化检查 + 文本扫描（定义位置、发布句柄只在一处取得、清单头的 include） | 已执行（F1） |
| 18 | 能力之间只经 topic 通信：`app_<capability>` 不得依赖其他 `app_<capability>` | 依赖图（能力层只能依赖 `app_topics`，不能依赖能力层自己） | 已执行（F2 第 4 步，旧 app 归档后不再有放行） |
| 19 | 硬件契约的接口类只有 `protected` 的非虚析构，派生它的类只在 `platform/`（port、mock、host_sim）；别处包装外设先登记例外 | 文本扫描（`src/hal` 里没有 `virtual ~`；`platform/` 以外没有派生 `hal::<外设>::` 接口的类）+ `nm` 检查（固件里没有 `operator delete` 与 `__cxa_pure_virtual`） | 已执行（G2b，Decision-20261204-04；取代 G2 的"只有 platform 能读句柄编号"） |
| 20 | 线程、互斥、队列、定时器契约（`hal/os` 的 `thread`、`mutex`、`queue`、`timer`）与任务运行器只给 `src/middleware/scheduler`、`platform/`、`test/` 与登记过的模块用；能力、驱动、算法库、其他中间件与 `config/profiles` 不得使用（能力只有 `init`/`step`，线程由任务表决定）。组合根可以用运行器 | 文本扫描（`src/`、`app/`、`config/profiles` 不得 include 这四个头与 `middleware/scheduler` 的头；放行 `src/hal/os` 与 `src/middleware/scheduler` 自己） | 已执行（G3，Decision-20261205-01） |

### 5.3 CI 检查

`ci.yml` 的公共门禁引用组织仓 `ZQU-Foray/.github` 的可复用工作流，本仓自己的作业写在本仓 `ci.yml` 里（Decision-20261215-04）：

| 作业 | 内容 |
|---|---|
| `lint-python` | 组织模板：`ruff check`、`black --check` |
| `test-python` | 组织模板：`pytest`（`git ls-files` 列出的 `*test_*.py`、`*_test.py`，如脚手架的 `tool/scaffold/test_new_capability.py`） |
| `cxx / lint-c` | 组织模板；本仓覆盖安装命令，固定装 clang-format 18.1.8，再执行 `tool/ci/format.py --check` |
| `host-tests` | 下表的文本扫描、宿主测试 |
| `framework` | 下表的框架独立构建 |
| `firmware` | 下表的固件 |

合入 `dev` 前，下表各项先在本地跑（命令见[框架使用指南](guide/框架使用指南.md) §7）；除命名外，CI 会再跑一遍：

| 检查 | 内容 | 来由 |
|---|---|---|
| 依赖规则的文本扫描 | `arch_check.py scan` | F1 加入规则 13、17；F2 加入规则 1（`board.hpp`）、4、7、10、16（C 链接位置）；G2 加入规则 19；G2b 改写规则 19，规则 1 扩到 `peripherals.hpp`；G3 收紧规则 10，加入规则 20 |
| 命名（只在本地） | `naming.py --check`（clang-tidy 18.1.8），编译数据库为根工程 arm-debug、arm-release、host-tests、framework 与各产品 profile 的 Debug | P0.5 起；F1 加上 framework 的编译数据库 |
| 宿主测试 | host-tests preset 的 ctest；宿主依赖图（`graph --mode host`） | — |
| 框架独立构建 | 只取出框架文件（`git archive`，含 `platform/os` 与 `platform/mock`），在副本里：framework preset 构建 + `graph --mode framework`；framework-m0plus 构建 + `atomics` | F1（Decision-20261031-06）；X-17 关闭后 M0+ 编译全部框架（Decision-20261101-02）；G3 起裸机实现 `os_baremetal` 一起编译与检查 |
| 固件 | DM-MC02 的 `bringup_dm_mc02`、`bringup_baremetal_dm_mc02`、`infantry_gimbal_dm_mc02`、`infantry_chassis_dm_mc02`、`sentry_gimbal_dm_mc02`，DM-MC01 的 `bringup_dm_mc01`、`bringup_baremetal_dm_mc01`、`sentry_chassis_dm_mc01`，Debug 与 Release 零告警（CI 里有告警即失败）；固件依赖图（`graph --mode firmware`）；HAL 回调与接口类符号检查（`arch_check.py callbacks`、`interfaces`，规则 16、19）；段大小与 `.bin` 的 sha256 | F2 第 1 步：与 P1 存档的符号对照退役，加入回调检查与段大小报告（Decision-20261031-08）；G2b 加入 `interfaces` |

### 5.4 一级目录白名单（规则 12）

| 目录 | 白名单 |
|---|---|
| `src/` | `hal`（含 `os`）、`boot`、`utils`、`middleware`、`lib`、`driver`、`third_party` |
| `app/` | `topics`、`bringup`（框架验证，Decision-20261031-12）、`actuator`（安全门，Decision-20261102-03）、`imu`、`chassis`、`gimbal`、`remote`、`launch`、`pc_link`（上位机链路；不叫 `link`：与 POSIX 的 `link()` 重名，Decision-20261103-01）、`command`（仲裁：操作输入 → 功能与安全，Decision-20261105-03）、`power_meter`（电流计分电板：UART 帧层 → `power.measurement`，Decision-20261128-04）、`referee`（裁判系统常规链路，Decision-20261126-01）、`board_link`（板间链路 RS485：协议 v1 与两端的收发，Decision-20261202-02）、`imu_link`（外挂陀螺仪链路 RS485：单向接收 → `imu.head_attitude`，Decision-20261221-01）（新增能力先登记） |
| `platform/` | 一级：`mock`、`host_sim`（宿主后端，Decision-20261113-01）、`os`（OS 契约的实现，Decision-20261205-01）与厂商（`st`）；二级：每个厂商下的板标识（`st/dm_mc01`、`st/dm_mc02`；F407 C 板在阶段 B 加入）与同厂商共用的 `common`（Decision-20261208-01）（Decision-20261101-04） |
| `config/` | `profiles`、`assembly` |

## 6. 生成区与 vendor 治理

- `platform/<厂商>/<board>/cubemx/` 只放生成物。手写内容只允许出现在 USER CODE 区，且只能是对 `boot_*` 的调用，以及 USB 生成桩对本板 port 的 `UsbCdcPort_*` 的调用。C5 的导出工程（CubeMX2）没有 USER CODE 区，`main.c` 不编译，入口在 `port/main.cpp`；导出与裁剪的办法见 `platform/st/dm_mc01/README.md`。
- **USB 生成桩归板级实现**（Q8 方案①，Decision-20261103-04）：`usb_device.c`、`usbd_cdc_if.c` 是本板 USB CDC 的一部分，USER CODE 区调用 port 私有的 `UsbCdcPort_*`（`port/UsbCdc.h`，C 接口，`port/usb_cdc.cpp` 实现）；能力只经 `hal::usb_cdc` 契约收发。CDC 类的回调表必须在 `USBD_Start` 之前登记，生成代码里总要有一处调用进 port，所以这不是待删的过渡接缝。这些行登记在 decision.md，由 CI 文本扫描检查。
- 生成区的其他变更只能通过重新生成，并先在 decision.md 登记。
- 再生成可复现：计划用 sha256 清单校验（还没有实现）；有装 CubeMX 的机器时再加 regenerate-diff。
- 板级 CMake 的再生成防护保留：USB OTG HS 内部 DMA 必须开启；USB port 必须含 PA11/PA12 复用配置。
- 链接脚本：生成的 `.ld` 不改，自定义段放 `platform/<厂商>/<board>/board/overlay.ld`，作为第二个 `-T` 追加（Q9，Decision-20261106-02）；不用 `INSERT`（`INSERT` 会把它之前的全部链接脚本语句搬到目标段之后：overlay 排在生成脚本后面时，连生成脚本带 `.dma_buffer` 一起被搬走，目标段反而找不到；overlay 提前又因 `RAM_D1` 先引用后声明而告警），追加的 `SECTIONS` 按内存区域放置。`st/dm_mc01` 的 overlay 只给栈的符号重新赋值，把主栈改到 RAM 顶部的 16 KB。`st/dm_mc02` 的 overlay：`.axi_bss`（大块静态缓冲，不给 DMA 用，`NOLOAD`、启动时不清零），自带 `ASSERT` 防止压到中断栈。原来保护最后一个内部 Flash 扇区（`hal::nvs`）的 `ASSERT` 在 G4 删掉：数据都搬到外部 Flash，镜像上限回到整片 1 MB（Decision-20261205-02）。
- vendor 生成头：`src/third_party/foray_interfaces/` 固定版本并记录 sha256，不手改（预留，校验还没有实现：RoboLink 没有生成器，见规则 11）。
- 层级声明：`.foray-layer` 为 `layer: MCU`、`depends_on_layers: [X2]`，对 X2（`foray_interfaces`）只消费 vendor 的生成头。

## 7. 例外登记

本表是全部生效中例外的唯一清单。新增例外先在 decision.md 登记；到期项完成后标为已关闭。已关闭的 X-01（按 Q8 方案①归入板级实现，Decision-20261103-04）、X-03（链接脚本 overlay 落地，Decision-20261106-02）、X-04、X-10（F2 第 4 步，Decision-20261031-13）、X-09（Decision-20261031-11）、X-07、X-08、X-14（F2 第 5 步，Decision-20261101-01）、X-17（F3，Decision-20261101-02）、X-06（姿态解算改成单精度，Decision-20261208-04）、X-11、X-12、X-13、X-15 见 decision.md。

| 编号 | 例外 | 涉及规则 | 处置与到期 |
|---|---|---|---|
| X-02 | **USB 发送的链接接缝**：`-Wl,--wrap=HAL_PCD_EP_Transmit`。OTG HS 内部 DMA 访问不到 DTCM，也要求 4 字节对齐；CDC 收发缓冲区与 USB 栈静态内存已在 `.usb_dma_buffer`（AXI SRAM），但控制端点会从 USB 设备句柄（`hUsbDeviceHS`，在 DTCM）发数据，所以发送前按需拷进弹跳缓冲区 | 16 | 长期；USB 设备句柄等也放进 DMA 可达内存（`.axi_bss` 已随 X-03 落地，可用）、确认所有发送都 4 字节对齐后删除（Decision-20261103-04、Decision-20261106-02） |
| X-05 | **电机型号常量**：`dji/dji_models.hpp`（电调档案、原生减速比）、`dm/dm_models.hpp`（量程、峰值扭矩、通讯超时）是型号固有参数，留在驱动层；选型与机构参数在 profile（Decision-20261102-03） | §2.3 | 长期 |
| X-16 | **RTOS 头的可见范围**：`os_freertos_<board>` 只能整目录暴露 CubeMX 的 `Core/Inc` | 10 | 长期（CubeMX 生成布局决定） |

**框架阶段（F2、F3）的已知问题**都已处理：`lib/estimate/imu_body_mapping` 不再依赖 BMI088 驱动（Decision-20261101-02）；SPI 异步按 §3.1 的能力分级使用，BMI088 编译期要求、WS2812 运行期回退（Decision-20261101-01）。

迁移源的其他问题（评审报告 §2、附录 B）在重建对应能力时处理。

## 8. 框架与产品边界、平台可移植性

### 8.1 边界

- 规则 2、15 保证框架不引用产品。同仓开发，暂不拆仓；第一个小项目启动时，用 `git subtree split` 把框架提成独立仓库并保留历史。
- 框架只收与产品无关、至少两个产品会用的东西。底盘、云台、发射等 RM 专用能力和产品的 topic 清单留在 `app/`。

### 8.2 平台差异对框架代码的约束

| 平台 | 内核 | 硬件双精度 | 无锁原子读改写 | 周期计数器 | 中断屏蔽 | RTOS |
|---|---|---|---|---|---|---|
| STM32H723（DM-MC02） | Cortex-M7 | 有 | 有 | DWT | PRIMASK / BASEPRI | FreeRTOS |
| STM32C593（DM-MC01） | Cortex-M33 | **无** | 有 | DWT | PRIMASK / BASEPRI | FreeRTOS |
| TM4C | Cortex-M4F | **无** | 有 | DWT（按型号确认） | PRIMASK / BASEPRI | FreeRTOS |
| AM26x | Cortex-R5F | 有（按具体型号确认） | 有 | PMU（无 DWT） | **CPSR I/F 位（无 NVIC、PRIMASK、BASEPRI）** | FreeRTOS |
| MSPM0 | Cortex-M0+ | **无 FPU** | **无** | 无 DWT | 仅 PRIMASK | 裸机 |

由此得出的约束：
- **不假设 DWT、PRIMASK 或 CMSIS**：时间、临界区、信号只经 `src/hal/os`，实现留在 port。
- **不假设有 RTOS**：线程与调度只经 `hal/os` 与任务运行器；没有 RTOS 的板（如 MSPM0）在 profile 里选 `OS baremetal`，运行器在主循环里轮询，port 只需提供时基、临界区与两个板级钩子。
- **不用原子读改写**：规则 13。`utils` 的并发原语与 topic 只用读写与内存屏障。
- **框架与能力不用 double**：规则 14。没有双精度 FPU 的核（M4F、M33）上 double 运算会编译成软件库调用；姿态解算也是单精度，各芯片同一份（Decision-20261208-04）。低通靠补偿求和保证精度，不能用 `-ffast-math`。
- **GNU 专属选项只出现在工具链或平台 CMake 中**：代码要能同时通过 GCC 与 Clang（AM26x 可能用 TI Arm Clang，Q13）。
- **全局对象**：topic 等全局对象要求常量初始化；MSPM0 裸机的启动文件须调用全局构造（`__libc_init_array`）。

## 9. 语言、命名与格式

### 9.1 语言

- C++17，`-fno-rtti -fno-exceptions -fno-threadsafe-statics`；无堆分配；热路径不用虚函数（例外：硬件契约的接口类，§3.1）。
- 契约与 port 都用 C++；枚举只定义一份。
- 文件编码 UTF-8（无 BOM）；注释、文档、提交信息用简体中文。

### 9.2 命名（ROS 2 C++ 风格，由根目录 `.clang-tidy` 执行）

| 元素 | 规则 | 示例 |
|---|---|---|
| 文件、目录 | snake_case；C++ 头文件 `.hpp`、实现 `.cpp` | `chassis_task.cpp` |
| 命名空间 | snake_case，与目录同名（`src/lib` 下不加 `alg_` 前缀，Decision-20261026-09） | `math`、`topic`、`hal::can` |
| 类、结构体、枚举类型、类型别名、模板参数 | PascalCase | `DjiMotor` |
| 函数、方法 | snake_case | `set_wheel_target` |
| 局部变量、参数 | snake_case | `key_level` |
| 私有、受保护成员 | snake_case + 尾下划线 | `transfer_active_` |
| 结构体公开字段 | snake_case，不加后缀 | `euler_degrees` |
| 全局变量（含匿名命名空间） | `g_` + snake_case；topic 实例按清单命名，不加 `g_` | `g_snapshot_sequence` |
| 编译期常量、全局与静态常量 | UPPER_SNAKE_CASE | `STACK_HEALTH_SAMPLE_PERIOD_MS` |
| 枚举值、宏 | UPPER_SNAKE_CASE | `Channel::CHANNEL_1` |
| 头文件保护宏 | 路径大写，单下划线分隔 | `HAL_OS_CLOCK_HPP` |
| 本项目自有的 C 链接函数 | 模块前缀 + snake_case | `boot_init` |

不改名的：HAL 回调与中断入口（`HAL_*Callback`、`*_IRQHandler`）、CubeMX 生成代码、USB 生成桩调用的板级 C 接口（`UsbCdcPort_*`，Q8 方案①），由 `.clang-tidy` 的 `FunctionIgnoredRegexp` 排除；链接器约定的名字（`__wrap_HAL_PCD_EP_Transmit`、`__usb_dma_buffer_start__`）与生成区的全局变量（`hUsbDeviceHS`）在声明处用 `// NOLINT(readability-identifier-naming)` 注明原因。

标识符里的数字（`.clang-tidy` 查不出，评审把关，Decision-20261026-05）："数值+单位"和序号单独成段（`ACCEL_ODR_100_HZ`、`CHANNEL_1`）；名字里固有的数字不拆（`BMI088`、`GM6020_CURRENT`、`crc8`）。

### 9.3 C 链接只允许这几处（规则 16）

| # | 位置 | 原因 | 写法 |
|---|---|---|---|
| 1 | 生成区调用的启动入口 `boot_*` | `main.c`、`freertos.c` 是 C 文件 | `src/boot/boot.h` 用 `extern "C"` 声明，实现在 `config/assembly` 的 C++ 里 |
| 2 | 覆盖 HAL 弱符号的回调 `HAL_*Callback` | HAL 按 C 符号名调用 | 写在 port 的 `.cpp` 里，并 include 对应 HAL 头，让定义继承 C 链接；否则回调被 C++ 改名，HAL 弱实现照旧生效，编译链接都不报错 |
| 3 | 中断入口 `*_IRQHandler` | 向量表按 C 符号名引用 | 保持在生成区的 C 文件里 |
| 4 | USB 生成桩调用的 `UsbCdcPort_*`；`--wrap` 的 `__wrap_HAL_PCD_EP_Transmit` | 生成桩是 C 文件（Q8 方案①）；`--wrap` 是例外 X-02 | 在 `port/usb_cdc.cpp` 以 `extern "C"` 实现（声明在 `UsbCdc.h`） |

### 9.4 格式（组织规则，由根目录 `.clang-format` 执行）

- 4 空格缩进、LF、UTF-8、文件末尾保留一个换行；Allman 大括号、行宽 120、指针靠右。
- `template <...>` 总是单独一行，类、函数、成员模板、前置声明与 `template <>` 特化都适用（Decision-20261028-01）。
- clang-format 与 clang-tidy 统一用 18（固定 18.1.8；组织模板默认的 23.1.5 在本仓 `ci.yml` 里覆盖掉，§5.3）。
- 生成区与厂商代码不格式化，范围由 `tool/ci/format.py` 定义（Decision-20261026-04）。
- 格式化与改名必须各自单独提交，提交号写入 `.git-blame-ignore-revs`。

## 10. 修改本文件

1. 规则、白名单、例外的任何增删改，先在 [decision.md](../../decision.md) 登记（Context / Decision / Reason / Alternatives）。
2. 再修改本文件的对应小节，并同步 `.github/workflows/ci.yml` 或 `tool/ci/` 中的检查。
3. 评审报告是历史记录，不随本文件修改。

## 附录 修订记录

- v2.26（2026-12-15）：§5.3 改为修复后的 CI：`lint-c` 固定 clang-format 18.1.8，`host-tests`、`framework`、`firmware` 放回本仓 `ci.yml`，命名只在本地（Decision-20261215-04）。
- v2.25（2026-12-15）：§5.3 改写为 CI 现状（组织仓模板，三个作业）与合入前的本地检查；§5.1 与 §6 写明生成区、vendor 头的哈希校验还没有实现（Decision-20261215-04）。
- v2.24（2026-12-15）：F407 C 板不再考虑，§0 去掉 G5b、G5c，§1.1 原则 2、§3.7 同步，§8.2 删去 F407 一行（Decision-20261215-03）。
- v2.23（2026-12-08）：姿态解算改成单精度，§5.2 规则 14 去掉豁免，§7 关闭 X-06，§8.2 同步（Decision-20261208-04）。
- v2.22（2026-12-08）：DM-MC01 加 FreeRTOS，§2.1、§4、§5.3、§8.2 同步；生成工程不带内核的板用 `platform/os/third_party/freertos`（Decision-20261208-02）。
- v2.21（2026-12-08）：G5a，§3.7 加同厂商共用目录 `platform/st/common` 与 HAL2 映射表；§2.1、§4、§5.2 规则 7、§5.3、§5.4、§6、§7 X-06、§8.2 加入 DM-MC01（Decision-20261208-01）。
- v2.20（2026-12-06）：G4 落地，§3.1 的 `hal::nvs` 改为不等待（`BUSY`、`busy()`），DM-MC02 的数据搬到外部 Flash；新增 §3.10 可调参数、录制缓冲与脚手架；§2 的 middleware 加 `param`、`record`，"传输类服务另可依赖 hal"扩为"传输与存储类服务"；§4 依赖图、§5.2 规则 11（放行 `param` 用 CRC-32）、§5.3 加 `test-python`、§6 删内部 Flash 扇区的断言（Decision-20261205-02）。
- v2.19（2026-12-05）：G3 落地，§3.2 加入线程、互斥、队列、定时器，实现分成板级 port 与 `platform/os` 两部分；§3.5 任务运行器移入 `src/middleware/scheduler`，加裸机路径；§3.3 写明 OS 对象的初始化时机；§3.6 profile 加 `OS`、`BASE`；§2、§4 去掉 `app/common`，加 `platform/os`；§5.2 收紧规则 10、加规则 20；§5.3、§5.4、§8.2 同步（Decision-20261205-01）。
- v2.18（2026-12-04）：G2b 落地，§3.1 改为抽象接口类 + 平台实现类 + 对象注入，§1.1 原则 5 与 §9.1 写明接口类是"热路径不用虚函数"的例外，§3.5、§3.7 改为对象注入与替身对象，§5.2 规则 1 扩到 `peripherals.hpp`、规则 3 改措辞、规则 19 改写，§5.3 加 `interfaces` 检查（Decision-20261204-04）。
- v2.17（2026-12-04）：G2 落地，§3.1 改为命名空间 + 自由函数 + 不透明句柄，§5.2 加规则 19（Decision-20261204-03）。
- v2.16（2026-12-04）：§0 去掉"现阶段"，改为列出已定、未实施的方向（Decision-20261204-02）；修订记录从文首移到这里。
- v2.15（2026-11-05）。v2.0 见 Decision-20261027-01；v2.1 随 F1 第 1 步更新 utils、middleware、lib 的归类：math 进 utils，fsm 进 middleware（Decision-20261027-02）；v2.2 随 F1 第 2 步加入 utils 的并发原语 `concurrency`（Decision-20261029-01），§3.4 补充 seqlock 的读写竞态（Decision-20261029-02，待定）；v2.3 随 F1 第 3 步定稿 §3.2 的 OS 契约：1 µs 时基、`Signal` 的语义、临界区只屏蔽框架中断（Decision-20261031-01～03）；v2.4 随 F1 第 4 步定稿 §3.4 的 topic：发布时用临界区包住写入（Decision-20261029-02），接口、等待槽与清单约定（Decision-20261031-05）；v2.5 随 F1 的 CI 加入框架独立构建与 Cortex-M0+ 原子检查，规则 13、17 的文本扫描生效，新增例外 X-17（Decision-20261031-06）；v2.6 随 F2 第 1 步把固件的符号对照换成段大小报告，规则 16 的 HAL 回调符号检查生效（Decision-20261031-08）；v2.7 随 F2 第 4 步换上启动入口 `boot_*` 与 `hal::init()`，规则 7 的 include 检查生效，`boot` 在依赖图里单独成层，X-09 关闭（Decision-20261031-11）；v2.8 随 F2 第 4 步定下 §3.5 的任务运行器写法，加入第一个 topic 与 bringup 能力，`topics` 在依赖图里单独成层（Decision-20261031-12）；v2.9 随 F2 第 4 步归档旧能力代码（tag `archive/pre-rebuild`），X-04、X-10 关闭，规则 10、18 生效，`app/` 加入宿主构建（Decision-20261031-13）；v2.10 随 F2 第 5 步与 F3 定稿 §3.1 的 hal 契约 v1（句柄类）、`board.hpp`、C++ port 与 mock，删除 `hal/detail` 与 PortKit，X-07、X-08、X-14、X-17 关闭，规则 1（`board.hpp`）、4、14、16（C 链接位置）的检查生效；§3.5 加入 topic 触发的超时与能力 `Config` 的两部分（Decision-20261101-01～03）；v2.11 板级目录改为"厂商 / 板"两级：`platform/st/dm_mc02`（Decision-20261101-04）。v2.12 电机改为关节 `Joint` + 每条总线的 `CanBus` + 品牌驱动，型号做成数据，§3.8；`hal::Can::Frame` 带接收时刻；新增能力目录 `app/actuator`（Decision-20261102-03、-04）。v2.13 上位机链路用 RoboLink v0.2：编解码在 `src/middleware/robolink` 一处手写、用独立生成的标准帧核对，规则 11 改写并生效；链路能力目录 `app/pc_link`（Decision-20261103-01）。v2.14 USB 生成桩调用 port 的 C 接口按 Q8 方案①归入板级实现，X-01 关闭；X-02（`--wrap`）改为长期例外（Decision-20261103-04）。v2.15 加入操作输入与仲裁：统一的操作输入类型、`app/command`（功能映射与安全，`safety.stop` 的发布者）、`command.gimbal` 与 `gimbal.state`，白名单加 `command`（Decision-20261105-03）。v2 按负责人的骨架重写：迁移方式从"改造迁移源"改为"按新骨架重建，迁移源只作参考与零件来源"。v1.0–v1.4（P0–P2.5）见 git 历史与 decision.md。
