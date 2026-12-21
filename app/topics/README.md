# app/topics：产品的 topic 清单

本产品的全部 topic 都定义在这里（规则 17）。能力之间只经 topic 通信，共享的头文件只有这里的。机制见 `src/middleware/topic/topic.hpp` 与[架构 v2 §3.4](../../docs/ai/architecture.md)，设计记录见 [decision.md](../../decision.md) Decision-20261031-05。

现有的 topic：

| topic | 头 | 发布者 → 订阅者 |
|---|---|---|
| `bringup.heartbeat`、`bringup.imu_event`、`bringup.imu`、`bringup.sbus` | `bringup.hpp` | bringup 的各外设检查（框架验证用，Decision-20261031-12、Decision-20261101-03） |
| `imu.event`（中断里发布）、`imu.attitude` | `imu.hpp` | `imu::Imu` → 云台、链路、任务运行器 |
| `imu.head_attitude` | `imu.hpp` | `imu_link::ImuLink` 发布外挂陀螺仪的云台头系姿态，尚无订阅者 |
| `safety.stop` | `safety.hpp` | 云台节点：仲裁 `command::Arbiter` → `actuator::SafetyGate`、板间链路（Decision-20261105-03）；底盘节点：板间链路 `board_link::ChassisNode` → `actuator::SafetyGate`（每帧有效指令一次，Decision-20261203-04） |
| `pc_link.control` | `pc_link.hpp` | `pc_link::PcLink` → 仲裁（自瞄目标） |
| `remote.input` | `remote.hpp` | `remote::Remote` → 仲裁（Decision-20261105-03）；消息类型在 `operator_input.hpp` |
| `command.gimbal` | `command.hpp` | 仲裁 → `gimbal::Gimbal` |
| `command.chassis` | `command.hpp` | 云台节点：仲裁 → 板间链路 `board_link::GimbalNode`；底盘节点：`board_link::ChassisNode` → 底盘能力（S2 起订阅；Decision-20261203-03、Decision-20261203-04） |
| `gimbal.state` | `gimbal.hpp` | `gimbal::Gimbal` → 仲裁（接管范围；yaw 关节角随 `command.chassis` 发给底盘） |
| `chassis.state` | `chassis.hpp` | 底盘节点：`chassis::Status` → 板间链路；云台节点：`board_link::GimbalNode` 镜像 → HUD、诊断（还没有订阅者；Decision-20261203-03、Decision-20261203-04） |
| `referee.match`、`referee.self`、`referee.power`、`referee.ammo`、`referee.team`、`referee.field`、`referee.events`、`referee.link`、`referee.map_command` | `referee.hpp` | `referee::Referee`（裁判系统常规链路）→ 仲裁、以后的底盘/发射、诊断（Decision-20261126-01） |
| `power.measurement` | `power.hpp` | `power_meter::PowerMeter`（电流计分电板）→ 底盘（功率限制）、诊断（Decision-20261128-04） |

裁判系统的 9 个 topic 只发语义字段：原始帧（0x0301 118 B、0x0310 300 B）超过 `MAX_MESSAGE_SIZE`，留在能力的 `Snapshot` 里给调试器看。

第二部分（图传与键鼠）再加 `referee.operator_input`，与 `remote.input` 同一种消息类型。

`safety.stop`、`command.chassis` 与 `chassis.state` 在两个节点上由不同的能力发布（每个节点仍只有一个发布者；`arch_check.py` 的 `NODE_PUBLISHERS` 列出允许的位置），类型与含义两边相同，板间链路原样转发。

## 约定

**文件**：按发布者所属的能力分文件，`app/topics/<capability>.hpp`，命名空间 `topics::<capability>`。一个能力可以发布多个 topic，也可以订阅任何 topic。

**多个能力发布同一种数据时，消息类型单独放一个头**（只有类型、没有 topic 实例），各能力的 topic 头 include 它。例：
`operator_input.hpp` 定义 `topics::OperatorInput`，SBUS 遥控发 `remote.input`（`remote.hpp`），以后键鼠发
`referee.operator_input`；订阅方只认这个类型。

**消息**：

- `struct`，可平凡拷贝；只用标准整数、浮点、`bool` 与定长数组，不用 `lib` 的类型（如 `math::Vector3`）；
- 不超过 `topic::MAX_MESSAGE_SIZE` 字节（暂定 64，F2 在板上实测后再定）。发布时在临界区内拷贝消息，消息越大，关中断越久；
- 需要采样时刻的，放一个 `timestamp_us` 字段（`hal::os::Microseconds`）。topic 自己只记最后发布时刻，用于观测。

上面前两条由 `topic::Topic` 的 `static_assert` 检查。

**实例**：`inline` 全局变量，名字字符串为 `"<capability>.<topic>"`，与命名空间一致：

```cpp
// app/topics/imu.hpp（示意）
#ifndef TOPICS_IMU_HPP
#define TOPICS_IMU_HPP

#include "hal/os/clock.hpp"
#include "middleware/topic/topic.hpp"

#include <array>

namespace topics::imu
{

struct Attitude
{
    std::array<float, 4> quaternion;
    std::array<float, 3> euler_rad;
    hal::os::Microseconds timestamp_us;
};

inline topic::Topic<Attitude> attitude{"imu.attitude"};

} // namespace topics::imu

#endif // TOPICS_IMU_HPP
```

**总表**：`app/topics/all.hpp` 列出全部 topic 的观测接口，给调试通道用。新增 topic 时同步加入：

```cpp
inline constexpr std::array<const topic::TopicBase *, 1> ALL{&imu::attitude};
```

## 能力怎么用

```cpp
// 发布：每个 topic 只有一个能力发布，init() 里取得句柄，失败则 init() 返回 false
publisher_ = topics::imu::attitude.claim_publisher();
if (!publisher_)
{
    return false;
}
publisher_.publish(message); // 任务与框架中断里都能调用

// 订阅：订阅者是能力的成员，一个上下文一个
topic::Subscriber<topics::imu::Attitude> attitude_{topics::imu::attitude};
attitude_.update(message);                 // 有没读过的新数据才拷贝；任务与框架中断里都能用
attitude_.enable_wait();                   // 要阻塞等待的，init() 里先占一个等待槽，失败则 init() 返回 false
attitude_.wait(message, timeout);          // 只在任务里用：有没读过的数据就立即返回，否则等到下一次发布或超时
```

## 构建与检查（Decision-20261031-12）

- INTERFACE target `app_topics`，只依赖 `middleware_topic` 与 `hal_os`；新增头文件时列进 `app/CMakeLists.txt`。
- `tool/ci/arch_check.py` 的 `topics` 层：只能依赖 middleware 与契约；能力、任务运行器、组合根都可以依赖它（规则 18 不把它算作能力）。
- 命名：`.clang-tidy` 要求全局变量加 `g_`，清单里的 topic 实例不加（架构 §9.2），由 `tool/ci/naming.py` 对 `app/topics/` 的全局变量放行。所以这里的全局变量只能是 topic 实例；`ALL` 是编译期常量，按常量规则大写。
- 任务运行器按 topic 触发任务时，也占 topic 的一个等待槽（共 `topic::WAIT_SLOTS` 个）。
- 以后：框架验证好用之后，清单改为从描述文件生成，生成器放 `tool/`。
