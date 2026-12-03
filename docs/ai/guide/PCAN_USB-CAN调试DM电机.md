# PCAN/USB-CAN 模块调试达妙 DM 电机指南

> 面向：要给这块 USB-CAN 模块开发上位机软件的人。
> 范围：用 **PCAN-USB 兼容的 XCAN-USB 模块**（`0c72:000c`，PCAN 固件）直接和达妙 DM-J4310-2EC 通信；Linux 走 SocketCAN，Windows 走 PCAN-Basic。
> 依据：达妙《DM-J4310-2EC V1.2 减速电机使用说明书》V1.4（2026-09-14）、本仓 `src/driver/protocol/dm/dm_esc.{hpp,cpp}`、2026-11-30 的实测记录。
> 结论先说：**这块模块适合做全自动调试，也适合做独立上位机；它不是达妙助手那个 COM 口适配器，达妙助手不能直接用它。**

---

## 1. 硬件与传输层

### 1.1 模块识别

实测枚举：

```text
Bus 001 Device 010: ID 0c72:000c PEAK System PCAN-USB
```

| 项目 | 值 |
|---|---|
| USB VID:PID | `0c72:000c` |
| 产品名 | `XCAN-USB`（PCAN-USB 兼容） |
| 固件 | 模块资料里的 `pcan_canable_hw`（PCAN 模式） |
| CAN | 经典 CAN 2.0B，**1 Mbps**，标准帧；不是 CAN FD |
| Linux 驱动 | 内核自带 `peak_usb`，生成 `can0` |
| Windows 驱动 | PEAK 官方驱动 + PCAN-Basic / PCAN-View |

模块资料目录（本机）：`/mnt/data/others/PCAN/`。里面有：

- `USB转CAN使用说明书.pdf`：PCAN 固件的 Windows 驱动安装说明；
- `驱动/linux/操作说明.txt`、`驱动/linux/pcan在嵌入式linux上使用.txt`：Linux 下 `0c72:000c` → `can0` 的说明；
- `驱动/win/PEAK-System_Driver-Setup.zip`：Windows 驱动；
- `二次开发（参考）/PCAN-Basic-Windows.zip`：PCAN-Basic API、示例；
- `上位机软件/`：PCAN-View、TSMaster、cangaroo（Windows 手动测试用）；
- `固件源码工具（参考）/`：`pcan`、`candleLight`、`gsusb` 三种固件和烧录工具。

### 1.2 接线与终端电阻

- 电机侧：`CAN_H`、`CAN_L`、`GND`（DM-J4310 的 XT30 电源口带 CAN 端子，见电机手册第 8 页）。
- 模块侧：`CAN_H`、`CAN_L`、`GND`，共地。
- **终端电阻**：总线两端各 120 Ω。PCAN 模块 + 电机通常是 60 Ω；再接主控就可能是三个 120 Ω 并联成 40 Ω，1 Mbps 下容易出错。断电测 `CAN_H–CAN_L`，目标约 **60 Ω**。
- 线尽量短，CAN_H/CAN_L 用双绞；不要把电机 24 V 地和 PC 地形成大环路。
- 调试电机串口或 PCAN 时，**断开主控 CAN 或暂停主控**：主控固件会以 1 kHz 发 `DISABLE`/MIT 帧，把总线占满，还会干扰电机自己的调试串口（本次实测已确认）。

### 1.3 Linux：SocketCAN（推荐）

本机内核已带 `peak_usb`（`CONFIG_CAN_PEAK_USB=m`），插上模块就会生成 `can0`。不需要装厂商的 `peak-linux-driver`；两者不要同时装，会抢设备。

```bash
lsusb | grep 0c72                 # 0c72:000c PEAK System PCAN-USB
ip -brief link                    # 应出现 can0
sudo ip link set can0 type can bitrate 1000000
sudo ip link set can0 up
ip -details link show can0        # 期望 state ERROR-ACTIVE、bitrate 1000000
```

正常状态示例：

```text
can0: <NOARP,UP,LOWER_UP,ECHO> ... state UP
    can state ERROR-ACTIVE (berr-counter tx 0 rx 0) restart-ms 0
    bitrate 1000000 sample-point 0.750
```

权限：

- `ip link set` 需要 root（或 `CAP_NET_ADMIN`）。
- `cansend` / `candump` / 原始 CAN socket 可能需要 `CAP_NET_RAW`；如果报 `Operation not permitted`：
  ```bash
  sudo setcap cap_net_raw+ep /usr/bin/cansend /usr/bin/candump
  ```
  或者用 `sudo cansend`；自研程序用 systemd 服务/udev 规则给 capability。

`can-utils` 已安装，可直接测试：

```bash
cansend can0 7FF#0200330A        # 读 pitch（ESC 2）控制模式
candump can0                     # 看回复
```

### 1.4 Windows：PCAN-Basic / PCAN-View

模块在 Windows 下是 PEAK PCAN-USB 设备，装 `驱动/win/PEAK-System_Driver-Setup.zip` 后：

- **PCAN-View**：通道选 `PCAN_USBBUS1`，波特率 1 Mbps，手动发/收十六进制帧，适合先验证接线。
- **PCAN-Basic**：初始化 `CAN_Initialize(PCAN_USBBUS1, PCAN_BAUD_1M, ...)`，用 `CAN_Write` / `CAN_Read` 收发标准帧；`TPCANMsg.ID = 0x7FF`、`LEN = 4/8`、`MSGTYPE = PCAN_MESSAGE_STANDARD`。
- 也可以用 TSMaster / cangaroo，它们支持 PCAN 设备。

**达妙助手不在这个列表里**：它用的是自家 USB-CAN 工具的 COM 口/USB 模式，PCAN 模块不会出现在它的串口列表里。要开发独立上位机，直接用 PCAN-Basic 或 SocketCAN 实现下面的 DM 协议。

### 1.5 如果模块被刷成别的固件

模块资料里还有 `candleLight` / `gsusb` / `slcan` 固件。刷成不同固件后 VID:PID 和驱动会变：

- `candleLight`/`gs_usb`：Linux 用 `gs_usb` 驱动生成 `can0`，VID:PID 通常为 `1d50:606f`；
- `slcan`：出现 `/dev/ttyACM*`，用 `slcan_attach` 挂到 SocketCAN；
- PCAN 模式：`0c72:000c`，Linux `peak_usb`。

**协议层不变**，只是传输层不同。本文以 PCAN 模式为准。

---

## 2. DM 电机 CAN 协议

以下内容与电机手册第 11–16、19 页以及本仓 `dm_esc.cpp` 一致；开发上位机时建议直接照抄 `dm_esc` 的编解码。

### 2.1 帧的种类

| 帧 | 帧 ID | 数据长度 | 说明 |
|---|---|---|---|
| MIT 控制帧 | `ESC_ID` | 8 | 位置/速度/kp/kd/力矩 |
| 位置速度控制帧 | `0x100 + ESC_ID` | 8 | 两个 float |
| 速度控制帧 | `0x200 + ESC_ID` | 4 | 一个 float |
| 力位混控帧 | `0x300 + ESC_ID` | 8 | float + 限速 + 电流限幅 |
| 系统命令 | 当前控制模式的帧 ID | 8 | 7×`0xFF` + 命令码 |
| 反馈帧 | `MST_ID` | 8 | 电机收到控制帧后回复 |
| 寄存器读/写请求 | `0x7FF` | 4 / 8 | 广播请求，按 ESC_ID 匹配 |
| 寄存器应答 | `MST_ID` | 8 / 4 | 与反馈帧共用 MST_ID，要按内容区分 |

全部是**标准帧**（11 位 ID）。DM-J4310 常用 MIT 模式，此时控制帧 ID 就是 `ESC_ID`。

### 2.2 ESC_ID / MST_ID

- `ESC_ID`（寄存器 `0x08`）：电机接收控制帧的 ID；MIT 模式下控制帧 ID = `ESC_ID`。
- `MST_ID`（寄存器 `0x07`，也叫 Master ID）：反馈帧、寄存器应答的发送 ID。
- 本车云台实测：yaw `ESC=1 / MST=0x11`，pitch `ESC=2 / MST=0x12`。
- **不要猜**：先读 `0x08`/`0x07`，或让用户在软件里填；MST_ID 默认可能是 0。

### 2.3 MIT 控制帧

数据 8 字节，按位打包（`dm_esc.cpp::encode_mit`）：

| 字节 | 内容 |
|---|---|
| `D0` | `position >> 8` |
| `D1` | `position & 0xFF` |
| `D2` | `velocity >> 4` |
| `D3` | `((velocity & 0x0F) << 4) + (kp >> 8)` |
| `D4` | `kp & 0xFF` |
| `D5` | `kd >> 4` |
| `D6` | `((kd & 0x0F) << 4) + (torque >> 8)` |
| `D7` | `torque & 0xFF` |

> 表中用 `+` 表示位拼接（两段不重叠，等价于代码里的按位或）；实现时按 `dm_esc.cpp` 用 `|`。

映射范围（必须用电机里的实际值，不能写死）：

| 量 | 位数 | 范围 |
|---|---|---|
| position | 16 | `[-PMAX, +PMAX]` rad |
| velocity | 12 | `[-VMAX, +VMAX]` rad/s |
| kp | 12 | `[0, 500]` |
| kd | 12 | `[0, 5]` |
| torque | 12 | `[-TMAX, +TMAX]` N·m |

编码公式（与手册 `float_to_uint` 相同，**截断取整**，不是四舍五入）：

```text
u = (clamp(x, min, max) - min) * ((1 << bits) - 1) / (max - min)
```

解码是逆运算：

```text
x = u * (max - min) / ((1 << bits) - 1) + min
```

纯力矩控制：`kp = kd = 0`，`position = velocity = 0`，只给 `torque`。
位置控制时 `kd` 不能为 0（手册明确警告：可能振荡甚至失控）。

**示例**：PMAX 3.14159（π，本队 4310 的统一设置；出厂 12.5）、VMAX 30、TMAX 10，位置 0、速度 0、kp=kd=0、力矩 0.1 N·m：

```text
position = 32767 = 0x7FFF
velocity = 2047  = 0x7FF
torque   = 2067  = 0x813
帧: 7F FF 7F F0 00 00 08 13
cansend can0 002#7FFF7FF000000813
```

> 位置 0、速度 0 与 PMAX 无关，换其他位置时按实际 PMAX 编码；上面的帧不变。

### 2.4 反馈帧

电机**每收到一帧 ID 低 8 位与 ESC_ID 相同的帧**就回一帧反馈，帧 ID 为 `MST_ID`，8 字节：

| 字节 | 内容 |
|---|---|
| `D0` 高 4 位 | 状态码（见下表） |
| `D0` 低 4 位 | ESC_ID 的低 4 位 |
| `D1`/`D2` | position 16 位，`(D1 << 8) + D2` |
| `D3`/`D4` 高 4 位 | velocity 12 位，`(D3 << 4) + (D4 >> 4)` |
| `D4` 低 4 位/`D5` | torque 12 位，`((D4 & 0x0F) << 8) + D5` |
| `D6` | MOS 温度，℃ |
| `D7` | 电机线圈温度，℃ |

> 同样，`+` 表示位拼接；代码里用 `|`。

解码时用同一组 PMAX/VMAX/TMAX。

状态码：

| 值 | 状态 |
|---|---|
| `0x0` | 失能（上电默认） |
| `0x1` | 使能 |
| `0x3` | 输出轴编码器校准错误 |
| `0x4` | 传感器输出错误 |
| `0x5` | 电机侧编码器校准错误 |
| `0x8` | 过压 |
| `0x9` | 欠压 |
| `0xA` | 过流 |
| `0xB` | MOS 过温 |
| `0xC` | 线圈过温 |
| `0xD` | 通讯丢失 |
| `0xE` | 过载 |

**注意**：反馈不是周期广播，是对控制帧的应答。要持续监控，就至少每 50 ms 发一帧（MIT 或 `DISABLE`）；否则电机会进入通讯丢失。建议 MIT 控制 1 kHz，空闲监控/失能保活 20–100 Hz。

### 2.5 寄存器读写

请求帧：ID `0x7FF`，数据：

```text
D0 = ESC_ID & 0xFF
D1 = ESC_ID >> 8
D2 = 0x33（读）/ 0x55（写）
D3 = 寄存器地址
D4..D7 = 写入值（小端 uint32 / float 位），读请求只有 4 字节
```

应答：ID `MST_ID`，数据：

```text
D0 = ESC_ID & 0xFF
D1 = ESC_ID >> 8
D2 = 0x33 / 0x55
D3 = 寄存器地址
D4..D7 = 数据（小端 uint32 / float 位）
```

**反馈帧和应答共用 MST_ID**：软件要先看有没有未完成的请求，再核对 `D0/D1/D2/D3`，不要把所有 MST_ID 帧都当反馈。

**保存全部参数**：请求 ID `0x7FF`，`D0/D1=ESC_ID`，`D2=0xAA`，`D3=0x01`，4 字节。只在电机**失能**时发；耗时约 30 ms；Flash 擦写寿命约 1 万次，不要频繁发。

### 2.6 常用寄存器

| 地址 | 名称 | 类型 | 说明 |
|---|---|---|---|
| `0x07` | MASTER_ID | uint32 | 反馈/应答 ID |
| `0x08` | ESC_ID | uint32 | 控制帧 ID |
| `0x09` | TIMEOUT | uint32 | 通讯超时，tick=50 µs；1000 = 50 ms |
| `0x0A` | CONTROL_MODE | uint32 | 1=MIT，2=位置速度，3=速度，4=力位混控 |
| `0x15` | POSITION_MAX (PMAX) | float | 位置映射范围；出厂基线 12.5，本队 4310 统一设为 3.14159（π，2026-12-01 起，固件按它核对） |
| `0x16` | VELOCITY_MAX (VMAX) | float | 速度映射范围，基线 30 |
| `0x17` | TORQUE_MAX (TMAX) | float | 力矩映射范围，基线 10 |
| `0x23` | CAN_BAUD_RATE | uint32 | 4 = 1 Mbps |
| `0x24` | SUB_VERSION | uint32 | 4 个 ASCII 字符，实测 `"0001"` |
| `0x25` | BOOT_VERSION | uint32 | 字节 `03 02 00 06` = 3.2.0.6 |
| `0x37` | DIRECTION | float | 只读，电机方向 |
| `0x38` | MOTOR_OFFSET | float | 只读，电机侧角度偏移 |
| `0x3C` | BUS_VOLTAGE | float | 电源电压 |
| `0x3D` | DRIVER_TEMPERATURE | float | 驱动温度 |
| `0x3E` | COIL_TEMPERATURE | float | 线圈温度 |
| `0x50` | MOTOR_POSITION | float | 转子折算到输出轴的位置 |
| `0x51` | OUTPUT_POSITION | float | 输出轴位置，**零点/关节角用这个** |

版本寄存器别直接当整数：

- `0x24` 实测 `30 30 30 31` = ASCII `"0001"`；
- `0x25` 实测 `03 02 00 06` = 3.2.0.6；
- `0x0E` SOFTWARE_VERSION 是 4 个 ASCII 字符（例如 `"7020"`/`"7018"` 一类）。

### 2.7 系统命令

数据 8 字节：`D0..D6 = 0xFF`，`D7 = 命令码`；帧 ID = **电机当前控制模式**的控制帧 ID（MIT 模式就是 `ESC_ID`）。

| 命令码 | 含义 |
|---|---|
| `0xFB` | 清除错误 |
| `0xFC` | 使能 |
| `0xFD` | 失能 |
| `0xFE` | **保存位置零点**（当前输出轴位置设为 0） |

示例（pitch，ESC 2，MIT）：

```bash
cansend can0 002#FFFFFFFFFFFFFFFB   # 清错
cansend can0 002#FFFFFFFFFFFFFFFC   # 使能
cansend can0 002#FFFFFFFFFFFFFFFD   # 失能
cansend can0 002#FFFFFFFFFFFFFFFE   # 保存零点
```

**注意**：如果电机不在 MIT 模式，使能/失能/存零的帧 ID 要换成对应模式的 `0x100/0x200/0x300 + ESC_ID`。先读 `0x0A`。

### 2.8 控制模式与量程

- 上电默认失能；控制模式由 `0x0A` 决定。
- MIT 模式的前提是 `CONTROL_MODE=1`；不是 1 时，MIT 帧的 ID/数据格式都不对。
- **PMAX/VMAX/TMAX 必须从电机读**。用错量程会让位置/速度/力矩等比例缩放，可能很危险。出厂基线是 12.5/30/10；本队 4310 统一设为 PMAX=3.14159（π），VMAX/TMAX 仍 30/10，新电机先改 PMAX 再接主控（固件按 π 核对，不符就不使能）；每台电机都可能被改过（本次就遇到过 18/180/12），必须读实际值。
- 写参数立即生效、掉电丢失；`0xAA` 才写 Flash。不要用 `0xAA` 频繁保存。

---

## 3. 典型操作流程

### 3.1 上电与识别

1. `can0` 设 1 Mbps、`up`，确认 `ERROR-ACTIVE`。
2. 读 `0x0A` 控制模式、`0x15/0x16/0x17` 量程、`0x09` 超时、`0x24/0x25` 版本。
3. 读 `0x08/0x07` 确认 ESC/MST ID；或让用户在软件里填。
4. 记录 `0x51` 当前输出轴位置。

### 3.2 使能 / 失能 / 清错

推荐顺序：

1. 确认电机静止、失能（反馈状态 0）。
2. 发 `CLEAR_ERROR`（`0xFB`）。
3. 发 `ENABLE`（`0xFC`）。
4. 在 200 ms 内读反馈，状态应为 1；失败就回读状态码/故障。
5. 需要停止时发 `DISABLE`（`0xFD`），不要只停止发帧等超时。

### 3.3 MIT 力矩控制

- 先读 PMAX/VMAX/TMAX。
- 纯力矩：`kp=kd=0`，position/velocity=0，只填 torque。
- 控制周期建议 1 kHz；至少 20 Hz（50 ms 超时）。
- 每个控制帧都会带回反馈；解码 position/velocity/torque/温度/状态。
- 力矩先从小值开始，确认方向、限位、温度；软件要有总力矩上限和急停（一键 `DISABLE`）。
- 位置控制时 `kd` 不能为 0。

### 3.4 保存零点

1. 电机**失能**，机械上摆到要作为零点的位置，保持静止。
2. 发 `SAVE_ZERO`（`0xFE`）。
3. 读 `0x51`，应接近 0。2026-11-30（PMAX 12.5）：pitch `-3.15088` → `+0.00008`，yaw `+0.52346` → `-0.00016`；2026-12-01（PMAX 3.14159）重设：pitch `+0.01577` → `+0.00031`，yaw `-1.18126` → `+0.00011`。
4. 建议断电重启后再读一次 `0x51`，确认零点持久；如果要保存全部参数，用 `0xAA`（仅失能）。
5. 零点在电机里，不在上位机；换电机/拆输出轴/跳齿后要重设。

### 3.5 读位置/温度/电压/版本

- 位置：优先 `0x51`（输出轴），`0x50` 是转子折算位置。
- 温度：`0x3D` 驱动、`0x3E` 线圈；反馈帧里也有 MOS/线圈温度。
- 电压：`0x3C`。
- 版本：`0x0E`/`0x24`/`0x25`，按字节/ASCII 解释。

### 3.6 故障处理

- 反馈状态码非 0/1：按 2.4 表处理；过温/过流/欠压先断电检查。
- `0xFB` 清错后重新读状态；清不掉就查硬件/供电/总线。
- 使能失败：检查控制模式、量程、TIMEOUT、总线、终端电阻、电机是否在调试/升级模式。
- 通讯丢失（状态 `0xD`）：检查控制帧周期是否 >50 ms、总线是否被别的节点占满。

---

## 4. Linux 参考实现

### 4.1 `cansend` / `candump` 快速命令

```bash
# 读 pitch 控制模式（ESC 2，MST 0x12）
cansend can0 7FF#0200330A
candump can0
# 期望: can0  012  [8]  02 00 33 0A 01 00 00 00

# 读 pitch 输出轴位置（0x51）
cansend can0 7FF#02003351

# 读 pitch 量程（0x15/0x16/0x17）
cansend can0 7FF#02003315
cansend can0 7FF#02003316
cansend can0 7FF#02003317

# 保存 pitch 零点（失能、静止）
cansend can0 002#FFFFFFFFFFFFFFFE

# 读 yaw 控制模式（ESC 1，MST 0x11）
cansend can0 7FF#0100330A
```

### 4.2 Python 原生 SocketCAN（无第三方依赖）

下面是最小参考实现；`decode_feedback`/`read_register` 的匹配逻辑可以直接搬到 C#/C++/Qt。

```python
#!/usr/bin/env python3
import socket
import struct
import time

CAN_SFF_MASK = 0x000007FF


def open_can(channel="can0"):
    s = socket.socket(socket.PF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
    s.bind((channel,))
    s.settimeout(0.2)
    return s


def send_frame(s, can_id, data):
    data = bytes(data)
    assert len(data) <= 8
    frame = struct.pack("=IB3x8s", can_id & CAN_SFF_MASK, len(data), data.ljust(8, b"\x00"))
    s.send(frame)


def recv_frame(s):
    can_id, dlc, data = struct.unpack("=IB3x8s", s.recv(16))
    return can_id & CAN_SFF_MASK, data[:dlc]


def float_to_uint(x, x_min, x_max, bits):
    span = x_max - x_min
    x = max(x_min, min(x_max, x))
    return int((x - x_min) * ((1 << bits) - 1) / span)  # 截断


def uint_to_float(u, x_min, x_max, bits):
    return u * (x_max - x_min) / ((1 << bits) - 1) + x_min


def encode_mit(esc_id, pos, vel, kp, kd, torque, pmax, vmax, tmax):
    p = float_to_uint(pos, -pmax, pmax, 16)
    v = float_to_uint(vel, -vmax, vmax, 12)
    kp_u = float_to_uint(kp, 0.0, 500.0, 12)
    kd_u = float_to_uint(kd, 0.0, 5.0, 12)
    t = float_to_uint(torque, -tmax, tmax, 12)
    return [
        p >> 8,
        p & 0xFF,
        v >> 4,
        ((v & 0x0F) << 4) | (kp_u >> 8),
        kp_u & 0xFF,
        kd_u >> 4,
        ((kd_u & 0x0F) << 4) | (t >> 8),
        t & 0xFF,
    ]


def decode_feedback(data, pmax, vmax, tmax):
    state = data[0] >> 4
    p = (data[1] << 8) | data[2]
    v = (data[3] << 4) | (data[4] >> 4)
    t = ((data[4] & 0x0F) << 8) | data[5]
    return {
        "state": state,
        "id_low": data[0] & 0x0F,
        "position": uint_to_float(p, -pmax, pmax, 16),
        "velocity": uint_to_float(v, -vmax, vmax, 12),
        "torque": uint_to_float(t, -tmax, tmax, 12),
        "mos_temp": data[6],
        "rotor_temp": data[7],
    }


def read_register(s, esc_id, register, mst_id, timeout=0.3):
    send_frame(s, 0x7FF, [esc_id & 0xFF, esc_id >> 8, 0x33, register])
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        try:
            can_id, data = recv_frame(s)
        except socket.timeout:
            break
        if (
            can_id == mst_id
            and len(data) == 8
            and data[0] == (esc_id & 0xFF)
            and data[1] == (esc_id >> 8)
            and data[2] == 0x33
            and data[3] == register
        ):
            return data[4:8]
    return None


def register_u32(s, esc_id, register, mst_id):
    raw = read_register(s, esc_id, register, mst_id)
    return None if raw is None else struct.unpack("<I", raw)[0]


def register_float(s, esc_id, register, mst_id):
    raw = read_register(s, esc_id, register, mst_id)
    return None if raw is None else struct.unpack("<f", raw)[0]


def save_zero(s, esc_id):
    send_frame(s, esc_id, [0xFF] * 7 + [0xFE])


def enable(s, esc_id):
    send_frame(s, esc_id, [0xFF] * 7 + [0xFC])


def disable(s, esc_id):
    send_frame(s, esc_id, [0xFF] * 7 + [0xFD])


def clear_error(s, esc_id):
    send_frame(s, esc_id, [0xFF] * 7 + [0xFB])


if __name__ == "__main__":
    bus = open_can("can0")
    esc, mst = 2, 0x12
    print("mode", register_u32(bus, esc, 0x0A, mst))
    print("pmax", register_float(bus, esc, 0x15, mst))
    print("vmax", register_float(bus, esc, 0x16, mst))
    print("tmax", register_float(bus, esc, 0x17, mst))
    print("xout", register_float(bus, esc, 0x51, mst))
```

注意：

- 上面的 `encode_mit` 用 `pmax/vmax/tmax` 参数，**不要写死**；先从电机读。
- `read_register` 只匹配 `MST_ID` 和 `D0/D1/D2/D3`；如果 MST_ID 是 0，反馈和应答会共用 ID，必须靠“有未完成请求 + 操作码/寄存器号”区分。
- `send_frame` 发的是标准帧；DM 不用扩展帧。
- 控制循环要自己加：1 kHz 发 MIT、50 ms 看门狗、失能时发 `DISABLE` 保活/监控。

### 4.3 上位机软件结构建议

分层：

```text
UI（设备列表、参数、曲线、日志）
        ↓
DeviceManager（每个 ESC_ID 一台电机；状态机、参数缓存、零点向导）
        ↓
DmCodec（MIT/反馈/寄存器/系统命令；纯函数，和 dm_esc 对齐）
        ↓
CanTransport（SocketCanTransport / PcanBasicTransport）
```

状态机：

```text
DISCONNECTED → PROBING → READY（已读模式/量程/ID）
                     → ENABLED（显式使能后）
                     → FAULT（状态码非 0/1）
                     → DISABLED
```

必须有的保护：

- **显式使能**：连接/读参数后不要自动使能；使能按钮要二次确认。
- **急停**：一键对所有电机发 `DISABLE`。
- **力矩上限**：软件侧再钳一次，默认小值（例如 0.5–1 N·m，按机构定）。
- **看门狗**：50 ms 没有反馈就标记离线并停止发控制帧/失能。
- **零点确认**：保存零点前要求电机失能、静止，并让用户确认机械位置。
- **写保护**：PMAX/VMAX/TMAX/ID 等参数写入要二次确认并记录旧值；`0xAA` 保存要提示寿命。
- **日志**：记录所有写操作、原始帧、时间戳、操作者。

建议的界面：

- 设备表：ESC/MST、模式、状态、位置、速度、力矩、温度、电压。
- 参数页：0x07/0x08/0x0A/0x09/0x15–0x17/0x23–0x25/0x37/0x3C–0x3E/0x50–0x51，读写+回读。
- 控制页：MIT 力矩/位置、kp/kd、使能/失能/清错、急停。
- 零点向导：失能 → 确认位置 → `0xFE` → 读 `0x51` → 记录。
- 曲线：位置/速度/力矩/温度；总线监视器：原始帧 + 解码。
- 日志导出：CSV/JSON。

### 4.4 建议的验收用例

1. `can0` 未 up / 波特率错：软件给出明确错误，不盲发。
2. 读控制模式 = 1、PMAX/VMAX/TMAX 与电机一致。
3. 读 `0x51` 与手动转动方向一致。
4. 失能状态下保存零点，`0x51 ≈ 0`；断电重启再读仍 ≈ 0。
5. 使能后状态 = 1；发 0.1 N·m 力矩，反馈力矩同号、幅值合理。
6. 停止发帧 >50 ms，电机进入通讯丢失/失能；软件看门狗报警。
7. 发 `DISABLE` 后状态 = 0；急停能停所有电机。
8. 拔掉 CAN 线/终端电阻错误：软件报总线错误/超时，不崩溃。
9. 错误注入（过压/过流/过温）后 `CLEAR_ERROR` 与状态回读。
10. 两台电机（不同 ESC/MST）同时在线，反馈/应答不串台。

---

## 5. 本次实测记录（2026-11-30 / 2026-12-01）

### 5.1 适配器

```text
lsusb: 0c72:000c PEAK System PCAN-USB
can0: UP, ERROR-ACTIVE, bitrate 1000000, sample-point 0.750
```

`cansend`/`candump` 正常，读寄存器一次成功。

> 5.2/5.3 是 2026-11-30、PMAX 12.5 时期的历史记录；2026-12-01 起本车 PMAX 改为 3.14159，当前数据见 5.4。

### 5.2 pitch（ESC 2 / MST 0x12，2026-11-30，PMAX 12.5 时期）

| 项 | 值 |
|---|---|
| 控制模式 `0x0A` | 1（MIT） |
| PMAX `0x15` | 12.5 |
| VMAX `0x16` | 30.0 |
| TMAX `0x17` | 10.0 |
| TIMEOUT `0x09` | 1000（50 ms） |
| SUB_VERSION `0x24` | ASCII `"0001"` |
| BOOT_VERSION `0x25` | 3.2.0.6 |
| 零点前 `0x51` | `-3.15088` rad |
| 零点后 `0x51` | `+0.00008` rad |

零点时的 IMU pitch 为 `-0.00475 rad`（约 -0.27°，稍微抬头）；后来用户又移到 `+0.0224 rad`，因为离 0 更远，没有重设。

### 5.3 yaw（ESC 1 / MST 0x11，2026-11-30，PMAX 12.5 时期）

| 项 | 值 |
|---|---|
| 控制模式 `0x0A` | 1（MIT） |
| 零点前 `0x51` | `+0.52346` rad |
| 零点后 `0x51` | `-0.00016` rad |

### 5.4 2026-12-01 PMAX 改为 3.14159（π）

两台电机 PMAX 由 12.5 改为 **3.141590**，VMAX/TMAX 仍为 30/10，控制模式 MIT；固件 `Profile::j4310()` 同步改为 3.14159，烧录 ELF SHA `0877ca52…7694d`，OpenOCD `Verified OK`。主控 CAN 接回后两槽 `phase=2`（READY）、`mismatch=0`、反馈约 1 kHz。

| 轴 | 零点前 `0x51` | 零点后 `0x51` | 零点时 IMU / 备注 |
|---|---|---|---|
| pitch | `+0.0157707` rad | `+0.0003107` rad | IMU `+0.00577` rad（约 +0.33° 低头） |
| yaw | `-1.181261` rad | `+0.000112` rad | 按机械前方 |

接回主控 CAN 后云台进入 HOLD：pitch 关节约 `-0.0223` rad、yaw 约 `-0.0112` rad，pitch 力矩约 0、yaw 力矩约 0.1–0.2 N·m，没有往限位里顶。

### 5.5 主控 CAN 的干扰（重要）

主控固件在跑的时候，总线会被它占满：

- pitch 未使能：每 1 ms 一帧 `DISABLE`（`002#FF...FD`）；
- yaw 在核对：每 20 ms 一帧 `0x7FF` 广播读（`01 00 33 0A`）；
- 电机反馈 1 kHz；
- 合计约 1050 帧/s。

后果：

- 电机的**调试串口**（`m/s/esc` 菜单）会一直刷、发 `m` 无效；
- PCAN 的寄存器读请求被淹没，看不到回复；
- 暂停 MCU（CAN 线仍接、只停发帧）后串口立即恢复。

所以：**用 PCAN 或电机串口调试时，先断开主控 CAN 或暂停主控。** 这不是电机/适配器/地环路的问题。

---

## 6. 常见问题

**Q1：`lsusb` 有 `0c72:000c`，但没有 `can0`？**
检查 `dmesg` 是否有 `peak_usb ... can0`；内核需要 `CONFIG_CAN_PEAK_USB`；不要同时装厂商 `peak-linux-driver` 和内核 `peak_usb`。

**Q2：`cansend` 报 `Operation not permitted`？**
需要 `CAP_NET_RAW`：`sudo setcap cap_net_raw+ep /usr/bin/cansend /usr/bin/candump`，或用 sudo/服务。

**Q3：发读请求没有回复？**
依次查：`can0` 是否 UP/ERROR-ACTIVE、波特率是否 1 Mbps、CAN_H/CAN_L 是否接反、终端电阻是否约 60 Ω、ESC_ID 是否正确、电机是否在 MIT 模式/应用模式（不是串口调试台/升级模式）。

**Q4：反馈和寄存器应答分不清？**
它们共用 MST_ID；先看有没有未完成请求，再核对 `D0/D1/D2/D3`。不要把所有 MST_ID 帧当反馈。

**Q5：`0x51` 保存零点后不是 0？**
电机在动/没停稳，或者零点命令 ID 不对（模式不是 MIT）。失能、静止、确认 `0x0A=1` 后再发。

**Q6：版本号读出来是奇怪的整数？**
`0x24` 是 4 个 ASCII 字符，`0x25` 是 `03 02 00 06` 这种字节序；不要直接当 uint32 数值打印。

**Q7：电机串口一直刷 `m/s/esc`？**
这是电机自己的调试台在上电时打印的（手册第 20 页），不是故障；主控 1 kHz 流量会让它不可用，断开/暂停主控即可。串口输入要发单个 `m`/`esc`，并确认 TX/RX 交叉、921600、3.3 V。

**Q8：达妙助手能用这块 PCAN 吗？**
基本不能：助手用自家 USB-CAN 的 COM 口，PCAN 是 `0c72:000c` 的 PCAN-USB 设备。用 PCAN-View/TSMaster 发原始帧，或按本文自己写上位机。

**Q9：三个 120 Ω 终端？**
PCAN + 电机 + 主控同时接可能是 40 Ω；断电测 `CAN_H–CAN_L`，目标 60 Ω，必要时去掉一个终端。

**Q10：CAN FD 能用吗？**
这块 `0c72:000c` 是经典 CAN 2.0B，不支持 CAN FD；DM-J4310 用经典 CAN，够用。

---

## 7. 参考

- 达妙《DM-J4310-2EC V1.2 减速电机使用说明书》V1.4（2026-09-14）：第 8 页接口/线序，第 11–16 页 CAN/控制帧/系统命令/寄存器，第 19 页寄存器表，第 20 页调试台，第 27 页写参数复位，第 43–44 页版本/升级。
- 本仓协议实现：`src/driver/protocol/dm/dm_esc.hpp`、`src/driver/protocol/dm/dm_esc.cpp`（编解码的唯一代码依据）。
- 本仓调试记录：[云台无遥控调试模式.md](云台无遥控调试模式.md) 第 7 节。
- 模块资料：`/mnt/data/others/PCAN/`（PCAN 固件手册、Linux 说明、Windows 驱动、PCAN-Basic、固件/源码）。
- 2026-11-30 实测：`0c72:000c`、`can0` 1 Mbps、pitch/yaw 寄存器与零点、主控 1 kHz 流量干扰。
