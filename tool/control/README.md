# tool/control：控制律的设计与辨识工具（本机）

板上不解 Riccati 方程、不做辨识：K 与模型参数都在电脑上算好，填进
`config/profiles/<profile>/params.hpp`。这些工具需要 numpy、scipy，CI 只对它们做
ruff 与 black，**自检要在本机跑**。

## 环境

已装好的虚拟环境：`~/.local/venvs/control`（Python 3.12、numpy 2.5.4、scipy 1.18.1）。
重建：

```sh
python3 -m venv ~/.local/venvs/control
~/.local/venvs/control/bin/pip install -r tool/control/requirements.txt
```

## lqr_design.py：模型 + Q、R → K

```sh
# 直接给 Q、R（对角元，个数与状态、输入数一致）
~/.local/venvs/control/bin/python tool/control/lqr_design.py double-integrator --dt 0.001 --q 2.56e6,0 --r 1

# 双积分器也可以按闭环 ω_n、ζ 反算 Q（q_θ = ω_n⁴·r，q_ω = (4ζ² − 2)·ω_n²·r，ζ ≥ 0.707）
~/.local/venvs/control/bin/python tool/control/lqr_design.py double-integrator --dt 0.001 --bandwidth 40 --damping 0.707

# 自检（复现设计表的四行、与连续公式对账、DARE 残差、两条命令一致）
~/.local/venvs/control/bin/python tool/control/lqr_design.py --selftest
```

做的是：零阶保持离散化（`scipy.linalg.expm`）→ 解离散 DARE（`solve_discrete_are`）→
K = (R + Bdᵀ·P·Bd)⁻¹·Bdᵀ·P·Ad。Q 的对角元可以有个别为 0（只罚某些状态），R 的每个
对角元必须大于 0（输入不能没有代价）。输出 K（按状态名逐个打印）、闭环极点（z 与
s = ln(z)/dt）、闭环 ω_n 与 ζ（ζ > 1 时按两个实极点换算，仍是设计时给的阻尼），
以及一段能直接粘贴的 C++：

```cpp
// tool/control/lqr_design.py double-integrator --dt 0.001 --q 2.56e+06,0 --r 1
// 闭环 ω_n 40 rad/s、ζ 0.7071
1555.38F, // angle_gain
55.7742F, // rate_gain
```

注释里的命令能原样重跑，以后改 K 照着重跑即可（生成的结果要可复现）。
`double-integrator` 是加了 ESO 补偿以后的单轴（`θ̇ = ω`、`ω̇ = u₀`），**K 与 J 无关**：
J 测准了只改 b₀，K 不用重算。

云台只有两个状态，工具把 |s| 最小的两个极点当作一对来报 ω_n、ζ；以后轮腿的状态
多了，这两个可能不是同一个模态（一个实极点加一个复极点对里的一个），届时要改成
按模态配对或逐个列出。

## models.py：被控对象

每个模型一个函数，返回连续的 A、B 与状态名、输入名；函数名就是 `lqr_design.py`
的模型参数。现在只有 `double_integrator()`（云台、大 yaw）。以后加轮腿时在这里写
`wheel_leg(leg_length)`（按平衡点线性化的 6 状态、2 输入），`lqr_design.py` 的
`--schedule leg_length=0.12:0.30:20` 与生成的 `lqr_schedule.hpp` 再做。

## identify_axis.py：录到的数据 → 模型参数

辨识 J（→ b₀ = 1/J）、库仑摩擦 Fc、重力 G（pitch）或常值力矩 c（yaw）与延迟。
回归式（τ 是下发的总力矩，含重力前馈；两个轴分开做）：

```text
τ[k−d] = J·ω̇[k] + B·ω[k] + Fc·tanh(ω/ωs) + G·cos θ[k]     ← pitch
τ[k−d] = J·ω̇[k] + B·ω[k] + Fc·tanh(ω/ωs) + c               ← yaw
```

- ω̇ 用 Savitzky–Golay 求导（窗口 21 点、3 次），ω 用同一窗口平滑，ωs = 0.01 rad/s；
  每段按 `time_us` 换成均匀采样（dt 取中位数）再算；
- 延迟 d 在 0–15 拍里取 R² 最大的（`--max-delay` 可改），并在峰值附近抛物线插值、报成小数拍；
  中心差分的时间对齐会多算约半拍，实物上按需减 0.5。峰值落在上限上时会提示加大上限
  （步兵 yaw 经同步带约 9 拍，pitch 约 5 拍）；
- 没有可用样本（比如录制时云台没在出力）时直接说明原因并退出；
- 只用出力模式（HOLD / TRACK / MANUAL）的样本，进入出力后的前 0.2 s 不要；
- pitch 不加常数项（`cos θ` 在小范围里几乎是常数，和常数项分不开）；
- B 估不准（粘滞摩擦与库仑摩擦分不开），只作参考、不用它。

输入是 EmberProbe 按切片导出的 CSV：每段一个目录（里面是切片）或一个 CSV。
切片按 `index` 列拼起来、检查没有缺口；时间列是 `time_us`；除 `index`、`time_us`、
`mode` 外还要有 `{轴}_rad`、`{轴}_rate`、`{轴}_torque_newton_meter`、
`{轴}_feedback_torque_newton_meter` 四列（允许前缀，如
`g_gimbal_capture.pitch_rad`）。**第一次导出后要核对实际的列名。**

```sh
~/.local/venvs/control/bin/python tool/control/identify_axis.py build/capture/pitch_sweep_2hz --axis pitch
~/.local/venvs/control/bin/python tool/control/identify_axis.py build/capture/pitch_sweep_* --axis pitch   # 多段合起来拟合
~/.local/venvs/control/bin/python tool/control/identify_axis.py --simulate --axis pitch
~/.local/venvs/control/bin/python tool/control/identify_axis.py ... --axis pitch --gravity-feedforward 0.4
```

输出：J、b₀、B（标"不可靠"）、Fc、G 或 c、延迟（拍数与 ms）、R²、残差 RMS；电机
反馈力矩对下发力矩的比例与延迟；建议的 b₀ 与 ω₀ 上限 `0.5/(延迟 + 0.5 ms)`。
给了 `--gravity-feedforward` 时，G 与它相差超过 10% 会提示先改 `params.hpp`。

`--simulate` 自己生成闭环仿真数据（PI 角速度环 + P 角度环、0.15 rad 正弦目标
1/2/4 Hz、力矩延迟 2 拍、陀螺噪声 σ 0.01、角度噪声 1e-4），跑同一条回归，要求
J ±5%、G ±5%（pitch；yaw 的 c ±15%）、Fc ±15%、延迟（减掉中心差分的半拍后）
±0.5 拍。真值写在脚本开头。

## identify_joint.py：底盘关节的力矩脉冲 → J、摩擦、延迟

给底盘的舵（GM6020）与轮（M3508）定 b₀ 用：车架空，`tool/debug/chassis_ident_probe.py`
让被测关节从静止各走一正一负两个力矩脉冲，底盘的 1 kHz 录制缓冲录下，每段一个 CSV
（`time_us,target,position_rad,velocity_rad_s,output_nm`）。本脚本把多段合起来回归：

    τ[k−d] = J·ω̇[k] + B·ω[k] + Fc·sign(ω[k]) + c

- ω、ω̇ 由**位置**按 Savitzky–Golay（15 点、3 次）求导，位置先按 `time_us` 插值到均匀的 1 ms；
  不用电调报的转速（GM6020 只到 1 rpm）；
- 只用 |ω| > 0.5 rad/s 的样本（静摩擦区里力矩与运动无关）；延迟 d 在 0–8 拍里取 R² 最大的；
- 正反向的摩擦分开报（Fc ± c）；只用脉冲时 B 与 Fc 分不太开，只作参考；
- 给了匀速段（`--steady`，`chassis_ident_probe.py --speed` 录的 ±1、±2 rad/s 转速闭环段）时，
  每段转稳后的平均力矩就是那个转速下的总阻力，B、Fc、c 按它拟合，脉冲只拟合 J 与延迟。
  延迟按全部样本的 R² 取；J 再只用滤波窗口（15 拍）里既没有力矩跳变（脉冲起止）、也没有停转的样本
  拟合，并且拿 ω̇ 去回归扣掉摩擦后的力矩：Savitzky–Golay 跨过这两种突变求出的 ω̇ 被抹平，J 偏大
  （库仑摩擦大的轮脉冲后十几毫秒就停，仿真盲测里偏到 +18%）；窗口里力矩不变时真 ω̇ 变化小，
  反过来回归会被求导噪声压小。剩下的样本不到 100 个就退回全部样本并提示；
  轮子要摩擦就采匀速段：只靠脉冲，1 rad/s 的总阻力在仿真盲测里有的轮差到 −18%；
- 架空测的是"传动部分"：舵的 J 落地后不变，摩擦要落地重测；轮落地后的等效惯量要加
  (m/4)·r²（m 整车质量、r 轮半径）。

```sh
# 采集（Windows 上的工具链；车架空、安全门放开；舵 0.4 N·m × 40 ms，轮 1.0 N·m × 80 ms）
python tool/debug/chassis_ident_probe.py --elf build/win-chassis-debug/firmware_infantry_chassis_dm_mc02.elf \
    --serial Vllink.Basic2.72000F4A76 --joint steer3 --torque 0.4 --pulse-ms 40 --abort 12 --out build/ident
# 拟合
~/.local/venvs/control/bin/python tool/control/identify_joint.py build/ident/steer3_w*.csv
# 轮子再采匀速段，摩擦以它为准
python tool/debug/chassis_ident_probe.py --elf ... --joint wheel1 --speed --abort 20 --out build/ident
~/.local/venvs/control/bin/python tool/control/identify_joint.py build/ident/wheel1_w*.csv --steady build/ident/wheel1_s*.csv
~/.local/venvs/control/bin/python tool/control/identify_joint.py --selftest
```

`--selftest` 按同样的激励仿真舵、轮各两段（0.1 ms 积分、带静摩擦黏滞、编码器量化、
反馈时刻抖动 ±0.2 ms），要求 J ±15%、Fc ±0.03 N·m、c ±0.02 N·m、延迟 ±1 拍。
开关激励（来回换向）试过：大部分时间在恒速段，减速段只有十几毫秒，J 估不准，所以只做脉冲。

## identify_gimbal.py：云台单关节的摆动与匀速往返 → J、摩擦、重力

哨兵、步兵两种多关节云台用；`tool/debug/gimbal_ident_probe.py` 采集，每个关节四段一起给：慢、快两段摆动，
两档转速（约 0.4 与 0.9–1.2 rad/s）的匀速往返。分两步，交替迭代到 J 与延迟不变：

    匀速段：τ[k−d] − J·ω̇ = B·ω + Fc·sign(ω) + 重力项        → 摩擦
    摆动段：τ[k−d] − B·ω − Fc·sign(ω) = J·ω̇ + 重力项        → 惯量、延迟

摆动时转速一直在变，B 与 Fc 在一个回归里互相顶替，库仑摩擦会估小 10–20%（仿真里 B 估成真值的 2–3 倍）；
两档匀速把它们分开。匀速段里大惯量的关节还在晃，所以也扣掉惯性力。没有匀速段的旧录制退回一步拟合：
`τ[k−d] = J·ω̇ + B·ω + Fc·sign(ω) + 重力项`。

pitch 的重力项是 C·cos θ + S·sin θ（θ 是枪管世界系俯仰），换成最后一个刚体的质心；折叠电机按固件的惯量表与
重力前馈的形状拟合；大小 yaw 是一个常数。ω、ω̇ 由编码器求，力矩过同一个滤波窗口。延迟只作参考。
力矩里有 15 Hz 以上的窄带振荡时会报"振荡"：闭环自己在振，J 会偏大，先降带宽再采。
CSV 的格式与激励的预设在 `gimbal_capture.py`，与仿真盲测 `tool/robot_model/ident_gimbal.py` 共用。

```sh
python tool/control/identify_gimbal.py build/ident/pitch_*.csv
python tool/control/identify_gimbal.py --selftest
```

## 提交前

```sh
~/.local/venvs/llvm18/bin/ruff check --isolated tool/control
~/.local/venvs/llvm18/bin/black --check tool/control
git update-index --chmod=+x tool/control/*.py   # 新脚本；exFAT 上文件权限不可靠
```

本机在 exFAT 上，所有文件都显示可执行，ruff 可能报 EXE002（假报错）；要看 CI 的
真实结果，在 `git archive` 出来的副本里跑。
