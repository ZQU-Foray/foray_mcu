# tool/robot_model：整车模型（URDF / MuJoCo）

从 SolidWorks 导出的 URDF（swURDF，关节全是 fixed、没有质量）生成**可动、有质量**的整车模型，
并从模型里取出控制要用的几何与惯性参数。现在只有步兵（折叠舵步）。

- 几何（关节轴、轮径、杆长、相机与枪口位置）从网格量取，不手填，可以直接对齐到
  `config/profiles/*/params.hpp`；
- 质量是估计值，要等设计者核对 `infantry/mass_table.csv`。凡是带质量的结论（质心、重力矩、惯量）
  在核对前只看量级；
- 摩擦、齿隙、线缆拉扯、电机常数等模型给不出来，仍按 `tool/control` 的辨识流程在实车上测。

## 文件

| 文件 | 内容 |
|---|---|
| `cad_export.py` | 读导出的 URDF：逐零件的网格、位姿、体积、对称轴、接触距离 |
| `infantry_spec.py` | 步兵的约定：零件归属规则、刚体树、传动比、材料密度、外购件质量、IMU 位置 |
| `linkage.py` | 平面连杆：四连杆扫描、霍肯连杆悬挂轨迹、减震器弹簧换到轮心 |
| `spiral_plate.py` | 舵向蚊香板的扭转刚度（中面截面的平面应力有限元） |
| `build_infantry.py` | 生成 `infantry/infantry.urdf`、`infantry.xml`（MuJoCo）、`model.json`、`mass_table.csv`，以及减面网格 `infantry/meshes/` |
| `demo_infantry.py` | 软件在环演示。MuJoCo 算物理，`test_infantry_sil` 跑固件的四关节云台 `FoldGimbal`、底盘 `SwerveChassis` 与两路 `DjiMotor`。Python 给操作请求，传递测量和力矩 |
| `compare_chassis.py` | 按反馈、场景和控制组批量启动独立的 SIL 进程，记录状态、分配、ESO、轮地接触、滑移和功率 |
| `plot_chassis.py` | 从单次力控试验记录生成同一时间窗的速度、合力与四轮力矩曲线 |
| `export_chassis.py` | 从步兵底盘 profile 导出电调 ID、机械标定和控制参数到 `test/host/sil/infantry_chassis_params.hpp`，`--check` 只检查同步 |
| `export_gimbal.py` | 导出步兵云台的链与折叠四连杆参数，并用 MuJoCo 生成对照数据，写 `test/host/unit/kinematics/infantry_gimbal_model.hpp`（Decision-20261219-02）与固件用的 `config/profiles/infantry_gimbal_dm_mc02/gimbal_model.hpp`（Decision-20261220-02）；改了质量或 CAD 后重跑 |
| `package_infantry.py` | 打包给其他组做仿真：MJCF、URDF、两份引用到的网格（改成 ASCII 文件名，对照表 `meshes/index.csv`）、质量表、报告与 `使用说明.md`（约定、关节与执行器表、估计值），写到 `build/robot_model/infantry_sim_<日期>_<提交>.zip`；不含控制程序 |
| `render_infantry.py` | 加载 MuJoCo 模型、静置仿真、出图（`infantry/render/`），或打开交互窗口 |
| `analyze_infantry.py` | 分析报告 `infantry/report.md` 与图 `infantry/report_*.png` |
| `infantry/cad_export/` | SolidWorks 导出（约 260 MB，**不入库**），从负责人电脑上的导出目录复制 |

`infantry/` 下的 `meshes/`、`render/` 由脚本生成，不入库；`infantry.urdf`、`infantry.xml`、
`model.json`、`mass_table.csv`、`report.md`、`report_*.png` 入库，没有 CAD 也能看结论。
URDF 与 MJCF 引用 `infantry/meshes/`，要显示外形得先在本机跑一次 `build_infantry.py`。

## 环境

需要 numpy、scipy、trimesh、fast-simplification（减面）、shapely 与 networkx（截面）、matplotlib、pillow；渲染、分析、云台参数导出和软件在环演示需要 MuJoCo。2026-12-19 在一台 Linux 虚拟机上 `import mujoco` 直接崩溃（非法指令），在 Windows（Python 3.14、MuJoCo 4.2.0）上正常；建模、渲染、分析、导出、演示脚本都在 Windows 上跑过（建模也在 Linux 上跑过，两边的输出只差浮点噪声与等价的四元数符号）。生成的文本一律写成 LF。蚊香板的有限元在 0.1 mm 网格时约占 1 GB 内存。

```sh
python -m venv .venv-model
.venv-model/bin/pip install -r tool/robot_model/requirements.txt   # Windows：.venv-model\Scripts\pip
```

## 用法

```sh
# 1. 把导出目录（含 *.urdf 与 meshes/）复制到 tool/robot_model/infantry/cad_export/
# 2. 生成模型（约 1 分钟；网格只在导出更新后重新减面）
python tool/robot_model/build_infantry.py
# 3. 核对：静置 2 s、打印悬挂与闭环残差、出四张图；--viewer 打开交互窗口
python tool/robot_model/render_infantry.py
# 4. 报告
python tool/robot_model/analyze_infantry.py
```

软件在环演示要先编出 C++ 程序 `test_infantry_sil`（宿主测试工程里的一个 target）。Linux 上就是 host-tests：

```sh
cmake --preset host-tests -B build/infantry-sil
cmake --build build/infantry-sil --target test_infantry_sil test_infantry_force
ctest --test-dir build/infantry-sil -R 'infantry_(sil|force)' --output-on-failure
python tool/robot_model/demo_infantry.py --sil build/infantry-sil/test/host/test_infantry_sil --check
# 去掉 --check 打开窗口
```

Windows 上没有本机编译器时，可以用 pip 的 `ziglang`（clang）。仓库的宿主构建按 GCC 零告警，clang 会多报几处
既有代码的告警（未用的私有成员、常量），所以包装脚本在最后加 `-Wno-error`，只用来编仿真程序：

```bat
python -m pip install ziglang
rem 在 %TEMP%\foray_zig 里写四个包装脚本，各一行：
rem   zig-cc.cmd     @python -m ziglang cc %*
rem   zig-c++.cmd    @python -m ziglang c++ %* -Wno-error
rem   zig-ar.cmd     @python -m ziglang ar %*
rem   zig-ranlib.cmd @python -m ziglang ranlib %*
cmake --preset host-tests -B %TEMP%\foray_host_tests -DCMAKE_C_COMPILER=%TEMP%/foray_zig/zig-cc.cmd ^
  -DCMAKE_CXX_COMPILER=%TEMP%/foray_zig/zig-c++.cmd -DCMAKE_AR=%TEMP%/foray_zig/zig-ar.cmd ^
  -DCMAKE_RANLIB=%TEMP%/foray_zig/zig-ranlib.cmd
cmake --build %TEMP%\foray_host_tests --target test_infantry_sil
python tool/robot_model/demo_infantry.py            # 默认在 %TEMP%\foray_host_tests 与 build/host-tests 里找
```

### 底盘闭环与验证

- 改了 `config/profiles/infantry_chassis_dm_mc02/params.hpp` 的底盘参数后运行 `python tool/robot_model/export_chassis.py`，重编 `test_infantry_sil`。宿主程序只包含生成的快照。仿真在内存里打开 `vehicle.enabled`，保留 profile 的 PID、限幅、轮径、舵轴位置、舵零位与方向。实车的在线调参和 Flash 快照不会自动带入。
- 每 1 ms，Python 发四轮、四舵的角度和角速度，顺序都是左上、左下、右下、右上。`chassis_bus.hpp` 按装配方向与传动比还原转子读数，量化为 8192 格/圈和整数 rpm，经两路 Mock CAN 回送。固件驱动解码后，`SwerveChassis` 执行对位、指令整形和逆解。默认 P 使用轮速 PI 和舵向串级控制。力控组在发送前用力控输出替换暂存的 PID 命令。两路控制帧的电流指令按型号转矩常数换回关节力矩，Python 写给 MuJoCo。复位会禁止一拍出力，重新对位时车轮力矩应为零。
- 指令通过 topic 每 2 ms 更新，未模拟 RS485 传输、总线排队与丢帧。仲裁仅模拟小陀螺联锁，云台 IMU 取刚体真值。电调假设电流立即跟随，下一拍反馈该电流，温度固定 30 ℃。模型的执行器仍按 MJCF 限幅，轮地摩擦和电机损耗待实测校准。
- CMake 找到 Python 3 时，CTest 检查参数同步、八轴速度扰动、对位、指令周期、失能和复位。无需安装 MuJoCo。
- `--check` 另需网格与 MuJoCo。先从静止分别直行、横移和自转，读取车体原点在车体系的速度，检查进入 RUN 后第 3 秒均值。再跑两个 40 s 循环，检查八轴出力、复位撤力和恢复、云台折叠与联锁。第一个循环 10–12 s 取云台系前进速度，14–21 s 取底盘自转角速度。复合动作只检查方向和量级（请求的 50%–150%），不能据此判定实车跟踪精度。

### 底盘控制对照（P、PL、L 与四个力控组）

见[验证方案](../../docs/ai/decisions/2026-12-20-步兵底盘力控MuJoCo验证方案.md)和[五组实测报告](../../docs/ai/decisions/2026-12-20-步兵底盘力控五组对照.md)。默认 `--group P --feedback truth`。PL 只把 P 的舵向换成二阶 LADRC，轮子仍走固件速度环，用来隔离舵向控制器的影响。舵向 LADRC 已进固件（`steer[i].law = 1`，Decision-20261219-01），P 以外的组都打开它，力控组只替换轮力矩。L 在 PL 的基础上把轮也换成固件的"力矩前馈 + 一阶 LADRC"（`wheel[i].law = 1`，参数取 profile），是实车 S2 的候选配置。`compare_chassis.py --groups` 可只跑其中几组。A 采用解析投影，B 采用带驱动力矩上下界的最小二乘。两者均用整车动力学前馈、车速外环和舵向二阶 LADRC。后缀 0 关闭轮侧修正，1 开启轮速误差一阶 LADRC。两档反馈均走模拟 CAN。truth 给底盘外环车体真值，sensors 使用轮速里程计与量化的模拟陀螺 z 轴，航向由积分得到。P 不使用新增外环。

在仓库根目录执行，下面的 `SIL` 路径对应 Linux 宿主构建。Windows 本机编译时用自己的 exe 路径替换。结果目录需独立；每条记录约 33 MB，六组完整一轮 156 条约 5 GB（Windows 本机 8 进程约 20 分钟）。

```sh
SIL=build/infantry-sil/test/host/test_infantry_sil
python tool/robot_model/demo_infantry.py --sil "$SIL" --group A1 --feedback sensors
python tool/robot_model/demo_infantry.py --sil "$SIL" --group B1 --feedback sensors --check
python tool/robot_model/compare_chassis.py --sil "$SIL" --jobs 4 --out build/force-run
python tool/robot_model/plot_chassis.py build/force-run/sensors-A1-G0.npz --start 8 --end 22
```

- 只跑基准地面单轴和联动，可加 `--scenes forward side spin G0 --feedback sensors`。中断后在同一命令末尾加 `--resume`，核对运行清单后复用完整的 NPZ，重算汇总并补齐缺项。改了场景脚本、网格或参数请换输出目录重跑。
- 输出包括 `run.json`、`summary.csv` 与按反馈、组别、场景命名的逐毫秒 NPZ。程序跑完整批后只要有一项失败就返回 1。G1 横移保留 8 秒判据，延长到 20 秒只用于定位超时。判读时同时查看运动指标，状态通过不代表达到实车精度。
- `plot_chassis.py` 输出在记录旁的 `plots/`，需要中文字体，WSL 可加 `--font /mnt/c/Windows/Fonts/msyh.ttc`。图中 20 ms 平均只用于展示，NPZ 保留原采样率。

改了 C++ 只需重编 `test_infantry_sil`。云台仿真参数（机构范围、过渡俯仰、增益）在 `infantry_sil.cpp` 开头，
与固件的 `config/profiles/infantry_gimbal_dm_mc02/params.hpp` 手工保持一致（测试不能依赖 config；力矩上限仿真用 7 N·m、
台架先用 3 N·m）。机构范围是占位值，待设计者核对。云台四个关节在仿真里默认用 LQR + ESO（Decision-20261220-05），
设环境变量 `FORAY_SIL_GIMBAL_LAW=pid` 换回 PID 对照；`demo_infantry.py --check` 另打印小陀螺稳态下的枪管指向误差。

改了质量：在 `mass_table.csv` 的"给定质量_g"一列填单件质量（同名零件共用一行），再跑 2–4。
重新导出 CAD 后，零件归属规则按零件名匹配，一般不用改；`build_infantry.py` 遇到没有规则命中的零件会报错。

## 模型约定

- 基座系就是 SolidWorks 装配体坐标系：x 朝车头（待确认）、y 朝左、z 朝上，原点在大 yaw 轴上、车架板面附近。
- 刚体树：
  - `chassis`（MuJoCo 里是自由体）
    - 每个模块 `steer_i` → `wheel_frame_i`（悬挂，沿 z 滑动）→ `wheel_i`
    - `big_yaw` → `small_yaw` → `fold`（折叠臂）→ `pitch`（发射机构、相机、外挂陀螺仪）
    - 折叠四连杆：`small_yaw` → `fold_crank`（电机）→ `fold_coupler`，在 MuJoCo 里用 connect 约束闭到 `fold`；URDF 不能闭环，两根杆并进 `small_yaw`，折叠做成普通转动关节。
- 零位（q = 0）：
  - 舵：轮子朝 +x 滚（轮轴沿 +y），逆时针为正，CAD 里的舵角见 `model.json` 的 `cad_steer_rad`；
  - 轮：绕 +y 正转时模块朝 +x 走；
  - 悬挂：向上（压缩）为正，0 是 CAD 位姿；
  - 云台各关节：0 就是 CAD 位姿（折叠收起、枪管水平）。yaw 绕 +z 逆时针为正；折叠、pitch 绕 +y，pitch 低头为正，折叠正转是臂抬起。
- 执行器（MuJoCo）：都是关节侧力矩；折叠的执行器在 `fold_motor`（曲柄）上。上限按电机峰值 × 传动比，规格待核对。
- 轮、舵关节的 armature 用架空辨识的 J（`test/data/chassis/README.md`）减去模型能算的部分，补上电机转子惯量。
- 云台关节的 armature 是 4310 的转子惯量，按估计值 0.002 kg·m²（输出轴）再乘传动比平方，待辨识。不能省：折叠电机的自由度上只挂着 37 g 的曲柄，没有转子惯量时仿真里的 PD 会高频抖振，带着折叠臂和 pitch 一起乱动。
- 悬挂：减震器弹簧 4 kN/m、行程 13 mm（负责人给定），经霍肯连杆的杠杆比换到轮心（`linkage.py`），在四分之一车重处线性化成滑动关节的刚度；阻尼仍是占位。
- 舵向蚊香板的扭转刚度由 `spiral_plate.py` 按中面截面做平面应力有限元算出，写进 `model.json`；碳板模量是假设值（`infantry_spec.py`），结果与模量成正比。还没放进 MuJoCo 模型（舵关节仍是刚性的）。

## 与原导出的差别（零件归属）

原导出只有 9 个 link、8 个 fixed 关节、没有质量。本模型按零件名与接触关系重新分组（规则在 `infantry_spec.py`），主要改动：

1. 每个 `wheelset_i` 拆成舵体、悬挂轮架（轮架、M3508、下减震器座）、轮（轮毂、包胶）；GM6020 的定子在车架上，归 `chassis`；
2. 原 `big_pitch` 拆成小 yaw（小 yaw 从动轮、折叠电机及座、折叠轴、缓冲板）、折叠臂（连架杆、侧供弹链支撑板与供弹链、两端轴承座）、四连杆两根杆；
3. pitch 电机（4310）、小 pitch 支撑件与传动件归 pitch 头：它们与发射上下板接触，电机随 pitch 头转；48T 从动轮固定在折叠臂上；
4. 外挂陀螺仪、它的壳和"通信"板贴在发射下板上，从 `big_yaw` 改到 `pitch`；
5. 云台主控（喵板）留在大 yaw 上。

## 待核对（负责人、设计者）

负责人 2026-12-19 已确认：CAD 的 +x 是车头；减震器弹簧 4 kN/m、行程 13 mm、无预压；悬挂阻尼没有数据（模型里是占位）；碳板模量按估计值 60 GPa，不实测；抬到顶（折叠角约 +61°）是设计的锁止位；大小 yaw 都是 44T:44T，抬升 48T、pitch 22T；舵向滑环电流够用；四个装甲板不计质量；电池按实际称重（667.3 g，已填进质量表）；其他零件按估算。

**几何与机构**
- [ ] wheelset_1–4 对应电调 ID 1–4（左上起逆时针）
- [ ] 上面"与原导出的差别"第 2–5 条的归属
- [ ] 悬挂偏软：4 kN/m 是减震器弹簧本身的刚度、无预压（已确认），静载就把轮心行程用掉 92%，只剩约 1 mm。换弹簧还是加预压，与设计者商定（两种改法的数值见 `infantry/report.md` §2）
- [ ] 各关节的机械限位（小 yaw、pitch、折叠）

**质量**（`mass_table.csv`，按单件质量 × 数量从大到小排）
- 填"给定质量_g"一列后重跑 `build_infantry.py`。用 WPS 或 Excel 另存成 GBK 也能读；重跑后表会写回带 BOM 的 UTF-8。
- 其余外购件、打印件按估算（负责人确认）：打印件按实心、外购件按体积 × 1.5，所以整车质量与舵向惯量偏大（模型舵向惯量比辨识值大约 25%）。
