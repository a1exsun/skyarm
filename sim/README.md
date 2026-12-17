# SkyArm G1 物理仿真（sim/）

MuJoCo 4.1.0 连续物理环境：双 UR5e 固定基座、左臂四杯负压、右臂 140 mm 等效平行夹爪、三段光电积放 `surfacevel` 输送带、出料台 A–D 和隔离台 Q、顶视/双腕/触发式底扫与侧扫相机、可贴标刚性箱。抓取只靠接触：没有 weld、mocap、物体附着、瞬移，不写包裹 `qpos`/`qvel`，不加 `xfrc_applied`。

> **当前状态（2026-12-17）**：本机（Mac）已按协调者要求停止一切仿真和渲染。下文"已实测"一节的数字全部来自停机前的运行，标明对应提交。之后按 Fable 审计做的修改（扫掠预检、成功判据、漏气失力、F/T 掉件判据、料箱间距、高度计对齐、右臂停靠位等）**只过了静态检查和不步进的几何测试，没有跑过仿真**，需要在 PC 上按"PC 待执行清单"复测。

## 文件

| 文件 | 作用 |
|---|---|
| `pyproject.toml`、`uv.lock` | 隔离的 uv 环境，Python 3.12，mujoco 4.1.0、mink 1.4.0、zxing-cpp 3.2.2、numpy、pillow；锁文件含 macOS arm64 和 Windows x64 轮子 |
| `fetch_assets.py`、`assets/menagerie_ur5e.sha256` | 按固定 commit 下载 Menagerie UR5e 并逐文件校验 SHA-256 |
| `platform_probe.py` | 平台探针：版本、离屏 RGB、皮带正反转、停带、零摩擦 |
| `scene.py` | MjSpec 场景构建，坐标系、尺寸、相机分辨率、面单绑定 |
| `runtime.py` | `Sim`：固定步长、PLC、逐杯真空模型、限力夹爪、关节轨迹、掉件判据、回调与事件 |
| `ik.py` | mink IK（私有 MjData） |
| `sweep.py` | 规划扫掠预检：私有规划模型、持件包络、20 mm 余量、腕翻拒绝 |
| `skills.py` | 控制器技能，只读传感器：`Cell` 与序列函数 |
| `experiments.py` | 场景、负例、步长敏感性、性能；`Monitor` 只用于评分 |
| `check_reach.py` | 运动学可达性与扫掠余量表（不步进、不渲染） |
| `check_label_faces.py` | 六面面单方向测试（要渲染，PC 上跑） |
| `test_static.py` | 纯函数与静态几何测试（不步进） |
| `examples/g1_frames.png` | 示例帧拼图（停机前 handover_220、flip_300、big_350 的运行） |

输出都写在被忽略的 `out/` 下。

## 安装与运行

### macOS（仅说明，本机现在不运行仿真）

```sh
cd sim
uv sync --python 3.12
.venv/bin/python fetch_assets.py          # 下载并校验 UR5e，24 个文件 ok
.venv/bin/python -m unittest test_static -v
.venv/bin/python check_reach.py
```

### Windows 原生 x64（PC 上执行）

PowerShell，仓库根目录。需要 uv 和支持 OpenGL 的显卡驱动；`mujoco.Renderer` 在 Windows 上默认用 GLFW 隐藏窗口，不要设置 `MUJOCO_GL=egl`/`osmesa`。

```powershell
cd sim
uv sync --python 3.12
.venv\Scripts\python.exe fetch_assets.py
.venv\Scripts\python.exe -m unittest test_static -v
.venv\Scripts\python.exe platform_probe.py
.venv\Scripts\python.exe check_reach.py
.venv\Scripts\python.exe check_label_faces.py
.venv\Scripts\python.exe experiments.py handover_220 big_350 flip_300
.venv\Scripts\python.exe experiments.py neg_no_force neg_frictionless neg_offset neg_leak neg_leak_partial neg_valve_off neg_estop neg_estop_air neg_sweep_hit neg_centered_handover
.venv\Scripts\python.exe experiments.py step_sensitivity
.venv\Scripts\python.exe experiments.py perf
.venv\Scripts\python.exe experiments.py --record flip_300
cd ..
sim\.venv\Scripts\python.exe telemetry\reader.py sim\out\telemetry\flip_300
sim\.venv\Scripts\python.exe telemetry\replay.py sim\out\telemetry\flip_300
```

`--record` 会删除并重建 `out/telemetry/<场景名>`。要保留旧包先改名。代码只用 `pathlib`，没有写死分隔符；`os.getloadavg` 在 Windows 上不存在，性能报告里记为 `null`。

每个场景写 `out/experiments/<名>/report.json`、`frames/`、`traj.npz`（50 Hz 的 qpos、皮带累计位移、ctrl、各杯真空）。退出码 0 表示全部成功；负例的"成功"指预期的失败确实发生并被传感器或事件发现。

## 坐标系与接口

- 世界系 z 向上，米、千克、秒、弧度，四元数 wxyz。输送方向 +x，带中心线 y=0，带面 z=0.75。左臂基座 (0, 0.45)，右臂基座 (0.75, −0.32)，均在 z=0.75 的立柱上。
- 相机（MuJoCo 约定，沿相机 −z 观察，图像上方为 +y）：`top` 1920×1440、`scan_bottom` 和 `scan_side` 3840×2880、fovy 60°、`left_wrist`/`right_wrist` 640×480、`overview`/`closeup` 1280×960。分辨率在 `scene.CAMERA_RES`，`Sim.meta()["cameras"]` 与之一致。
- 面单：`scene.Label(face, png, (宽, 高), offset)` 放进 `scene.Parcel(labels=[...])`。面坐标与感知约定一致：`+z:(+x,+y) −z:(+x,−y) +x:(+y,+z) −x:(−y,+z) +y:(−x,+z) −y:(+x,+z)`，+u 印刷右、+v 印刷上、u×v 为外法向，offset 以面中心为原点。每张生成纹理和仅视觉 geom `{包裹名}_label{i}`，与箱体同一刚体。实验里的面单 PNG 由 `perception/labels.py` 生成，文件名是哈希，单号不进资产名和 XML。
- 记录回调：`Sim.step()` 内先写 ctrl 和 `geom_surfacevel`，再 `mj_step`，再按注册顺序调用 `fn(m, d)`。`Sim.add_event_sink(fn)` 收到 `(step, t_sim, kind, fields)`，kind 只用 ADR 0001 的 12 种。`Sim.meta()` 给出皮带和出料台 geom 名（全部运行时 `surfacevel`）、相机分辨率、模型 XML、资产路径。
- 控制器（`skills.Cell` 和序列函数）只读：测距（光电、末端、两侧间隙、上游测高）、带编码器、关节位置、各杯真空、腕部力、夹爪开口和力。包裹位置来自传感器估计；评分用的 `Monitor` 读真值，但不交给控制器。
- 技能入口（操作台按此调用，签名稳定）：`infeed`、`scan_bottom`、`handover`、`place_left`、`place_right`、`pitch_down`、`side_regrasp_flip`、`phase`，以及 `Cell.move_j/move_l/move_via/suction_pick/suction_release/grip_close`。`Sim`：`step/run_until/wait/sensors/trigger_estop/meta`。

## 夹具、控制与传感器

| 项 | 参数 |
|---|---|
| UR5e | Menagerie c78175e，位置伺服 kp 2000/500，限矩 150/28 N·m；连杆和工具按已配置载荷做重力补偿，补偿力矩计入执行器限矩；包裹不补偿 |
| 吸具 | 4 杯 Ø40 mm，间距 80×60 mm；每杯一个 10 mm 行程波纹管滑动关节（1500 N/m）加 ±10° 弯曲铰（3 N·m/rad，假设值）；杯沿 8 个 3 mm 接触球 |
| 密封 | 8 个杯沿点都接触同一 geom 且法向偏差 ≤10° 才算密封；真空一阶建立 τ=0.15 s，泄放 τ=0.04 s，供气 55 kPa |
| 吸力 | MuJoCo adhesion 执行器，作用于该杯的接触，上限 p·A（约 69 N/杯）。未密封或压力低于 27.5 kPa（唇边失去预压，假设值）时力为 0 |
| 夹爪 | 两指滑动关节加等距联动约束，开口 0–140 mm，位置执行器限力 100 N（2F-140 公开规格 10–125 N），指垫 60×36 mm |
| 摩擦 | 全局 `fricmix=min`，接触摩擦取两者较小值：包裹 0.6、皮带 0.9、指垫 1.2、杯沿 1.0、护栏 0.05 |
| 皮带 | 三段 `surfacevel`，0.25 m/s，加减速 2 m/s²；零压积放；出料台 0.15 m/s，放件时暂停 |
| 掉件判据 | 左：腕部力传感器负载在 40 ms 内低于持件负载的 40 %；真空低于 80 % 另发低真空报警（报警不等于掉件）。右：开口偏离夹紧值 >10 mm 或 <5 mm |
| 扫掠预检 | 私有规划模型，机器人和持件包络对环境、另一臂、本臂上段连杆留 20 mm；持件关节运动中工具轴偏离端点插值 >20° 视为腕翻而拒绝；拒绝后试反向转底座，`move_via` 横移失败时改直线 |
| 成功判据 | 技能全部成功、真值落入解码路由的出口、无非预期接触、无掉件事件、释放时箱底离台 ≤10 mm、目标台面连续支撑 ≥0.5 s |

## 已实测（Mac，停机前）

环境：macOS arm64，Python 3.12.11，MuJoCo 4.1.0。测时机器有其他负载，性能数字不能当作性能结论。

- 平台探针（1e5cd17）：皮带 ±0.3 m/s 时 1 kg 箱 2 s 后速度 ±0.300 m/s；停带 0；零摩擦 0.0002 m/s。离屏首帧 71.5 ms。运行时改带速前要置 `flg_surfacevel=1`。
- 积放（452c753 后）：两件进料，末端停位，传感器测长与测高和真值一致（220 mm 测得 0.220 m）。
- mink 1.4.0 在 4.1.0 上 IK 3 步收敛，`left_target` 估计与真值误差 <0.1 mm。
- 三个场景，提交 0012087 加未提交的扫掠预检（停机前最后一次全部成功的版本）：
  - handover_220（220×160×80，1 kg）：入料测长、四杯 44→55 kPa 全密封、底扫 3840×2880 读出 Code128 `SA20481733`，路由 C；右爪 100 N 跨 80 mm 高度交接，交接后静持 2 s 滑移 0.03 mm 以内；放到 C，被外送入箱。非预期接触 0。仿真 40.0 s，墙钟 6.0 s。
  - big_350（350×250×200，2.5 kg）：顶吸，底扫读出 `SA77310429` 路由 D，交接按超行程被拒，左臂放 D。非预期接触 0。
  - flip_300（300×220×110，1.5 kg）：底扫读出路由 A；交接；右臂俯仰 90° 时包裹在指间滑移约 5.6 mm、1°；左臂侧吸原底面、右臂松开、左臂再转 90°，原底面朝上（箱体 z 轴 −1.0）后放到 A。提交 0012087 时成功；居中侧吸修改后的最后一次运行在放 A 前被腕翻检查拒绝，随后加了 `move_via` 的直线横移回退，**未复测**。
- 底扫解码：单帧渲染约 50–107 ms，解码约 105–200 ms（负载相关）。现在物理按固定 0.25 s 延迟推进，实测值写进 decode 事件，保证逐位可复现。
- 录制：`--record flip_300` 生成自包含包（32259 步，64.5 s），`telemetry/reader.py` 无问题，`telemetry/replay.py` 131 个区间逐位重放一致。该包录于脏工作树，PC 上要用干净提交重录。

开发中发现并已修正的问题（都由仿真暴露）：单臂 180° 俯仰会让工具压到前臂；向上俯仰会让腕部撞出料台；IK 分支跳变让前臂扫到持件；右臂停靠位挡住大箱；出料台外送未登记导致重放发散；上游测高与光电不对齐（后件污染前件高度）；C、D、Q 料箱相互重叠，现已拉开到 12 mm 间隙。

## 负例（已编写，Mac 停机后未运行）

| 场景 | 条件 | 预期 |
|---|---|---|
| `neg_no_force` | 夹持力上限 3 N | 交接后滑落，右臂开口判据发 drop |
| `neg_frictionless` | 包裹 μ=0（建模时声明） | 夹不住，掉落并发 drop |
| `neg_offset` | 吸具偏 90 mm，两杯悬出箱边 | 未密封，拒绝抓取，件留在带上 |
| `neg_leak` | 搬运中四杯全漏（60/s） | 真空降到唇边阈值以下，吸力归零，掉落，F/T 判据发 drop |
| `neg_leak_partial` | 轻微漏气（2/s） | 低真空报警，仍持件，无 drop |
| `neg_valve_off` | 搬运中关阀 | 立即掉落并发 drop |
| `neg_estop` | 搬运中急停，保留气源 | 两臂保持、皮带停、件不掉 |
| `neg_estop_air` | 急停并断气 | 真空衰减，测得持件时长后掉落 |
| `neg_sweep_hit` | 放件后左臂（已关阀）被命令压到等待中的第二件 | 监视器记为非预期接触，附当时阶段、真空、密封和第二件位移 |
| `neg_centered_handover` | 220 箱吸具居中 | 交接因杯指间隙 <10 mm 被拒 |
| `step_sensitivity` | handover_220 在 0.5/1/2/4 ms | 全部成功，放置位置差 ≤5 mm |
| `perf` | 60 s 三件积放，顶视 15 Hz、双腕 10 Hz 渲染 | 报告实时比和负载 |

`check_reach.py` 已在 Mac 上跑过（纯运动学，约 0.6 s）：左臂对三类箱都能到 A、B、C、D、Q 且扫掠余量 ≥20 mm；右臂只能到 C（D 超出可达，Q 会让臂折到自身）。因此 `scene.RIGHT_OUTLETS = ("C",)`，其他去向由左臂放，大箱能到所有出口。

## PC 待执行清单

1. `uv sync`、`fetch_assets.py`、`test_static`、`platform_probe.py`，确认 Windows 下版本、离屏渲染和皮带。
2. `check_label_faces.py`：六面都应 ok。不只看二维码能否读出。
3. `experiments.py handover_220 big_350 flip_300`：三项 success，`release.release_gap_m ≤ 0.010`、`release.support_s ≥ 0.5`、`drops` 为空、`collisions` 为空。flip_300 的居中侧吸和直线横移回退是新的，要重点看。
4. 全部负例，每项 `observed` 为 true。
5. `step_sensitivity` 和 `perf`，记录机器负载。
6. `--record flip_300` 在干净提交上重录到新目录（不要覆盖原包），再跑 reader 和 replay。
7. 复现 Fable 的审计用例（`out/audit-g1/` 下的 probe 脚本）：高处释放必须判失败；D 落点 ±30 mm 应被扫掠预检拒绝或安全完成；料箱不再重叠；`leak_extra=25` 必须掉件；紧邻进料测高正确。

## 限制

- 吸盘是"杯沿多点接触 + adhesion 执行器 + 一阶气路"的等效模型，弯曲刚度和唇边阈值是假设值，没有对真实吸盘标定。夹爪是等效联动，不是 Robotiq 原厂模型。软袋、圆筒未建模。
- 包裹偏航假设由护栏对正，没有估计偏航；长度来自进料编码器，按光电遮挡计，件与件间距小于约 6 cm 时会被并成一件。
- 顶视相机在左臂待机位时被遮挡（示例帧 1），供感知参考。
- 脚本技能知道包裹类别和流程，不是盲测；路由由真实解码决定。
- 没有墙钟节拍器：仿真比实时快时不等待，`perf` 只报告实时比。性能数字没有在空载机器上测，未验证实测性能。
- 扫掠预检只看规划模型里的机器人、持件包络和静态环境，看不到带上等待的其他包裹；`neg_sweep_hit` 演示的正是这种情况由监视器事后发现。
