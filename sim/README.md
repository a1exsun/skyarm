# SkyArm G1 物理仿真（sim/）

MuJoCo 4.1.0 连续物理环境：双 UR5e 固定基座、左臂四杯负压、右臂 140 mm 等效平行夹爪、三段光电积放 `surfacevel` 输送带、出料台 A–D 和隔离台 Q、顶视/双腕/触发式底扫与侧扫相机、可贴标刚性箱。抓取只靠接触：没有 weld、mocap、物体附着、瞬移，不写包裹 `qpos`/`qvel`，不加 `xfrc_applied`。

> **当前状态（2026-12-17）**：全部在本机 Mac 串行实测（`nice -n 15`，单任务），下文数字都来自提交 16bb013 之后的运行。

## 文件

| 文件 | 作用 |
|---|---|
| `pyproject.toml`、`uv.lock` | 隔离的 uv 环境，Python 3.12，mujoco 4.1.0、mink 1.4.0、zxing-cpp 3.2.2、numpy、pillow |
| `fetch_assets.py`、`assets/menagerie_ur5e.sha256` | 按固定 commit 下载 Menagerie UR5e 并逐文件校验 SHA-256 |
| `platform_probe.py` | 平台探针：版本、离屏 RGB、皮带正反转、停带、零摩擦 |
| `scene.py` | MjSpec 场景构建，坐标系、尺寸、相机分辨率、面单绑定 |
| `runtime.py` | `Sim`：固定步长、PLC、逐杯真空模型、限力夹爪、关节轨迹、掉件判据、回调与事件 |
| `ik.py` | mink IK（私有 MjData） |
| `sweep.py` | 规划扫掠预检：私有规划模型、持件包络、20 mm 余量、腕翻拒绝 |
| `skills.py` | 控制器技能，只读传感器：`Cell` 与序列函数 |
| `experiments.py` | 场景、负例、步长敏感性、性能；`Monitor` 只用于评分 |
| `check_reach.py` | 运动学可达性与扫掠余量表（不步进、不渲染） |
| `check_label_faces.py` | 六面面单方向测试：角标方向、镜像、空白面单无误检 |
| `test_static.py` | 纯函数与静态几何测试（不步进） |
| `examples/g1_frames.png` | 示例帧拼图（早期 handover_220、flip_300、big_350 运行，灯光调整前） |

输出都写在被忽略的 `out/` 下。

## 安装与运行

```sh
cd sim
uv sync --python 3.12
.venv/bin/python fetch_assets.py                     # 下载并校验 UR5e，24 个文件 ok
.venv/bin/python -m unittest test_static -v          # 纯函数和静态几何
.venv/bin/python platform_probe.py
.venv/bin/python check_reach.py
.venv/bin/python check_label_faces.py
nice -n 15 .venv/bin/python experiments.py handover_220 big_350 flip_300
nice -n 15 .venv/bin/python experiments.py neg_no_force neg_frictionless neg_offset neg_leak neg_leak_partial \
    neg_valve_off neg_estop neg_estop_air neg_sweep_hit neg_centered_handover
nice -n 15 .venv/bin/python experiments.py step_sensitivity
nice -n 15 .venv/bin/python experiments.py perf
nice -n 15 .venv/bin/python experiments.py --record flip_300   # -> out/telemetry/flip_300_<git 短哈希>
cd ..
sim/.venv/bin/python telemetry/reader.py sim/out/telemetry/flip_300_<哈希>
sim/.venv/bin/python telemetry/replay.py sim/out/telemetry/flip_300_<哈希>
```

请串行运行，不要并发压测。`--record` 的目标目录带提交哈希，目录已存在时记录器拒绝写入，不会覆盖旧包。每个场景写 `out/experiments/<名>/report.json`、`frames/`、`traj.npz`（50 Hz 的 qpos、皮带累计位移、ctrl、各杯真空）。退出码 0 表示全部成功；负例的"成功"指预期的失败确实发生并被传感器或事件发现。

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

## 实测结果（本机 Mac，16bb013 之后）

环境：macOS arm64，Python 3.12.11，MuJoCo 4.1.0。测试时机器负载均值约 30–50（其他项目在跑），性能数字只代表这种负载下的情况。

**主路径三件**（全部成功：真值落入解码路由的出口、无掉件、无非预期接触、释放离台 ≤10 mm、支撑 ≥0.5 s）

| 场景 | 读码（scan_bottom 3840×2880） | 出口 | 释放离台 | 支撑 | 仿真 / 墙钟 |
|---|---|---|---|---|---|
| handover_220（220×160×80，1 kg，吸具偏 25 mm，交接） | `SA20481733` ok | C | −0.25 mm | 4.25 s | 42.5 s / 3.8 s |
| big_350（350×250×200，2.5 kg，交接按超行程拒绝） | `SA77310429` ok | D | −0.24 mm | 3.01 s | 28.4 s / 2.8 s |
| flip_300（300×220×110，1.5 kg，交接、俯仰、侧吸、原底面朝上） | `SA51902866` ok | A | −0.25 mm | 3.19 s | 76.1 s / 7.7 s |

flip_300 的修复（9e9465f）：取件抬升时持件包络从自身皮带上离开属于允许接触；侧吸时两个工具都可碰件；侧吸 IK 以最终朝下位姿只转 wrist 1 作为种子，左臂翻面后仍在标准 wrist 2 分支，去 A 不再需要腕翻。20 mm 扫掠余量和释放判据没有改。

**负例**（10 项全部按预期失败并被发现）

| 场景 | 实测 |
|---|---|
| neg_no_force | 3 N 夹持，交接后滑落，开口判据在 24.1 s 发 drop |
| neg_frictionless | μ=0：皮带 6 s 只带动 1.8 mm；件放在末端时，吸杯一压就把它推开 0.36 m，取件失败 |
| neg_offset | 吸具向 −x 偏 90 mm：两杯 54.3 kPa 密封，两杯悬空 2.8 kPa、密封 0，拒绝取件，件留在带上。向 +x 偏会先被扫掠预检拒绝（杯沿离末端挡板 18.6 mm） |
| neg_leak | 四杯全漏：52 ms 后腕部负载判据发 drop，件掉落 |
| neg_leak_partial | 轻微漏气：只发低真空报警，件仍在吸盘上，无 drop |
| neg_valve_off | 搬运中关阀：68 ms 后 drop，件掉落 |
| neg_estop | 急停保气：TCP 漂移 2.6 mm，皮带全停，真空 54.6 kPa，件仍在吸盘上 |
| neg_estop_air | 急停断气：376 ms 后真空降过唇边阈值、drop |
| neg_sweep_hit | 放件后左臂（已关阀）被命令压进末端等待的第二件：32 个杯沿接触对记为 retreat 阶段非预期接触，峰值法向力约 3–6 N，首次接触时四杯 0 kPa；第二件位移 1.3 mm |
| neg_centered_handover | 吸具居中：杯指间隙 <10 mm，交接被拒 |

**步长敏感性**（handover_220）：0.5、1、2、4 ms 全部成功、都落 C。放置位置相对 0.5 ms 的偏差为 0.86、2.94、7.14 mm。按 ≤5 mm 的标准 4 ms 超出，0.5–2 ms 合格；默认 2 ms。

**可达性**（`check_reach.py`）：17/17 通过。左臂对三类箱都能到 A–D 和 Q，扫掠余量 ≥20 mm；右臂只放 C。

**六面面单**（`check_label_faces.py`）：六面方向都正确，无镜像，空白面单无误检。侧面和底面亮度约为顶面的 67%（绿色角标 86 对 189），所以判据用通道主导而不是固定亮度阈值。结果和原始角标颜色在 `out/label_faces/result.json`。

**灯光与扫码**（d5ae36e，采用 perception/station_check 的建议值）：顶视 1920×1440 饱和像素 0.05%，取件区纸箱 (171,135,89)、地面 (161,161,157)。perception/station_check 在新灯光下 20 组读码 19 组 ok，唯一失败是顶视 110 mm Code128（1.32 px/模块，低于可读线，顶视只负责找标）；scan_side 改为 55° 后 70 mm Code128 为 2.56 px/模块。

**多朝向侧扫**：`scan_bottom(..., yaw=…)` 在 0°、90°、−90°、180° 四个朝向各读出一面侧标。

**性能**（`perf`，60 s 三件积放）：纯物理实时比 37；加顶视 15 Hz 1920×1440 和双腕 10 Hz 640×480 渲染后为 2.8。没有墙钟节拍器，实时比 >1 只说明能跟上实时。

**录制包**：`out/telemetry/flip_300_16bb013`（38060 步，76.1 s，123 MB，含 decode 原始事件、哈希命名面单、出料台速度）。`telemetry/reader.py` 无问题，`telemetry/replay.py` 154 个区间逐位一致。manifest 记为 dirty，脏路径都在 cockpit/、evaluation/、render/（别人正在改），sim/ 是干净的。旧包 `out/telemetry/flip_300` 保留未动。

**独立判分**：evaluation/grade.py 需要 cockpit 批次格式（telemetry、ops、frames、batch.json 和真值登记）。本目录的场景还没有按这个格式出批次，联合判分待与 evaluation 作者对接。

开发中由仿真暴露并已修正的问题：单臂 180° 俯仰会让工具压到前臂；向上俯仰会让腕部撞出料台；IK 分支跳变让前臂扫到持件；右臂停靠位挡住大箱；出料台外送未登记导致重放发散；上游测高与光电不对齐（后件污染前件高度）；C、D、Q 料箱相互重叠，现已拉开到 12 mm 间隙；翻面后左臂停在另一腕分支。

## 限制

- 吸盘是"杯沿多点接触 + adhesion 执行器 + 一阶气路"的等效模型，弯曲刚度和唇边阈值是假设值，没有对真实吸盘标定。夹爪是等效联动，不是 Robotiq 原厂模型。软袋、圆筒未建模。
- 包裹偏航假设由护栏对正，没有估计偏航；长度来自进料编码器，按光电遮挡计，件与件间距小于约 6 cm 时会被并成一件。
- 顶视相机在左臂待机位时被遮挡（示例帧 1），供感知参考。
- 步长 4 ms 时放置偏差 7.1 mm，超出 5 mm 标准；只在 0.5–2 ms 下满足。
- 脚本技能知道包裹类别和流程，不是盲测；路由由真实解码决定。
- 没有墙钟节拍器：仿真比实时快时不等待，`perf` 只报告实时比。性能数字没有在空载机器上测，未验证实测性能。
- 扫掠预检只看规划模型里的机器人、持件包络和静态环境，看不到带上等待的其他包裹；`neg_sweep_hit` 演示的正是这种情况由监视器事后发现。
