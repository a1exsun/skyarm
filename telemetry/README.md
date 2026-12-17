# telemetry：轨迹记录、离线读包与一致性验证

按 [0001 第 9 节](../docs/architecture/0001-parcel-cell.md) 和 [验收表 A5、A6、B6、G 节](../docs/architecture/acceptance.md) 落地。供独立评分进程和 Blender 离线重渲染使用。本目录不做成片。测试与实测结果见 [REPORT.md](REPORT.md)。

## 文件

| 文件 | 作用 | 依赖 |
|---|---|---|
| `recorder.py` | 活仿真里的记录器，挂在 `Sim.add_step_callback` 上 | MuJoCo、numpy |
| `mixed_codec.py` | [混合进料四短包无损分片实验](MIXED_CODEC.md) | numpy |
| `mixed_replay.py` | [混合进料 v2 独立重积分与容量实测](MIXED_REPLAY.md) | MuJoCo、numpy |
| `reader.py` | 离线读包、插值取样、一致性验证，命令行入口 | 只要 numpy |
| `replay.py` | 只用包内文件重载模型，从检查点逐位重放 | MuJoCo、numpy |
| `minisim.py` | 简化但真实的 MuJoCo 动态场景，接口与 `sim/runtime.py` 相同 | MuJoCo |
| `physbench.py` | 严格物理基准核验：以包外的干净重建或预登记模型为准，见下文 | MuJoCo、numpy |
| `bench.py` | 样例包、开销与磁盘基准、整机联调与沙箱独立重放 | MuJoCo、Pillow |
| `test_telemetry.py` | 29 个测试，全部要步进仿真 | MuJoCo、Pillow |
| `test_physbench.py` | 7 个纯逻辑测试，加 14 个仿真反例（设 `SKYARM_SIM_TESTS=1` 才运行，避免误起仿真） | MuJoCo |
| `sample/` | 样例包：3.2 s、1 s 一段、含贴图面单 | — |

## 用法

在仓库根目录：

```sh
sim/.venv/bin/python -m unittest discover -s telemetry -t telemetry -v   # 全部测试
sim/.venv/bin/python telemetry/reader.py telemetry/sample                # 离线验证，不需要 MuJoCo
sim/.venv/bin/python telemetry/reader.py PKG --model-sha <期望的 model.mjb SHA-256>
sim/.venv/bin/python telemetry/replay.py telemetry/sample                # 逐位重放
sim/.venv/bin/python telemetry/bench.py sample                           # 重建样例包
sim/.venv/bin/python telemetry/bench.py load --boxes 60                  # 60 箱接触负载基准
sim/.venv/bin/python telemetry/bench.py cell --seconds 60                # 接 sim/runtime.py 整机联调
```

`reader.py` 和 `replay.py` 发现问题时退出码为 1，并在 JSON 的 `problems` 里逐条列出。


## 严格物理基准核验（physbench）

**一般验证不等于物理基准合格。** `reader.verify` 加 `replay.replay` 只证明"轨迹由包里的 model.mjb 算出"。审计（out/audit-g1/probe_cheat.py）实测：开局前把摩擦改成 5 倍、给箱子加重力补偿，记录器照常录下改过的模型，一般重放全部通过。只有 `physbench.strict_verify` 给出 `"physics_benchmark": "pass"` 时，才能说物理基准合格。

可信基准不从包里取，有两个来源：

- **干净重建**：评分进程用冻结源码另建 `Sim(parcels)`，在第一步之前、在任何故障钩子之前，调用 `Reference.from_live(sim.model, sim.data, sim.spec.to_xml(), sim.meta()["belts"])`。
- **预登记目录**：`ref.save(DIR)` 写出 model.mjb、state0.npy、model.xml、belts.json，并返回摘要。摘要要登记在包外（台账或评分配置）。核验时用 `Reference.load(DIR, 登记的摘要)`，目录被改过就报错。

```sh
sim/.venv/bin/python telemetry/physbench.py PKG --reference REFDIR --reference-digest SHA [--allow allow.json]
sim/.venv/bin/python telemetry/physbench.py digest REFDIR
```

逐项检查，任何一项不过即为 fail：

| 类别 | 检查 |
|---|---|
| `package`、`timing` | 一般验证通过、包已关闭、从第 0 步且 t=0 开始 |
| `platform` | 录制时的 MuJoCo 版本、操作系统、CPU 与核验机相同（manifest 的 `platform`；旧包由 `machine.platform` 字串推出） |
| `gravity`、`mass_inertia`、`friction`、`gravcomp`、`collision_constraint_switches`、`solver_options`、`other` | 包内 model.mjb 的每个数组、尺寸和选项都与基准相同。只有随机化清单上的元素可以不同，且须在界内 |
| `mjb_vs_xml` | 包内 model.xml 与基准 XML 用同一份包内资产编译，结果相同 |
| `initial_state` | 第 0 步检查点的完整积分状态（qpos、qvel、ctrl、外力、eq_active、mocap）等于基准初态 |
| `belts` | 皮带 geom 与基准相同，`surfacevel_pre` 只有沿带分量 |
| `replay` | 用基准模型（清单上的值从包里拷入）从第 0 步连续重放，不在中途从包内检查点重置，每行 body 位姿和每个检查点逐位一致 |

随机化清单是 JSON 列表，由评分方给出，不由记录方给出：

```json
[{"field": "geom_friction", "name": "p00_abc123", "col": 0, "min": 0.25, "max": 0.6},
 {"field": "init.qpos", "joint": "p00_abc123", "col": 0, "min": -1.95, "max": -1.85}]
```

`field` 可以是模型数组（行用 `name` 或 `index` 定位，列用 `col`），也可以是 `init.qpos` 或 `init.qvel`（用 `joint` 名或 `index` 定位）。界含端点。

**平台边界。** MuJoCo 的结果只在同一版本、同一操作系统和同一 CPU 架构上逐位可复现，manifest 的 `platform` 记录这三项。换了其中任何一项，严格核验都报 `platform`。别处录制的包只能用于离线校准；冻结验收须在验收机上原生录制，并用同一版本核验。

**冻结认证。** `physics_benchmark` 只看物理。`frozen_certified` 还要求：manifest 记有 git 提交、录制时工作树干净（`git.dirty` 为 false，`dirty_paths` 为空），并且提交等于评分方传入的 `frozen_commit`（命令行为 `--frozen-commit`）。没有 git 身份或带脏文件的包，物理可以通过，但不能认证为冻结版。

**仍然拦不住的。** ctrl 和皮带速度是输入。核验只证明"在基准物理下，这组输入产生了这条轨迹"，不判断输入本身是否合规。评分进程与记录在同一用户下运行，干净重建所用的源码和预登记摘要，其可信度取决于冻结流程。

### 接入仿真

```python
from recorder import Recorder

meta = sim.meta()
rec = Recorder(
    sim.model,
    sim.data,
    "runs/<批次>",
    belts=meta["belts"],
    cameras=meta["cameras"],
    model_xml=meta["model_xml"],
    asset_files=meta["asset_files"],
    seed_sha256=meta["seed_sha256"],
    clock=meta["clock"],
)
sim.add_step_callback(rec.on_step, every=1)  # 必须是 1
sim.add_event_sink(rec.sink)  # fn(step, t_sim, kind, fields)
...
rec.close()  # 写最终检查点、state.npz 和完整 manifest
```

只有物理线程可以写入运行中的 `d.ctrl` 和 `m.geom_surfacevel`。技能线程应提交待执行目标，由物理线程在步开始时应用。记录器在步后读取这两个数组。若其他线程在求解期间或回调前改写它们，`ctrl_pre` 或 `surfacevel_pre` 就可能提前一拍，导致严格回放失败。

与物理开发约定的回调次序：控制器和 PLC 写 `ctrl` 与 `geom_surfacevel`，然后 `mj_step`，然后按注册顺序调用回调，回调返回后才进入下一步的控制器写入。记录器只读 `d`，位姿在私有 `MjData` 上由 `qpos` 和 mocap 重算，所以不会改变控制器读到的 `d.xpos`。目标目录非空时拒绝写入。写盘线程出错后，下一次 `on_step` 抛异常，批次不会在没有记录的情况下继续跑。

### 长批次流式核验

`continuous30_v1` 按 500 Hz 连续记录，30 分钟有 900001 行，90 分钟有 2700001 行，均含初始行。只做完整性检查时用 `reader.verify(path, on_segment=fn)`。严格认证用下面的接口，避免用会全量拼接的 `Package` 和普通 `replay.py` 处理长包。

```python
result = physbench.strict_verify_stream(path, ref, (), frozen_commit=commit, on_segment=fn)
```

`fn(segment_dict)` 每次只读一片，首片含第 0 行。严格核验只从第 0 步初始化一次，逐步比较刚体位置和四元数、传感器向量、接触数及全部六组接触字段，遇到检查点只比对。每片接触偏移从零起算。16 条皮带各自沿局部 x 轴累加，跨片延续。回调只保留归约结果，避免持有数组视图。后续任一片、事件链、整批时钟或哈希失败都应丢弃已累积结果。查看顶层 `summary` 和 `ok`，冻结验收还必须检查 `frozen_certified`。外部仍需把 manifest 的哈希绑定到批次凭据。

**容量预检。** 每步原始字节为 `28 + 28*(nbody+ncam) + 56*带数 + 8*nu + 4*nsensordata + 80*接触数`。例如平均 120 个接触，270 万步仅接触就有 25.92 GB。每 5000 步落一片，写盘队列最多等待两片，积压会阻塞并计入墙钟。还需计入正在记录和正在压缩的片、接触拼接副本、模型和资产。核验保留整批标量时钟与检查点，分别约为每行 24 字节及每个检查点 `8*(1+state_size)` 字节，拼接和统计有临时副本。

旧 60 箱高接触场景的无损压缩速率约 3.2 MB/s（见 REPORT），按此估算六批各 30 或 90 分钟约需 34.6 或 103.7 GB，仅含步数据。新线压缩率和 CPU 峰值待测。每批前按剩余时长和批数检查可用空间，另计帧图、检查点、参考模型、日志、临时文件和系统余量。500 Hz 每步仅 2 ms，检查热路径统计、写盘耗时、队列峰值及墙钟守卫，不能把历史均值当成新线保证。

### 离线读取

```python
from reader import Package

pkg = Package("telemetry/sample")  # 未关闭的包需 allow_incomplete=True
pkg.rows["body_pos"]  # (步数, nbody, 3)
pkg.sample(37 / 30)  # 第 37 帧 @30 fps：位置线性插值、姿态球面插值、皮带位移插值
pkg.geom_world()  # 全部 geom 的世界位姿，由 body 位姿和静态局部位姿推出
pkg.contacts(step)  # 该步的接触
```

`np.load` 一律 `allow_pickle=False`，遇到对象数组直接报错。

## 包结构

| 文件 | 内容 |
|---|---|
| `manifest.json` | 格式版本、git 提交与是否脏、MuJoCo/numpy/Python 版本、机器与负载、模型和资产哈希、种子哈希、时钟模式、步长、皮带名、相机内参、分段与检查点参数、各文件哈希、统计 |
| `model.mjb` | 编译后的完整模型，含网格和贴图像素。重放和渲染的权威来源 |
| `model.xml` | `spec.to_xml()` 原文，按文件名引用资产 |
| `assets/` | 网格和面单贴图的逐字节副本，文件名唯一；manifest 记 SHA-256 和原路径 |
| `static.npz` | 静态几何：body 树、geom 类型/尺寸/局部位姿/颜色/材质、编译后网格顶点和面、相机挂载与 fovy、关节、传感器、执行器、材质和贴图表 |
| `steps/NNNNN.npz` | 每个物理步一行，默认 5000 步（10 s）一段，由后台线程原子写入 |
| `index.jsonl` | 每段一行：文件、SHA-256、首末步号、行数、上一行哈希 |
| `events.jsonl` | 事件，每行带上一行的 SHA-256 |
| `state.npz` | 全部检查点，与各段内的检查点相同 |

## 步数据字段

第 k 行分两类时刻，这是本格式最重要的约定。

- **积分后时刻 t = k·dt**：`step`、`t_sim`、`t_wall_ns`、位姿、相机、`belt_travel`。
- **接触时刻 t = (k−1)·dt**：带 `_pre` 后缀的字段。它们是 `mj_step` 内部在积分前求得的量，也就是驱动 k−1 → k 这一步的量。

| 字段 | 类型、形状 | 说明 |
|---|---|---|
| `step` | int64 | 物理步号，连续无缺口 |
| `t_sim` | float64 | 原样记录的 `d.time`，验证要求与 `step×dt` 相差不超过 1 µs。渲染取样请用 `step×dt` |
| `t_wall_ns` | int64 | 单调时钟，回调进入时刻 |
| `body_pos`、`body_quat` | float32，(nbody, 3/4) | 全部刚体的世界位姿，含静止件，四元数 wxyz |
| `cam_pos`、`cam_quat` | float32，(ncam, 3/4) | 全部相机的世界位姿。相机朝自身 −z 看，图像向上为 +y |
| `belt_travel` | float64，(皮带数) | 自开始记录以来的累计位移，逐步累加 `surfacevel_pre[...,0]×dt` |
| `surfacevel_pre` | float64，(皮带数, 6) | 该步实际生效的 `geom_surfacevel`。`flg_surfacevel` 为 0 时记 0 |
| `ctrl_pre` | float64，(nu) | 该步用的控制量 |
| `sensor_pre` | float32，(nsensordata) | 该步积分前算出的传感器值 |
| `contact_n_pre` | int32 | 该步积分前的接触数，下面各数组按它拼接 |
| `contact_geom` | int32，(C, 2) | 接触双方 geom 编号 |
| `contact_pos`、`contact_normal` | float32，(C, 3) | 接触点与法向（geom1 指向 geom2） |
| `contact_dist` | float32，(C) | 穿透距离，负值为穿透 |
| `contact_friction` | float32，(C, 5) | 接触里实际生效的摩擦系数，供 B6a 核对 |
| `contact_force` | float32，(C, 6) | 接触坐标系下的力，与 `mj_contactForce` 相同 |
| `ckpt_step`、`ckpt_state` | int64、float64 | 本段的检查点，`mjSTATE_INTEGRATION` 布局，首元素为时间，随后是 qpos |

第 0 行是开始记录时的状态，`_pre` 字段为 NaN，接触数为 0。检查点在第一行、每 0.5 s 和最后一行各存一份。

**与 0001 第 9 节的差异。** `surfacevel` 和 `ctrl` 用 float64 而不是 float32，否则重放无法逐位一致。逐步 `qpos` 不存（60 箱时占压缩后体积的三成），无滞后检查改用检查点里的 qpos，重放改为逐步比对 body 位姿。geom 世界位姿由 body 位姿和静态局部位姿推出，不逐步存。

## 事件字段

公共字段与 0001 第 9 节相同：`v`、`seq`、`step`、`t_sim`、`t_wall_ns`、`clock`、`paused`、`belt`、`kind`、`arm`、`plan_id`、`phase_id`、`frame_id`、`data`，另加 `prev`（上一行的 SHA-256，第一行为 64 个 0）。`kind` 只接受 0001 列出的 12 种。`kind="belt"` 且 `data.state` 为 run、stopping、stopped 时，更新后续事件的 `belt` 字段。

## 给渲染器（Blender）

- 坐标：右手系，Z 向上，米，四元数 wxyz，与 Blender 一致，不用换算。
- 视觉几何：`static.npz` 里的 `mesh_vert`、`mesh_face` 是 MuJoCo 编译后的网格，已放在网格自身坐标系；geom 世界位姿 = body 世界位姿 ∘ (`geom_pos`, `geom_quat`)，用 `Package.geom_world()`。不要直接摆放原始 OBJ，编译时 MuJoCo 会平移和旋转网格。
- 贴图：`manifest.model.textures` 把贴图名映射到 `assets/` 里的文件，`static.npz` 的 `geom_matid → mat_texid[:,1] → tex_name` 给出 geom 用哪张图。面单是薄盒 geom，可见面是局部 +z 面：图像列从左到右沿局部 +x，第 0 行在局部 +y 一侧。这条约定由测试只用包内数据核对过。
- 相机内参：`manifest.cameras.<名>.K`，方像素，主点在图像中心，`fy = (H/2)/tan(fovy/2)`。分辨率由 `Sim.meta()` 提供。
- 取样：第 k 帧取 `t = k/fps`，用 `Package.sample(t)`。物理步长不变。皮带纹理偏移用插值后的 `belt_travel`。
- 开始渲染前用 `reader.py --model-sha` 核对模型哈希。

## 能检测什么，不能检测什么

能检测：任一段、事件、模型、资产或静态文件的改动或缺失；段被删、多出未登记的段或资产；未关闭的包（崩溃或仍在记录）；步号缺口、时钟回拨、`t_sim ≠ step×dt`、`belt_travel` 与速度累加不符、四元数不归一、位姿或相机比 qpos 晚一步、连续批次里出现暂停、墙钟守卫超限（落后 0.25 s 持续 0.25 s 或瞬时 0.5 s）、检查点与行不符、对象数组。

不能检测：同一用户重写全部文件并重算全部哈希。哈希链只保证"事后能发现部分改动"，与 0001 第 9 节的说法一致。语义检查（步号、时间、皮带累加、无滞后、守卫）不依赖哈希，伪造者重算哈希后仍会被这些检查拦下，但伪造出自洽的物理轨迹则拦不住，只能靠 `replay.py` 用模型重算发现。未关闭的包里，最后一段未落盘的行和事件尾部的截断无法区分。
