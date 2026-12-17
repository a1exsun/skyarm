# telemetry：轨迹记录、离线读包与一致性验证

按 [0001 第 9 节](../docs/architecture/0001-parcel-cell.md) 和 [验收表 A5、A6、B6、G 节](../docs/architecture/acceptance.md) 落地。供独立评分进程和 Blender 离线重渲染使用。本目录不做成片。测试与实测结果见 [REPORT.md](REPORT.md)。

## 文件

| 文件 | 作用 | 依赖 |
|---|---|---|
| `recorder.py` | 活仿真里的记录器，挂在 `Sim.add_step_callback` 上 | MuJoCo、numpy |
| `reader.py` | 离线读包、插值取样、一致性验证，命令行入口 | 只要 numpy |
| `replay.py` | 只用包内文件重载模型，从检查点逐位重放 | MuJoCo、numpy |
| `minisim.py` | 简化但真实的 MuJoCo 动态场景，接口与 `sim/runtime.py` 相同 | MuJoCo |
| `bench.py` | 样例包、开销与磁盘基准、整机联调与沙箱独立重放 | MuJoCo、Pillow |
| `test_telemetry.py` | 29 个测试 | MuJoCo、Pillow |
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

与物理开发约定的回调次序：控制器和 PLC 写 `ctrl` 与 `geom_surfacevel`，然后 `mj_step`，然后按注册顺序调用回调，回调返回后才进入下一步的控制器写入。记录器只读 `d`，位姿在私有 `MjData` 上由 `qpos` 和 mocap 重算，所以不会改变控制器读到的 `d.xpos`。目标目录非空时拒绝写入。写盘线程出错后，下一次 `on_step` 抛异常，批次不会在没有记录的情况下继续跑。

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
