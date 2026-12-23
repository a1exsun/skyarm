# SkyArm v1.0.0 发布说明

官方 ChatGPT Skydive 通过一页网页操作台，驱动 MuJoCo 中两台原装 AgileX NERO 机械臂，把传送带上的快递分进 B、Q、A 三条道。

## 包含什么

- **仿真工位**：双 NERO 七轴臂与原装夹爪，原厂模型不改动（agx_arm_sim `10eb262`，逐文件核 SHA-256）；进料传送带、末端光电眼、三条接收道；盒、管、扁平件、软袋四类快递，尺寸、朝向、面单位置与单号随机。
- **操作台**（[`runner/desk.py`](https://github.com/a1exsun/skyarm/blob/v1.0.0/runner/desk.py)）：Skydive 看到的唯一界面。俯视图点一点、两路腕部相机、跟随快递的特写和分拣规则；原子操作为选臂、点一点（悬停于表面上方 50 mm）、±X/Y/Z 点动（1–50 mm）、腕部旋转（±5°/15°/45°）、夹爪张开 / 闭合 / 回原位、传送带运行 / 停止、安全停。没有任何脚本替 Skydive 动臂。
- **独立判分**（[`evaluation/j02_landing.py`](https://github.com/a1exsun/skyarm/blob/v1.0.0/evaluation/j02_landing.py)）：另起进程，只读封存档案，按快递最终质心所在的道判分。
- **无人值守循环**（[`runner/autoloop.py`](https://github.com/a1exsun/skyarm/blob/v1.0.0/runner/autoloop.py)）：在第二台 Mac 上语音启动 Skydive、空闲时说“继续”、每批汇总判分；见到任何用量、限额或 credit 提示立即停掉 Skydive 与操作台并退出，从不点 Continue。
- **三维查看器**（[`sim/live_view.py`](https://github.com/a1exsun/skyarm/blob/v1.0.0/sim/live_view.py)，127.0.0.1:8782）：实时流与已封存件的回放，带播放控制。
- **门禁**（[`scripts/check.sh`](https://github.com/a1exsun/skyarm/blob/v1.0.0/scripts/check.sh)）：静态检查、策略检查、提交信息检查、负例；`full` 模式加各模块物理与渲染测试。

## 结果（如实）

来源：[`research/desk-iteration-2026-12-19-morning.md`](https://github.com/a1exsun/skyarm/blob/v1.0.0/research/desk-iteration-2026-12-19-morning.md)、[`research/desk-iteration-2026-12-19-day.md`](https://github.com/a1exsun/skyarm/blob/v1.0.0/research/desk-iteration-2026-12-19-day.md)。

| 范围 | A 码 | B 码 | Q 码 |
|---|---:|---:|---:|
| 最终页面与指令（8d3893e、6a95a6c，5030–5043） | 2/4 | 0/4 | 见下 |
| 第 5–8 批 | | | 8/11 |
| 修正页面前（第 1–5 批及中断的件） | A/B 合计 0/17 | | |

- 两件 A 码成功（5032、5036）都由两臂轮流沿 −y 把快递推过 Q 进 A。
- B 码 4 件全部被留在 Q 中央。离线用人会点的原子操作从头推 5035、5037、5038，全部判 B，无臂臂或臂与结构接触，所以物理上可行；Skydive 为何停在 Q 不可观测。
- 第 6 批 2 件 Q 码判错，源于当时的“同号重复进 Q”规则；该规则已删除，判分按表。

## 已知限制

- 面单只贴顶面（第一阶段简化）；没有侧视图。
- 软袋网格较粗（0.07 m 节点间距），外观有棱角。
- 旧件回放是按日志指令重新仿真，不是录像；与档案一致性只核过 5037、5038。
- 2026-12-19 08:30 起指令按屏幕顺序描述三条道（从上到下 B、Q、A），之后没有再跑 Skydive，B 码改善与否未知。
- 只在仿真中；样本量小。
- 原厂 NERO 模型不随仓库分发（网格再分发权限未核），需自行取固定提交；部分全量测试还依赖本机生成、未入库的文件。
- 只在 Apple Silicon macOS 上运行过；README 快速开始的五步（uv sync、取固定提交的 NERO 模型、操作台、三维查看器、静态门禁）已在全新克隆上跑通，`full` 门禁未在全新克隆上跑过。

## 删除

旧 UR5e 工位的分段批次入口（`runner/batch.py`、`runner/segment.py`）、它们的测试与两个只核对 `batch.py` 的门禁，以及 UR5e 端到端测试 `evaluation/test_integration.py`。Skydive 操作台不使用这些代码。旧 UR5e 面板工位（`cockpit/station.py` 等）仍在仓库中，有自己的单元测试。

## 门禁

`scripts/check.sh full`（静态检查、全部模块的物理测试、Blender 5.3.1 渲染测试）在发布提交上通过。部分全量测试读取本机生成、未入库的文件（`research/work/`、`sim/assets/cache/`、`sim/out/solver_matrix/`、`out/audit-g1/`、空的 `telemetry/out/`），全新克隆缺少这些文件时会报错或跳过；`scripts/check.sh static` 不需要它们。
