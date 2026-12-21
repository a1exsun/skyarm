# Changelog

格式参照 [Keep a Changelog](https://keepachangelog.com/zh-CN/1.1.0/)，版本号遵循 [语义化版本](https://semver.org/lang/zh-CN/)。

## [1.0.0] - 2026-12-21

第一个公开版本。官方 ChatGPT Skydive 通过一页网页操作台驱动 MuJoCo 中两台原装 AgileX NERO 机械臂，把快递分进三条道。

### 包含

- **仿真工位**（`sim/`）：双 NERO 七轴臂与原装夹爪（agx_arm_sim `10eb262`，加载前逐文件核 SHA-256），进料传送带、末端光电眼、B/Q/A 三条接收道；盒、管、扁平件与软袋随机生成，顶面贴面单。
- **Skydive 操作台**（`runner/desk.py`）：俯视图点一点、两路腕部相机、跟随快递的特写、分拣规则；原子操作只有选臂、点一点、±X/Y/Z 点动、腕部旋转、夹爪、回原位、传送带和安全停。每件静止 60 s 或 15 分钟后封存。
- **独立判分**（`evaluation/j02_landing.py`）：按快递最终质心所在的道判分。
- **无人值守循环**（`runner/autoloop.py`、`runner/skyctl.swift`）：在第二台 Mac 上语音启动 Skydive、空闲时说“继续”、汇总判分，见到任何用量、限额或 credit 提示即停掉 Skydive 与操作台并退出。
- **三维查看器**（`sim/live_view.py`，127.0.0.1:8782）：实时流与回放（批次、件、播放、暂停、变速、拖动、±10 s、上一件 / 下一件）。旧件由 `runner/desk_replay.py` 按日志指令重新仿真，`runner/desk_play.py` 写出 `frames.npz`。
- **门禁**（`scripts/check.sh`）：ruff、biome、html-validate、shellcheck、shfmt、swift-format、策略检查、提交信息检查、负例，以及 `full` 模式下各模块的物理与渲染测试。
- 调研与迭代报告（`research/`），包括 2026-12-19 两轮操作台迭代的结果。

### 结果

最终页面上 A 码件 2/4 进 A，B 码件 0/4 进 B；第 5–8 批 Q 码件 8/11 进 Q。详见 [发布说明](docs/release-v1.0.0.md)。

### 本次收尾

- 修正门禁：`sim/live_view` 的按钮类型与格式、`runner/desk_play.py` 行长、`runner/desk.py` 与 `sim/live_view.py` 中被误判为写 MjData 的回放帧数组改名、`desk_play` 对 `runner/desk.py` 的依赖登记进策略检查。
- 文档去掉局域网地址与用户目录路径；`sim/pyproject.toml` 版本为 1.0.0。

### 删除

- 旧 UR5e 工位的分段批次入口 `runner/batch.py`、`runner/segment.py` 及其说明（`runner/README.md`、`runner/continuous.md`）和测试 `runner/test_batch.py`；UR5e 端到端测试 `evaluation/test_integration.py`；只核对 `batch.py` 源码的门禁 `scripts/test_batch_gate.py`、`scripts/test_sealed_gate.py`。Skydive 操作台不使用这些代码，它们的两项实测（交接复位被拒、漏气故障下基线操作员急停退出）确定性失败。

[1.0.0]: https://github.com/a1exsun/skyarm/releases/tag/v1.0.0
