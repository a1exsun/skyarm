<div align="center">

# SkyArm

**官方 ChatGPT Skydive 在 MuJoCo 里驱动两台原装松灵 NERO 机械臂，把传送带上的快递分进三条道。**

<sub>Official ChatGPT Skydive drives a MuJoCo simulation of two stock AgileX NERO arms that sort parcels into three lanes, through a one-screen web desk of atomic operations.</sub>

<br>

<img alt="version" src="https://img.shields.io/badge/version-1.0.0-2f6feb">
<img alt="python" src="https://img.shields.io/badge/python-3.12-3776ab?logo=python&logoColor=white">
<img alt="mujoco" src="https://img.shields.io/badge/MuJoCo-4.1.0-555">
<img alt="arms" src="https://img.shields.io/badge/arms-2%C3%97%20AgileX%20NERO-orange">
<img alt="platform" src="https://img.shields.io/badge/platform-macOS%20(Apple%20Silicon)-lightgrey?logo=apple">
<img alt="status" src="https://img.shields.io/badge/status-research%20prototype-yellow">
<a href="LICENSE"><img alt="license" src="https://img.shields.io/badge/license-MITNC--1.0-red"></a>

<br><br>

<table>
  <tr>
    <td width="50%" align="center"><img src="docs/images/desk.png" alt="Skydive 操作台"></td>
    <td width="50%" align="center"><img src="docs/images/replay-5032-end.png" alt="8782 回放结束帧"></td>
  </tr>
  <tr>
    <td align="center"><sub>操作台（本机启动的 seed 5032，第一帧）：俯视图点一点、两路腕部相机、快递特写、分拣规则和原子操作按钮</sub></td>
    <td align="center"><sub>8782 三维查看器回放 seed 5032 的结束帧（t = 348.9 s，期望 A，实到 A，93 条指令）</sub></td>
  </tr>
</table>

</div>

---

## 这是什么

SkyArm 是一个仿真分拣工位：一条进料传送带，末端是 B、Q、A 三条接收道，两侧各装一台**不改动的** AgileX NERO 七轴臂和原装夹爪（agx_arm_sim `10eb262`）。每件快递随机生成（盒、管、扁平件、软袋），顶面贴一张面单，单号按页面上的表决定进 A 或 B；空白、读不清、多个不同单号、未列单号都进 Q。

操作者是**官方 ChatGPT Skydive**，它只看得到一个网页操作台，只能点原子操作。工位里没有任何脚本替它动臂：

| 操作 | 说明 |
|---|---|
| 选臂 | 左臂 / 右臂 |
| 点一点 | 在俯视图上点一下，所选手臂移到该点表面上方 50 mm（蓝框左臂可达、橙框右臂可达） |
| ±X / ±Y / ±Z 点动 | 步长 1、5、20、50 mm |
| 腕部旋转 | ±5°、±15°、±45° |
| 夹爪 | 张开、闭合、回原位 |
| 传送带 | 运行、停止（末端光电眼挡住时拒绝运行） |
| 安全停 | 两臂停住，传送带停 |

每件在传送带空、两臂静止 60 s 后封存，或 15 分钟墙钟上限时封存，由 `evaluation/j02_landing.py` 按快递最终质心所在的道独立判分。

## 架构

```mermaid
flowchart LR
  subgraph M2["第二台 Mac（运行 Skydive）"]
    SD["ChatGPT Skydive"]
    AL["runner/autoloop.py<br/>语音启动 · 看护 · 汇总判分<br/>见用量/credit 提示即全停"]
    DK["runner/desk.py<br/>操作台 127.0.0.1:8790"]
    SIM["sim/nero_desk.py<br/>MuJoCo · 双 NERO · 传送带 · 三道"]
    LV["sim/live.py<br/>只读流 127.0.0.1:8781"]
    GR["evaluation/j02_landing.py<br/>按质心判道"]
    AL -- "Start Voice + say" --> SD
    SD -- "点击原子操作" --> DK
    DK --> SIM
    SIM --> LV
    DK -- "封存 report / history" --> GR
    GR -- "grade.json" --> AL
  end
  subgraph M1["本机"]
    T["ssh 隧道 :8781"]
    V["sim/live_view.py<br/>三维查看器 127.0.0.1:8782<br/>实时 + 回放"]
  end
  LV -. "JSON lines，只出不进" .-> T --> V
```

<details>
<summary><b>无人值守循环（第二台 Mac）</b></summary>

<br>

`runner/autoloop.py` 在第二台 Mac 上由 Orca 开的终端启动一次，之后自己跑（细节见 [runner/AUTOLOOP.md](runner/AUTOLOOP.md)）：

1. 每批先 `git merge --ff-only live`，脚本自身变了就重启自己；每批用新种子启动 `runner.desk`。
2. **语音启动**：合成按键进不了 Skydive（它有自己的键盘 tap），所以通过辅助功能按 Session ▸ Start Voice，再用 `say` 从扬声器播放固定指令。
3. **看护**：Skydive 停下等输入 20 s 没有新指令就说“继续”，否则 90 s；连续两次无效就重新播放完整指令。循环从不点任何按钮。
4. **判分汇总**：操作台退出后读每件的 `grade.json` 与 `history.json`，A/B 码件和 Q 码件分开计数，写 `batches.jsonl` 与 `summary.json`。
5. **硬停**：Skydive 只要出现任何暂停、限额、用量、配额或 credit 字样（含 “Using credits”），循环立即停掉 Skydive 和操作台并退出，不等待、不重启。

</details>

<details>
<summary><b>三维查看器 :8782（实时与回放）</b></summary>

<br>

`sim/live_view.py` 用同一份模型在本机重建场景，three.js 页面只读取状态流。底栏可在**实时**与**回放**之间切换：按批次和件选择已封存的件，播放、暂停、0.25×–8× 变速、拖动定位、±10 s、上一件 / 下一件。

<p align="center"><img src="docs/images/replay-5032-t95.png" width="80%" alt="回放 seed 5032 t=95 s"></p>
<p align="center"><sub>回放 seed 5032 的 t = 95.0 s：左臂刚闭合夹爪，快递在 Q 道上。右上角计分板来自实时流，不属于这件回放。</sub></p>

回放不是录像：封存档案只存接触，不存位姿，所以旧件由 `runner/desk_replay.py` 按种子和日志里的每条指令重新仿真（`runner/desk_play.py --frames` 写出 `frames.npz`）。5037 的重放落点与档案相差在 1 mm 内。

</details>

## 快速开始

> [!NOTE]
> 只在 Apple Silicon 的 macOS 上用过。NERO 原厂模型不随仓库分发（agx_arm_sim 的 README 声明 MIT，但没有独立 LICENSE，网格再分发权限未核），需要自己取到固定提交。以下五步已在全新克隆上逐一跑通（2026-12-23，Apple Silicon macOS）。端口被占时可换：`runner.desk --port N`、`sim.live_view N`；状态流端口 8781 被占时操作台照常运行，只是不出实时流。

```sh
# 1. 仿真环境（Python 3.12、MuJoCo 4.1.0）
(cd sim && uv sync)

# 2. 原厂 NERO 模型，固定到 10eb262；加载前逐文件核 SHA-256（research/nero.sha256）
git clone https://github.com/agilexrobotics/agx_arm_sim research/work/grip8e1/a
git -C research/work/grip8e1/a checkout 10eb262ca3456da124c9eac08410277eece9b319

# 3. 操作台：http://127.0.0.1:8790/ ，状态流 127.0.0.1:8781
sim/.venv/bin/python -m runner.desk --items 6 --seed 5000

# 4. 三维查看器：http://127.0.0.1:8782/
sim/.venv/bin/python -m sim.live_view

# 5. 门禁（只做静态检查；full 会跑全部物理与渲染测试）
scripts/check.sh static
```

全部服务只监听 `127.0.0.1`。

## 结果（如实）

数据来自 [research/desk-iteration-2026-12-19-morning.md](research/desk-iteration-2026-12-19-morning.md) 与 [research/desk-iteration-2026-12-19-day.md](research/desk-iteration-2026-12-19-day.md)。Skydive 无人值守，每批 6 件。第 1–5 批按旧规则判分（唯一承载的道），第 6–8 批按质心所在的道。

| 批 | 种子 | A/B 码正确 | Q 码正确 | 错道 | 未进道 | 指令数 |
|---:|---:|---:|---:|---:|---:|---:|
| 1 | 5000 | 0/4 | 0/2 | 3 | 3 | 261 |
| 2 | 5006 | 0/3 | 2/3 | 1 | 3 | 452 |
| 3 | 5012 | 0/1 | 0/0 | 0 | 1 | 187 |
| 4 | 5018 | 0/3 | 2/3 | 3 | 1 | 216 |
| 5 | 5024 | 0/1 | 4/5 | 1 | 1 | 416 |
| 6 | 5030 | 1/4 | 0/2 | 5 | 0 | 311 |
| 7 | 5036 | 1/3 | 3/3 | 2 | 0 | 224 |
| 8 | 5042 | 0/0 | 1/1 | 0 | 0 | 34 |

在最终页面与指令上（8d3893e、6a95a6c，5030–5043）：

| 指标 | 结果 |
|---|---|
| A 码件 | **2/4** 进 A（5032、5036，都是两臂轮流沿 −y 推过 Q） |
| B 码件 | **0/4** 进 B（全部留在 Q 中央） |
| 第 5–8 批 Q 码件 | 8/11 进 Q；第 6 批 2 件错误是当时的“同号重复进 Q”规则，该规则已删除 |
| 修正页面前的 A/B 码件 | 0/17 |

离线复核（[day 报告](research/desk-iteration-2026-12-19-day.md)）：Skydive 留在 Q 的三件 B 码件（5038 盒、5035 管、5037 扁平件），用人会点的原子操作从头推，全部判 B，无臂臂、臂与结构接触。物理上能做到，Skydive 停在 Q 的原因不可观测（skyctl 看不到它的推理文字）。

## 已知限制

- **面单只贴顶面**（第一阶段简化）。桌面相机都朝下看，任意面找标签仍是目标，`seeded(seed, all_faces=True)` 可恢复六面随机。
- **没有侧视图**，看不到侧面或底面的面单。
- **软袋**用 0.07 m 节点间距的粗网格（为速度），看起来有棱角；仍按质心判分。
- **旧件回放是重新仿真**，不是录像；与档案的一致性只核过 5037、5038 两件。
- B 码件 0/4，原因未定。08:30 起指令按屏幕顺序改写为“从上到下是 B、Q、A”，此后**没有再跑 Skydive**（循环因 “Using credits” 提示停止）。
- 只在仿真里，没有接真机；样本量小（8 批，4 件 A 码、4 件 B 码在最终页面上）。
- 部分全量测试依赖本机未入库的原厂资产和生成物（`research/work/`、`sim/assets/cache/`、`sim/out/`）。

## 仓库结构

| 目录 | 内容 |
|---|---|
| `sim/` | MuJoCo 场景：双 NERO 装配、传送带、三道、快递与面单生成、实时流与三维查看器 |
| `runner/` | Skydive 操作台、无人值守循环、回放、`skyctl.swift`（读写 Skydive 菜单） |
| `evaluation/` | 独立判分（`j02_landing.py` 等） |
| `perception/` | 面单读取与相机工具（顶视读码等） |
| `cockpit/` | 早期 J01/J02 面板、网关与能力探针 |
| `telemetry/`、`render/`、`validation/` | 轨迹记录、离线渲染、物理验证 |
| `research/` | 调研与每轮迭代报告（结果出处） |
| `results/`、`RESULTS.md` | 早期本机视觉模型分拣演示的结果（已删除的旧代码） |
| `scripts/` | 门禁 `check.sh`、策略检查、启动代理 |
| `docs/` | 架构、门禁说明（[docs/checks.md](docs/checks.md)）、发布说明、截图 |

## 安全规则

- 机械臂**只执行 Skydive 在操作台上下达的指令**；没有脚本演示，没有自动补救动作。
- 原厂模型不可改：关节、惯量、力限、排碰、夹爪耦合都按 SHA-256 固定核对。
- 所有服务只监听 `127.0.0.1`；状态流只出不进，客户端无法操纵运行。
- 看到任何用量、限额或 credit 提示，循环立即全停，从不点 Continue。
- 判分在独立进程里只读封存档案；期望道只在件结束后才写入流。

## 许可证

[MIT + NO CLAUDE License（MITNC-1.0）](LICENSE)，SPDX 标识 `LicenseRef-MITNC-1.0`，版权 © 2026 a1exsun。在 MIT 条款之外，另把 Anthropic, PBC 及其关联方、员工与自动化系统排除在授权之外；原文见 [the-shop/mitnc](https://github.com/the-shop/mitnc)。NERO 原厂模型等第三方文件不随仓库分发，仍按各自许可证。

<details>
<summary><b>English summary</b></summary>

<br>

SkyArm is a MuJoCo sorting cell: one feed belt ending in three lanes (B, Q, A) and two unmodified AgileX NERO arms with stock grippers. Official ChatGPT Skydive operates it through a single web page with atomic controls only (arm select, click-to-hover, ±X/Y/Z jogs, wrist rotation, gripper, home, belt, stop); no script moves an arm. An unattended loop on a second Mac starts Skydive by voice, nudges it when it idles, summarises independent grades, and halts everything on any usage or credit notice. A local three.js viewer on 127.0.0.1:8782 shows the live run and replays sealed items. On the final page Skydive routed A-coded parcels 2/4 and B-coded 0/4; offline, the same atomic commands push all three missed B parcels into B. Labels are top-face only in this stage, there are no side views, and replays of old items are re-simulated.

</details>

<div align="center"><sub>v1.0.0 · <a href="CHANGELOG.md">CHANGELOG</a> · <a href="LICENSE">LICENSE</a> · <a href="docs/release-v1.0.0.md">发布说明</a></sub></div>
