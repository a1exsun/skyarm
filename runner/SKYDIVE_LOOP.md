# 本机 Skydive 决策、本地执行

沿用 PyRUA-Lean、Armature、Embodive 和 SkyRUA 的分工：外部操作者看画面并作决定，本地只执行、记录和独立判分。本仓库已有的 J02 层 104 专窗入口就是这种分工，不再另造操作台。

| 开源做法 | 本仓库对应 |
|---|---|
| Embodive submit 绑定请求与画面，过期即拒 | cockpit/j02_gateway.py 按会话、帧号、版本和前次回执逐条核对 select、confirm、route、execute |
| Armature 计划与放置检查分开 | sim/nero_operator.py 只执行所选点和出口，复拍核对读数未变；落道由独立审计按载荷判定 |
| PyRUA/SkyRUA 本地只执行 | 页面无默认点、无默认出口；工位不查路由表，只拒绝无法读码或冲突码却未选 Q 的请求 |

找标、选扫码点、读码和选道全部由 Skydive 在专窗上完成。本地拒绝不替它改选，拒绝后安全停机。

sim/mix_trial.py 是混流物理对照，出口由 mix_flow.decode 本地决定，报告标 decider=local-script，不作为操作者或 Skydive 试次，也不接入专窗。

## 运行

入口 `runner/j02_panel.py --interact`，由独立控制器用匿名管道启动并调用 `j02_supervisor.wait_evidence`。证据为 runner/out/j02-panel-interact-*/ 下的预登记、登记、绑定、原生点击审计 native.json、工位 events.json 与 receipts.json、controller.json。来源始终 unverified，不计盲测。

固定指令原文不含单号、出口或坐标，UTF-8 SHA-256 为 14209cf3d24be2204d8431ac647bf90be61c273d0cca51f34dd0d089d9ab8739，每件相同。独立判分 `sim/.venv/bin/python -I evaluation/j02_landing.py 运行目录 期望出口` 只读封存轨迹：末 500 步唯一正载的接收带且无夹爪接触才算实到，与请求道分开列出。期望出口由打印原图独立解码后查表得到，工装 0 为 SA28371564 即 B，1 为 SA18572643 即 A，2 为两码冲突即 Q，3 为空白即 Q。

## 2026-12-18 记录

| 件 | 工装 | 档案 runner/out/ | Skydive 交接至执行 | 原生点击 | 命令 | 请求 | 实到 | 结果 |
|---|---|---|---:|---:|---|---|---|---|
| 单件 | 0 | j02-panel-interact-11e765567fe441b982863cfedecfa740 | 6.17 s | 5 | select、confirm、route、execute | B | B，正载 4918 步，末段 1.766 N | 正确 |
| 未计 | 0 | j02-panel-interact-802895d8e3309404e4c61949e677c974 | — | 0 | — | — | — | 启动器已自行关闭，未下达指令，no_selection，归为工具故障，不计 Skydive 试次 |
