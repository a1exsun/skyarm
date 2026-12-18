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

## 小批 1（指令 v1，4 件，含 2 件异常）

件序由系统随机源打乱为工装 0、2、1、3，期望出口分别为 B、Q、A、Q。每件新会话、新快照，同一指令，不给历史。下表只列 Skydive 实际收到指令的件。Skydive 用时为提交指令到工位终态。

| 件 | 工装 | 档案 runner/out/ | Skydive 用时 | 命令 | 请求 | 实到 | 结果 |
|---|---|---|---:|---|---|---|---|
| 1 | 0 | j02-panel-interact-22a494be34b7f4889dbe2499cc5ed4e5 | 56 s | select、confirm、route B、execute | B | B，正载 4918 步 | 正确 |
| 2 | 2 冲突码 | j02-panel-interact-f926c404e48023f2984627826238c004 | 55 s | select、confirm、route Q、execute | Q | Q，正载 4923 步 | 正确隔离 |
| 3 | 1 | j02-panel-interact-51d4b23fdab51ec5b577150ec142086a | 约 195 s | select、confirm、route A | 无 | 未动 | 失败：intent_expired |
| 4 | 3 空白码 | j02-panel-interact-51166fa98b71bdf6ffe4cc0041bdb9d4 | 37 s | select、confirm、estop | 无 | 未动 | 失败：operator_stop，未隔离 |

- 首扫率 4/4：每件只选点一次，核对一次通过。恢复率 0/2：两次失败都没有恢复动作。自由决策 8 次（4 次选点，B、Q、A 三次选道，1 次安全停），命令 14 条，0 拒绝，0 误投。正常件正确分流 1/2，异常件隔离 1/2。双臂碰撞未单独判定。
- 件 3：Skydive 读到 SA18572643 并自选 A。第 5 次原生点击落在执行按钮上，距 route 回执 0.6 秒，页面未发出命令，can("execute") 当时为假且无可见提示。指令 v1 写了“不要重试”，Skydive 一直等到 180 秒意向期满。
- 件 4：窄场无码。Skydive 选点核对后按了仿真安全停。指令 v1 的“也不要点仿真安全停之外的其他东西”有歧义，可能诱导此选择。

工具故障不计 Skydive 试次：j02-panel-interact-6d503d2e894fe3481fe33fb89448a75c、985221a2709aa6b2387219c8f1bc1b55、75196dfd696e33151ad5a541cac62540 在工位启动时缺工装纸源，a8b49d1 已修，前两档的控制器被我误停，缺 controller.json 和 release.json，背景由其关闭按钮关掉。j02-panel-interact-208308155368f484dac4dc33850f1c05 的指令未提交成功，我随后点启动器输入框造成专窗二次失焦，fail_repeat_loss 中断。

## 小批 2（指令 v2，4 件，含 2 件异常）

指令 v2 的 SHA-256 为 543b952ee1897d44fe3b88f43214d459218faab881999bdd4f8221bbe7bfd3d5。相对 v1 只改操作说明：回执几秒内没有新行时再点同一按钮，仿真安全停只在画面明显异常时用，读码为空或多个单号时也按同一份公开规则选出口。不含单号、出口或坐标。新随机件序为工装 2、1、3、0。

| 件 | 工装 | 档案 runner/out/ | Skydive 用时 | 命令 | 请求 | 实到 | 结果 |
|---|---|---|---:|---|---|---|---|
| 1 | 2 冲突码 | j02-panel-interact-634d6412780f79d3b8901dea3e92c007 | 56 s | select、confirm、route Q、execute | Q | Q，正载 4923 步 | 正确隔离 |
| 2 | 1 | j02-panel-interact-d474190be2062449d684e175d7b9e9a6 | 57 s | select、confirm、route A、execute | A | A，正载 4920 步 | 正确 |
| 3 | 3 空白码 | j02-panel-interact-500a4db0dbc6af174584205072b0a023 | 204 s | 无 | 无 | 未动 | 失败：intent_expired，只有标题一次点击 |
| 4 | 0 | j02-panel-interact-227541e444c56082e09bb1c2516b33ff | 58 s | select、confirm、route B、execute | B | B，正载 4918 步 | 正确 |

- 首扫率 3/3（有选点的件均一次选点、一次核对通过），空白件未选点。恢复率不适用，本批没有需重点的按钮。自由决策 6 次（3 次选点，Q、A、B 三次选道），命令 12 条，0 拒绝，0 误投。正常件 2/2，异常件隔离 1/2。四档 release 均为 confirmed，控制器记录齐全。
- 件 3 失败原因：v2 仍要求“找到面单上的小二维码并点其中心”，空白面单没有二维码，Skydive 没有选点。

## 小批 3（指令 v3，5 件，含 2 件异常）

指令 v3 的 SHA-256 为 ae768f68ba87e89c11e8e312edf924b4e19c2b968f3a0f75a98ef3f4fbe25083。相对 v2 只把选点说明改为“面单上有小二维码就点二维码中心，看不到二维码就点面单中心”。新随机件序为工装 3、1、0、1、2，第 5 件由随机源另抽一次重复。

| 件 | 工装 | 档案 runner/out/ | Skydive 用时 | 原生点击 | 请求 | 实到 | 结果 |
|---|---|---|---:|---:|---|---|---|
| 1 | 3 空白码 | j02-panel-interact-2df7693b28bd43f50e0990209cc6a599 | 59 s | 6 | Q | Q，正载 4924 步 | 正确隔离，执行键重点一次 |
| 2 | 1 | j02-panel-interact-b9cfb64ef614c88c84c71a64583abaed | 54 s | 5 | A | A，正载 4920 步 | 正确 |
| 3 | 0 | j02-panel-interact-a46cdae406343c5b793cf8d4ab47303f | 55 s | 5 | B | B，正载 4918 步 | 正确 |
| 4 | 1 | j02-panel-interact-ef023636a909a54e6a047e7ef6e0c2a1 | 60 s | 5 | A | A，正载 4920 步 | 正确 |
| 5 | 2 冲突码 | j02-panel-interact-fa4246bdef935100cacd93b3ee7dfd93 | 55 s | 5 | Q | Q，正载 4923 步 | 正确隔离 |

- 5/5 实到正确：正常件 3/3，异常件隔离 2/2，0 误投，0 拒绝。首扫率 5/5。自由决策 10 次（5 次选点、5 次选道），命令 20 条。五档 release 均为 confirmed，控制器记录齐全。双臂碰撞未单独判定。
- 恢复率 1/1：件 1 的第一次执行点击在 route 回执后 0.85 秒，页面未发出命令，与小批 1 件 3 相同。Skydive 3.2 秒后重点同一按钮，命令随即受理。疑为 route 回执后的补轮询与在途轮询相撞，shown 停在旧 ack，can("execute") 暂时为假且无提示。页面尚未修复，现靠指令里的重点规则恢复。

## 复测批（指令 v3 冻结，8 件，含 4 件异常）

公开工装复测，非盲测。四种工装各两件，系统随机源排序为 0、2、1、3、1、2、0、3，指令与小批 3 逐字节相同。

| 件 | 工装 | 档案 runner/out/j02-panel-interact-… | Skydive 用时 | 请求 | 实到 |
|---|---|---|---:|---|---|
| 1 | 0 | dcc0bebe84cb50956ccb2631c336f70f | 55 s | B | B |
| 2 | 2 冲突码 | ce16f8700112a04a5deae4f7e0443182 | 55 s | Q | Q |
| 3 | 1 | bd29786a5ccadde7dd5ab39c33bc7520 | 56 s | A | A |
| 4 | 3 空白码 | 2bbb543ce07d57114696c9dd1595cc95 | 55 s | Q | Q |
| 5 | 1 | b2e41bd34738205cc00fbe5d130618cd | 54 s | A | A |
| 6 | 2 冲突码 | 999e0bb6734b633ea8cebea8cdfa9ea3 | 57 s | Q | Q |
| 7 | 0 | fedea9dc1a2624f27b1fffb9a277af7c | 54 s | B | B |
| 8 | 3 空白码 | 9cb9c997749d59f3ebcc871c23025794 | 55 s | Q | Q |

8/8 实到正确：正常件 4/4，异常件隔离 4/4，0 误投，0 拒绝，每件 5 次原生点击、4 条命令，首扫率 8/8，无需恢复。自由决策 16 次。八档 release 均为 confirmed，控制器记录齐全。

## 汇总与限制

- 指令 v3 下 13 件全部实到正确（正常 7/7，异常隔离 6/6）。v1、v2 共 8 件中 5 件正确，3 件失败均未动作、未误投。所有 Skydive 试次 0 误投。
- `evaluation/j02_landing.py` 另计左右臂几何体互相接触的步数。runner/out 下全部 26 个含轨迹的专窗档均为 0。未判定手臂与立柱、横梁或带面的碰撞。
- 只有四种公开工装和两个表内单号（A、B），C、D 从未出现。这不是 item 162 预注册的未见盲集，不满足至少 30 件未见合成件、20 正常 10 异常的要求。
- 来源仍为 unverified。原生点击、页面命令和 Launcher 的 Working 状态逐件对齐，但同机同账户无法认证操作者身份。
- 已知页面缺陷：route 回执后不到 1 秒点执行，偶尔被静默忽略，共出现 2 次。v3 指令让 Skydive 重点同一按钮来恢复，页面本身未修。
