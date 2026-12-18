# 工程检查

`scripts/check.sh` 是门禁，不需要 git hook，不改全局配置，也不执行 `research/clones` 下的任何代码。工具都钉版本；工具缓存、MVP 虚拟环境和临时文件只放在项目根目录内（默认 `.cache/`，被 git 忽略）。它要 bash。

旧吸盘、托叉和旧机械臂的既有报告只保留为历史证据。独立包裹与进料实验只评估实验场景，不计作新机械臂或机械夹爪的验收。当前选用松灵 NERO 官方仿真和原装机械双指夹爪，沿用整面平带。

两个入口分开：

- **`static`（默认）**：`py web sh swift text boundaries policy html research commits negatives`。只跑 linter 和纯单测，不启动仿真、回放、Blender、`demo.py` 或服务。
- **`full`（全量复验入口）**：在 static 之后加 `mvp`（`demo.py` 回归）、`tests` 和 `render`。全量复验含耗时的物理和渲染测试，要低优先级单独跑，不要和各模块作者的长测并发。`tests` 跑 sim、perception、telemetry、cockpit、evaluation、runner、validation 各自的测试，设 `SKYARM_RUN_SIM=1` 和 `SKYARM_SIM_TESTS=1`，所以需要仿真的测试也会真跑。此外 `tests` 单独在隔离 Python 中分别发现 `render/test_feed.py` 和 `render/test_nero_raw.py` 的合成用例，不设置仿真开关。独立的 `render` 分区用 `BLENDER` 跑 `render/test_render.py`。
- **缺运行环境不能算过**：没有 `sim/.venv`、没有 `BLENDER`、仍有 skipped 的测试，或本平台没有 `trace.json` 基线，都列为 `UNTESTED`，门禁以“incomplete”结束，退出码 3。

```sh
scripts/check.sh                 # = static，工作区：已提交内容加上别人尚未提交的文件
scripts/check.sh --rev HEAD      # 已提交快照：导出到 .cache/snapshot/<sha> 后单独检查
scripts/check.sh py policy       # 只跑指定分区
BLENDER=/Applications/Blender.app/Contents/MacOS/Blender nice -n 19 scripts/check.sh full   # 全量复验，含物理和渲染测试
```

每个分区独立运行并单独报告，最后汇总失败的分区。

| 分区 | 内容 |
|---|---|
| `py` | Ruff 0.17.7 lint 和格式；覆盖校验：每个第一方 `.py` 都必须真的被 Ruff 检查，只排除 `research/clones` 和 `research/work` |
| `web` | Biome 2.6.11 对 JS/CSS/HTML（含内联脚本和样式）的格式与 lint，html-validate 11.29.0 校验 HTML。文件按 git 模式列出，所以 `cockpit/` 等任意深度的新网页都在内，只有 `results/` 例外。出现没有门禁的语言（TS、Vue、Svelte、Sass、Less 等）即失败 |
| `swift` | 限 `cockpit/window.swift` 及 `cockpit/native/` 的 Audit、Host、Checks、Offscreen、Backdrop 五份 Swift 源文件，分别核对旧入口、主程序、纯测、OFFSCREEN 及独立背景的两种编译配置，用本机 Xcode 的 `xcrun swift-format lint --strict` 和 `swiftc -warnings-as-errors -typecheck`。不运行 Swift 程序，类型和格式各有一个反例 |
| `boundaries` | 检查窗口助手、runner 跨段管道与独立证据路径，运行内存变异反例，见下文 |
| `sh` | ShellCheck 0.12.0 和 shfmt 3.15（两格缩进） |
| `text` | 根目录 `.gitattributes` 为 `* -text`：不做换行转换，`core.autocrlf` 改写不了哈希证据。每个文本文件必须是 LF，出现 CR 即失败 |
| `policy` | `scripts/policy_lint.py`，见下文；先跑它的反例单测 |
| `html` | `results/` 下历史证据按 `scripts/evidence.sha256` 校验，不得覆盖；`results/index.html` 的完整性和它与 `results/metrics.json` 的一致性 |
| `mvp` | 在两个临时 Python 3.12 环境串行执行相同 MVP 单测，只切换 zxing-cpp 2.3.0 和 3.2.2，保留根锁和 sim 环境。每版 `demo.py` 运行两次，字节一致，`trace.json` 等于 README 记录的哈希；生成页和 `benchmark.replay` 页过完整性检查和 html-validate |
| `research` | 克隆清单检查器的单测；克隆存在时只用 git 读取元数据 |
| `commits` | commitlint（Conventional Commits），默认从 MVP 末端 `55b6d55` 之后开始；四条信息超长的提交按完整 SHA 豁免，见下文；推送前由 `scripts/pre-push.sh` 检查待推送提交 |
| `negatives` | 每个外部工具都必须拒绝一个已知坏样本，CRLF 检查也一样 |
| `render` | Blender 后台运行合成包验包、篡改反例、插值与投影测试，不渲染画面。测试未运行或跳过时记 UNTESTED |
| `tests`（仅 full） | 各模块自己的单测。scripts/check_discovery.py 静态核对台架、连续评分、流式验证与封存等关键方法，运行后逐项比对测试源码与详细日志，缺项或跳过均失败。 |

`scripts/check_html.py` 只用于旧版回放：`results/index.html`，以及 `demo.py` 和 `benchmark.replay` 的生成页。它不会套用到 `cockpit/` 等新网页上，新网页只走 `web` 分区。它只读：页面只能有一个内联脚本，不能留模板占位符，不能引用网络，每步三视图都要解析成完整 PNG（逐块 CRC 和 IEND），嵌入数据要等于给定 trace 或与归档指标一致。

## NERO 装配与观测隔离

`static` 逐文件查角色、导入、受限写入、源码摘要、预登记和关键测试名。它不导入工位或调用摄像头。改动锁定文件时先复审差异，再更新 `scripts/check_boundaries.py`，不得自动重签。旧报告按当次来源核对，当前源码摘要不能代替样包的来源摘要。

- 原厂提交 `10eb262`。快照核 `research/nero.sha256`，本机另用 `nice -n 19 python3 -IB scripts/check_stock.py --assets` 核对 13 项原件和 `nero_arm.xml` 的网格引用。未带原件的快照无法证明本机资产完整。装配只做路径核验、左右前缀、基座外参和外部场景，继承原厂积分器、摩擦锥和阻抗比。关节、惯量、力限、排碰和爪耦合不可改。独立审计另比编译值与实际接触参数。
- `sim/nero.py` 的重力计算和 `nero_press.py` 的规划各用私有单臂副本。测试仅在独立数据摆静态姿态。动态提箱在创建工位前生成整段原厂控制指令，不能从记录段回馈物位或接触。已知规格试位不证明随机件闭环成功。按[指端预登记](../validation/nero/PRESS.md)分开报告四指、双腕、卸压和仅撤爪对照，保留失败与缺测。
- `feed_cell.py` 只能引用被动双层袋生成函数。`feed_sense.py` 每 10 ms 读取对向距离。161 列停带与 231 列减速分开核验，后一种还需公开停位和速度回执。停带、轮廓吻合均不能证明单件身份、持续支撑或允许起抓。
- 单帧定位只收原生 RGB、深度和焦距。点选另收像素坐标与同步光幕回执。采集、预测、独立评分分进程，封存物位不得回流。离线操作台仅供复看，未实现的技能禁用。`evaluation/click_audit.py` 只比较内存中的合成事件或七份前台归档字节，操作者始终未证实。
- `runner/nero_station.py` 仅作本机脚本开发。一个待执行命令，急停单列。执行前重拍同点并复核光幕连续性，每步检查心跳、急停和单调时钟。记录源码变化和首末控制时刻，禁止从封存状态规划。专用视图仅允许指定回环端口，局部点击不认证身份。离屏测试只取本视图快照，静检不执行视图。
- `AdaptiveGate` 只按公开光幕调整带速。原 lost 和 timeout 保留。提离后重新观测须显式请求、连续 16 帧稳定和同刻视觉核对，仅返回 review。单爪规划仅用公开位姿与空臂运动学，出口加宽基座只核静态几何。双层袋步长与线程对照独立归档，禁止替换基线。
- 顶扫和底扫分开记录，预测只收原生整帧 RGB。底扫从固定初态重积分，只写原控制并核对状态与力。私有轨迹、贴图归属和评分不得回流预测。单帧读码不能证明归件。
- `9ebe9e0` 的一倍速脚本归档对应 17 份源码。测试从工位和客户端出发沿已登记导入检查归档覆盖，另含页面、样式和脚本。源文件变化、跳步、丢心跳或过期复拍均不能计为通过。该次记录含 `a0fba2f` 的诊断页，末次复看保留 lost、未认证和不计分。
- [专窗记录](../cockpit/native/README.md)中原页面停在 RGB 位图解码，未请求深度。另版 `cea3479` 保留默认 PNG，页面按同源同帧请求 1280×800 彩色和深度预览，分别核对 3,072,000 与 1,024,000 字节。任一失败即清空画布、禁用选点。合成双图与状态检查不验证动作或身份。
- [底扫校正](../perception/UNDER_RECTIFY.md)固定五张整帧，独立核对亮度、投影、原像素索引与无效边界。保留原读数。横筒 d01、侧栏 d02 分别核对相同初态下的光幕与支撑，侧栏仅追加两块固定几何体。多层测距不得过滤遮挡或取得物件编号。跨带 t01 只预定原生控制与接收带表面速度，静态几何检查不证明交接或承重成功。
- [无人输入联测](../cockpit/native/OBSERVE.md) 单列固定版本 `1ff90dc`。核对归档报告 SHA-256 `ac0438e391bd59156ae52c49f35f828d9a42c668e33c83326099059875d92e3d`、34 项启动输入、9 项输出、17 份源码和同帧双图。末次心跳后约 2.001 秒工位锁停，记录 `signal_lost`，未达到预期的 `no_selection`。未向工位发送命令，旧画面不能证明仍可操作。以上为本机归档核对，静态检查不读取未入库的运行数据。
- `ee0894f` 的视口和点击序号仅供专窗局部左键诊断。按下和抬起必须配对且视口不变。原生与页面会话各自登记，任何对齐结果都不得提高身份等级、刷新心跳或恢复权限。
- 五路接收架的唯一例外在 `sim/nero_index.py`。只准在原厂装配完成后增加一根 `rack_y` 外部滑轴的限力伺服，目标行程 ±1.20 m，力限 ±600 N。检查独立被动装配的臂爪参数、传动目标和回零条件。换路前必须空架，光幕异常或未锁定时拒绝。原厂装配与其他试验的驱动限制保持不变。
- `runner/nero_supervisor.py` 的 `--check` 仅读取并核对来源清单。门禁不执行 `--run`。专窗与页面通过预登记摘要配对，监督和对照均保持来源未证实。实际输出、回放记录和合成反例分列，保留丢失心跳、半次点击、接管与超时。
- 前台入口 `runner/nero_foreground.py --check` 仅读取来源并核对独立背景程序。运行协议要求专用管道，背景就绪后由外部发出带令牌的 `enable`。关停须另用新令牌确认 `stopped`，断线不代替确认。会话摘要仅供对照，操作者仍未证实。
- 首次前台尝试保留快照 `7514086`。归档 41 项输入摘要 `24d5c6489fdf175d1cf93edd9089d283fd070b3ee18facab5d3d127a2696026b`。背景在 15 秒内未就绪，工位与专窗均未启动。结果为 `background`，事件和证据为空。退场记录为 `release_error`。原版就绪前未读停止管道，未就绪的原因尚未证实。原始 result.json 与 release.json 的 SHA-256 分别为 `d33c8d1e679a560f35157a5f8612bb7ab4e68f3f6177bfcf5b0f021a8fc7691a` 和 `cfea1458b109b6cc55136cbd1b12a833f6b13528d7837f4678fd7a5b6666e1eb`。
- `validation/nero.py` 只读归档。五包重积分从原厂初态逐行写控制，禁止从记录恢复中间状态。`render/nero_raw.py` 对补测及 t01 大箱封存包做离线运动学和网格检查，分批镜头沿用记录步号、接触力与带程，Blender 仅写独占输出目录。重建一致、重积分一致都不能证明抓取通过。详见[机械双爪草案](architecture/0002-mechanical-grippers.md)。

- `cccddfd` 的独立背景在就绪前已监听停止管道。新版 41 项输入摘要为 `9459b10a37b25921d686cabd723a4183ceb56a67678c9bc15d30bf489b13b0ba`。外部确认、写入管道和子进程退出分别记录，超时升级仍算退场失败。静检及替身测试无法证明实际前台就绪。
- 第二次前台归档 `foreground-dfe81b096f491c5d4e85506a5bb853b0` 的 41 项输入与 `cccddfd`、`58d2fb9` 一致。背景请求激活一次，记录到可见，但三次采样均未激活或成为键窗。启动后 15.041 秒超时，未启工位和专窗。原因未证实。外部确认后依次写入管道、读到停止指令、退出并回收，耗时 13.20 毫秒，退出码为 0。操作者未证实，不计分。
  - `background.stderr` 和 `background.json` 的 SHA-256 分别为 `d21ed09da08fe86a9c65e50d15dbc6a499111b42a1f650a6c646da93574dcf22` 和 `72173d60aa2902df7a6dd3c9050265d23103057dd160e0c583da99ca1145937b`。
  - `result.json` 和 `release.json` 的 SHA-256 分别为 `2a53181cf9e018f15292fdb26b81a752c46baeba90cd341c133c1d7b1be9c126` 和 `50233ac0b1da3eb428e487920bcb5c4f77f0ec7347cc247b6bc6cced4f9a7e8e`。
- `1a4f4b0` 的普通版 38 项摘要为 `cdf1409c14031ede286b4ceb19088ffd2457db06e439c69b8efeddbb988f8938`，显式前台版 41 项摘要为 `7b6e6a1a10e9b9b1e960f3722f61c233dad77548263f4ac2d002bb62f7ad8fe0`。仅在已授权的空闲会话，由操作者按准备后允许一次正常激活，背景只能向本次启动且路径匹配的 Host-v3 让焦一次。专窗须激活、可见并成为键窗才加载。失焦或接管锁停。静检只做类型和摘要检查，不证明实机获焦。
- `19187cf` 对应的 V3 现场包 `runner/out/foreground-6941928774105157240751baa4330569` 逐项符合上述 41 项摘要。按 `CLOCK_UPTIME_RAW` 纳秒，监督器通知 HOST 为 467699434737416，原生背景写出 inactive 为 467699764986833（晚 330.249417 毫秒），监督器记录失焦为 467699815217291（再晚 50.230458 毫秒）。这些是通知和记录时刻，无法确定系统失焦的精确时刻或原因。Host 标准错误有 prepared，监督记录未到准备确认、让焦或注册。工位停在第 0 步，原生输入为空，结果为 `background_inactive`，工位与 Host 退出码分别为 1 和 13，未计分。
- 同包外部确认 467745994983333，管道刷新 467745995062250，背景读到 stopped 为 467745995248583，467745995361750 报退出码 0，监督器在 467746010786625 完成回收，467746010820750 确认退场。背景正常退出，前台试验失败。
- J02 双镜头按同刻相邻拍号复核，拒绝跨帧、错点或换道。新增纸面不参与碰撞，仅方件三列旋转长度按外包络单列复核。独立评分核对原始帧和纸面角点。后发公开表不回算 J02。K01 限空架与 C 道单件，光线包含全部几何。
- J01 单件集成仅按同点两次公开复核生成轨迹。独立五带页面只用模拟 DOM、回执和图像做测试。排队不代表执行，核实的实际接收带与请求不符时必须标明错道。静检不连接工位。
- 双层袋短段只登记原 press 程序的前 250 步，静检不执行采集。邻面更近不能消除原指定面残差。

## 窗口和取证边界

`scripts/check_boundaries.py` 固定已审阅的 Swift 文件 SHA-256。改动后先逐行复核，再更新摘要。窗口助手只接收本地端口和可选的 `--segments`，使用全新 Chrome 实例和私有 UUID 目录，关闭同步、扩展及后台模式。启动地址和代理例外仅指向该端口的 127.0.0.1，不开调试端口。管道 EOF 后请求退出，4 秒后仅强退该实例，8 秒后若实例仍在运行则报错退出。清理时用 lstat 核对本次目录的类型、设备和 inode，最多尝试删除 8 次。清理失败会报告残留目录。参数检查不能证明操作系统级封网或实际窗口行为。

runner 复用一条空管道。非脚本运行只给第 i 段预留 `RUN/evidence/NN.json`，不得用工位事件、操作回执或评分结果写入。检查器按 AST 核对调用和路径，脚本拼接、别名和运行时数据流仍需独立复审。

只读取证命令 `evaluation/capture.py` 和合成测试 `evaluation/test_capture.py` 按精确路径登记为 audit。采集命令不得导入项目代码，只有合成测试可以导入它。两份源码也固定 SHA-256，改动须复核再更新。`boundaries` 将经核对的源码复制到临时目录，在禁止子进程和套接字的 Python 审计钩子下运行模拟输入。完整入口在发现测试前再检查一次源码，防止先前分区失败后继续执行未审阅的采集逻辑。

- 已审阅的命令只调用本机 Orca 的 `computer get-app-state`。操作台指定 PID 和窗口 ID。Launcher 首次指定 PID，先以不带图像的应用标识、标题、角色及辅助功能文本核对内容，取得窗口 ID 后要求后续元数据一致。指令摘要匹配后仅容许一组 0 至 1 的滚动条、同值指示器和四个固定顺序按钮。封存答复仅接受承诺过的短码，输入框本身不算确认。真实窗口在预检和采图之间仍可能变化，模拟测试不能验证系统实际返回的像素范围。
- 图片仅接收内联 JPEG 或本机 Orca 临时目录内通过所有者、时效、大小、文件类型与链接检查的单窗文件。输出只在 `evaluation/out` 或 `runner/out` 新建，拒绝覆盖、符号链接和越界路径。采集记录不是系统级来源证明，不能用工位日志补齐。
- `boundaries` 运行 `scripts/test_provenance.py`，用临时合成日志核对连续、单批与旧分段报告。即使 `evidence` 返回 0，`window_consistent` 也只表示窗口诊断匹配。Skydive 来源不能通过评分或汇总。旧 `app_consistent` 报告不可沿用，脚本与人工须按实际来源重新评分。无效批保留分母和风险计数，成功数归零。

## 策略检查

规则来自 [0001 第 10 节](architecture/0001-parcel-cell.md)。

| 编号 | 规则 |
|---|---|
| B1 | policy、skill 和工位决策函数不得读真值。真值包括 `xpos`、`xquat`、`xmat`、`xipos`、`ximat`、`xanchor`、`xaxis`、`geom_xpos`、`geom_xmat`、`site_xpos`、`site_xmat`、`subtree_com`、`cvel`、`cacc`、`cfrc_int`、`cfrc_ext`、`sensordata`、`contact` 及 B2 字段，含 `getattr` 常量名。policy 角色另不得触碰 `.sim`、`.parcels`、`.seal`、`.truth` |
| B2 | 任何模块不得写 `qpos`、`qvel`、`xfrc_applied`、`qfrc_applied`、`eq_active`、`mocap_pos`、`mocap_quat` 或 MjData 的 `time`。覆盖的写法：赋值、增量赋值、同一函数内的局部别名、`np.copyto`、`mju_*` 和 `mj_integratePos`/`mj_applyFT`/`mj_normalizeQuat` 写进这些字段、`out=` 参数、`.fill()` 等原地方法、`setattr`。不得调用 `mj_setState`、`mj_resetData*`，也不得用 `mj_copyData` 写进实时数据（目标名为 `d`、`data` 或 `*.data`）。代码和 MJCF 中不得出现 weld 或 connect 约束（文档字符串除外） |
| B4 | 运行期不得改物理模型参数：重力、摩擦、gravcomp、碰撞掩码、质量、solref/solimp、margin/gap、等式约束参数、`disableflags`/`enableflags` |
| B8 | 正式批次的清单必须显式记录 `dt=0.002`（500 Hz），缺失或 4 ms 即使不报吞吐也拒绝。只有能核验为连续、未暂停、不落后且有效的批次才能报节拍或吞吐。以下都算不可核验或不合格：缺 `manifest.json` 或 `events.jsonl`、事件为空、事件时钟与清单不符、`t_sim ≠ step × dt`、墙钟比仿真快 0.5 s 以上却标未暂停。节拍按别名识别（`items_per_hour`、`cycle_time_s`、`UPH`、`takt` 等），在 JSON、清单、HTML、Markdown 中都查，只查批次目录和显式传入的报告文件，不扫普通网页和历史文档。任何计数都要有固定分母（`denominators.total` 或 `denominator`），列出了 `items` 时分母必须等于件数 |
| D1 | 第一方代码不得导入 `research` 下的模块，也不得把它放进 `sys.path` |
| D2 | 导入不跨环境，各环境见下文“环境”。`sys.path` 指向别的环境目录、`importlib.import_module`/`__import__` 的常量名都按导入检查，名字是计算出来的直接报错。policy 角色只能导入 policy 角色模块和 numpy、zxingcpp、PIL。`evaluation/`、`render/`、`runner/`、`validation/` 各自只允许本目录代码导入。唯一例外是 `runner/segment.py` 的 `from evaluation.faults import FaultHook`，用于私有物理进程的故障注入，不允许别名、通配符或附带其他符号 |
| D3 | 每个第三方导入都必须在所属环境的依赖声明里 |

**环境。**

| 环境 | 文件 | 允许的第三方包 |
|---|---|---|
| root | 根目录 MVP | `requirements*.txt` 中声明的 |
| sim | `sim/`、`perception/`、`telemetry/`、`cockpit/`、`evaluation/`、`runner/`、`validation/` | `sim/pyproject.toml` 中声明的 |
| sim（收窄） | 仅 `render/mjref.py` | mujoco、numpy、PIL、zxingcpp |
| blender | 仅 `render/bundle.py`、`scene.py`、`calib.py`、`test_render.py` | bpy、mathutils、bpy_extras、numpy |
| tools | `scripts/`、`research/` | 只用标准库 |

`render/` 下其他文件只能用标准库。环境按确切路径给，角色另行授予：`render/` 的文件在读过代码之前都按 policy 处理。

**角色。** 在 `scripts/policy_lint.py` 的 `ROLES` 里按路径列出。未列出的文件按最严的 policy 处理，必须先分类。

- 只有 `telemetry/` 和工具目录 `scripts/`、`research/` 按目录授予角色。
- 其他文件必须读过代码后按确切路径列入，`test_*.py` 也一样。
- `validation/__init__.py`、`reach.py`、`bench.py`、`test_validation.py` 是独立验收 audit。A2 仅在私有正解数据写入目标姿态。感知 `station_projection.py`、`test_projection.py` 为 audit，投影包络不能被工位当作输入。
- `research/openarm_probe.py` 与 `research/omy_probe.py` 分别限 sim 环境标准库、MuJoCo 和 NumPy。原版空载和附加自由块分别建模，动态只写控制量，不许用行级豁免。静态入口 `boundaries` 用 `scripts/check_stock.py` 检查三份已审探针与清单的摘要。另在本机运行 `nice -n 19 python3 -I scripts/check_stock.py --assets` 逐项检查清单中的模型和网格，拒绝文件缺失、替换和链接。提交快照不含本机模型，源码检查无法证明本机资产一致或实物抓持能力。
- PiPER、PiPER X 仅核对默认位加载记录 `research/mainland173.jsonl`。原厂提交 `10eb262` 的 XML 与引用网格分别为 83、13 项，PiPER 记录另列两份未引用网格。没有为这两款授予动态入口。
- B601-RS 仅登记 `research/rs173.py` 与 `research/rs173_scene.py`。两者从原厂 `2ee1ab7` 的独立 XML 入口新建数据，前六路原生控制量补偿偏置力（含重力及速度项），第七路依次为 +2、0、−2、0 N。禁止改模、重置、状态回写、外力、硬件和网页接口。原臂默认位底座与 link1 有接触，原厂场景额外排碰且步长从 2 ms 变为 1 ms，场景内自由物不参与夹持。保留两份原始记录，不把差异归因于单一选项，不认作载荷或实物验收。
- `boundaries` 锁定上述记录、探针与 SHA-256 清单。另执行 `nice -n 19 python3 -IB scripts/check_stock.py --assets` 只读核对本机文件和原厂 XML 引用。场景清单仅在原臂 73 项之后追加场景 XML，归档快照不带本地资产。摘要证明文件与复核版本相符，不代表厂家数字签名。
- `research/nero_probe.py` 单独登记为 sim 环境 plant，限标准库、MuJoCo 和 NumPy。禁止与其他项目模块互相导入。仅 `static_fk` 的独立数据可用逐行 private 注释设置末两关节，禁止在该函数中步进。动态空载循环须新建数据，禁止写关节状态和重置。静态门禁不运行探针，也不证明实物可抓取。
- `validation/mixed.py` 和 `validation/test_mixed.py` 逐文件登记为 audit，限标准库与 NumPy，测试可另导入前者。只通过本地数据复核，禁止与实验、运行时或其他台架互相导入。
- `sim/mixed_feed.py` 是独立 plant，只可导入标准库、MuJoCo 和 NumPy。`sim/test_mixed_feed.py` 保持 policy，只允许标准库和该实验模块。其他模块不得导入这两份文件。两者均禁用行级豁免。静态核查用 `nice -n 19 scripts/check.sh policy`，不加载实验模块。
- `sim/line.py`、`sim/test_line.py` 是 policy，读取几何尺寸、占用与停车状态。`evaluation/line_audit.py`、`evaluation/test_line_audit.py` 是 audit，流式评分不许导入策略或工位。
- `cockpit/protocol.py`、`server.py`、`baseline.py` 固定为 policy。`cockpit/station.py` 是唯一持有 Sim 的桥接，为 plant；`cockpit/test_station.py` 为 audit。
- `runner/segment.py` 持有工位并安装故障钩子，为 plant，只能作为独立进程运行。`runner/batch.py` 负责私有登记、输入哈希核对和串行子进程，为 audit。`runner/test_batch.py` 核对私有故障样本、排程和会话交接，为 audit。
- `evaluation/dataset.py`、`prepare.py`、`grade.py`、`trial.py`、`test_evaluation.py`、`test_integration.py` 为 audit。`evaluation/faults.py` 是进程内故障钩子，为 plant。
- `render/bundle.py`、`scene.py`、`calib.py`、`mjref.py` 只读录制好的包，为 audit。`render/test_render.py` 只构造、篡改和核验合成包，为 audit。
- `sim/` 已取消整目录 plant 授权。进料与真空联锁 `sim/interlocks.py`、`sim/test_interlocks.py` 和深度量规互证 `cockpit/picking.py` 均为 policy，模拟器其余既有角色逐文件登记。新增文件默认 policy。
- 操作台决策、policy 和 skill 不能读取供气开关、额外泄漏、密封真值、故障标签或包裹真值。常量下标、`get`、`pop` 和 `getattr` 也检查。联锁自身的量规故障锁存和公开压力读数可用。工位装载输入、初始化记录的气路配置和物理步边界复位供气单独处理。
- `sim/skills.py` 是 skill 角色：可以导入仿真模块、驱动执行器，但和 policy 一样不得读真值。
- 根目录只有 9 个 MVP 文件是 plant，新增的根目录文件按 policy 处理。
- 路径先规范化，所以 `sim/../cockpit/x.py`、`cockpit/sim/x.py` 这类嵌套同名或回溯路径借不到别的目录的角色。
- 文件里自称角色的注释或变量都不生效。

**豁免。** 只能写在被报告的那一行，格式为 `# policy: allow <规则> <种类> -- 原因`。三种豁免分开：

- `init`：只豁免 B2、B4，只在 plant 文件中名为 `__init__`、`init*`、`initial*`、`initialize*`、`reset*`（可带前导下划线）的函数里有效。
- `private`：只豁免 B2、B4，只在 plant 或 audit 文件里有效，用于 IK、规划、渲染所用的私有 MjData/MjModel 副本。
- `audit`：可豁免 B1、B2、B4，只在 audit 角色文件里有效，用于评分和回放。
- skill 和 policy 文件没有任何豁免。
- 规则号不对、缺原因、写在别的行、没有对应违规，都算错误。

## 进料、真空与双叉承托

`boundaries` 运行 `scripts/test_interlock_gate.py`，只解析代码，逐项改坏内存副本来检查以下规则。它检查当前实现中的特定表达式，重构时需要复核。即使静态通过，也仍要以逐步物理记录核实真实受力。

- 吸取前用深度和量规互证。新件清空放置和离开标记。当前件放置成功且检测到离开止挡后才允许正常关闭。超时或停机另行判定。回执和扫描必须属于当前件。跨件只传递已经公开的历史码，不能把迟到、未公开或其他段的回执当作当前件结果。
- `sim/support.py` 和 `sim/test_support.py` 为 skill，允许读载荷和驱动有限力的滑台，不允许读包裹或气路真值。控制器要求两个载荷通道、2 ms 步长、每叉至少承担重量的 8%、合计至少 65%，连续 60 ms 才能进入承托。承托期间丢载要锁止。
- `evaluation/support_audit.py` 和纯数组反例 `evaluation/test_support_audit.py` 为 audit，不能导入控制器和工位代码。独立评分按几何接触方向及法向力核对双叉，检查升高超过 100 mm 前连续 50 ms 的预载与直到再抓当步的持续承托。故障参数保留全漏 400/s、断气和脱离后 0.5 s 恢复。单凭故障事件、单叉载荷或碰到侧壁均不足以证明支撑。
- `full` 在各目录串行运行 unittest，核对 `scripts/check.sh` 中 `suites` 列出的发现记录，涵盖进料、双叉、单线、物理基准、投影、验收台架、操作台联锁、跨件历史、封存管道和独立评价。缺项或跳过时记录 UNTESTED。静态入口不会启动物理、回放或渲染。

### 整批构型和连续工位

`scripts/test_batch_gate.py` 从计划、登记、独立参考、请求到 Sim 核对构型转发。整批 `support` 是布尔值，无叉保留默认 False。不得从真值、故障或逐段覆盖值推断，带叉和无叉结果分列。带叉 v2 在原 xyz 外增加两条 0–51 mm 外展轴，分别沿 −x、+x，须核对子体、关节、执行器、位置与载荷传感器绑定。高度小于 26 mm 时仅接受显式量规居中吸取，偏置与偏航均为零，余量不足拒绝。其余高度不外展。

`line=None` 分段时每段独立参考。`continuous30_v1` 必须是单次登记、单模型、单参考、连续 2 ms、30 件原顺序、空历史起步。不得导入前批扫码或指令，也不能把多段重建标为连续。按 runner 的 5400 秒容量预算，单批预留 65 GiB，五批起始预留 261 GiB，每批前重检。实际空间不足须保留未启动分母。布局与纯逻辑测试不验证整批运行能力。

### 正式冻结前核对

1. 在同一干净提交核对工具、依赖和本机资产，先查提交快照的 static，再在独占时段完成 full。处理所有失败和 UNTESTED，独立复审另列。Git 导出的无身份快照不能用于冻结认证。
2. 明确是否启用双叉。启用时必须核对登记、参考模型、工位实际构型和评分选项一致，实际进料、故障注入、接触重放、再抓与隔离均需有记录。未启用时不能宣称双叉通过。
3. 重新验证开发集中的多件交接、同码重复件、失压、全漏、触发时序、物理回放分歧和碰撞深度。核对全部 30 件及未处理件的固定分母，不用短测或单段结果代替整批。参见 [开发集运行记录](../runner/README.md)。
4. 锁定阈值、代码和提示摘要，按[评价登记流程](../evaluation/README.md)保管一次性种子台账、每段参考摘要与独立来源证据。登记和运行应保持相同的干净提交。来源证据缺失时不得从工位日志回填。

## 独立混合进料

`policy` 检查私有标签和路由字段、控制写入及模型结构。允许实验记录位置、接触和柔性网格运动。决策代码禁读私有标签和 `flexvert_xpos`。仅 `drive` 可设置传送面速度与压板控制量。检查独立自由关节、内件相对世界的自由体和表皮弹簧端点，拒绝将内件固定到外壳、用约束绑定物体或直接改写运行时位姿。

第二轮进料固定按 `frame // substeps` 计算毫秒，检查驱动表达式和几何姿态回写。独立审计核对命令、载荷、速度积分和记录的姿态。离线读取 NPZ 必须显式 `allow_pickle=False`。`render/feed.py` 和 `render/test_feed.py` 仅允许标准库子集与 NumPy，测试可导入读取器。纯测入口为 `nice -n 19 sim/.venv/bin/python -IB -m unittest discover -s render -t render -p test_feed.py -v`，只使用合成数组，不启动 Blender。

`render/feed_scene.py` 仅可复用 `feed` 与 `scene`，读取已保存的节点和三角形，输出在新建目录中，图像之外仅独占创建 `index.json`。Blender 清空的是自身场景。禁止启动仿真、写回轨迹或从操作台补数据。

`telemetry/mixed_replay.py` 独立加载 XML 并新建状态。核对初态后每步只提交已校验的带速和压板指令，实录位置和速度仅用于逐步比较。该入口禁止状态恢复和行级豁免，`boundaries` 固定审过的源码摘要。仅 `telemetry/test_mixed_replay.py` 可导入它，合成反例不需物理引擎。静态通过不能替代完整轨迹的实际核验。

五包复核中，`cells` 两包和 `layers_exact` 三包各自用固定台账摘要绑定 XML 与 NPZ。双层按外 70、内 35 个顶点校验，缺少录制版本报告时只记录本次运行库版本，保留 `recorded_runtime=false`。无鼓时自转必须为零。执行 `nice -n 19 sim/.venv/bin/python -IB -m unittest discover -s telemetry -t telemetry -p test_mixed_replay.py` 可用合成样本检查重算台账、惯量篡改、断步与接触差异，不执行物理重放。

平带对照只移除固定凸起 `ridge`。静态门禁核对记录和裸积分共用同一驱动与积分调用。裸积分仅测耗时，首末状态摘要不能替代完整轨迹。`render/feed_scene.py --cut` 只做离线开发演示，标注材料未标定、组别、仿真时刻与倍率。短片及其图像不得送入感知。

双视图以独立进程隔开。成像端只向公开包写 `top`、`top_depth`、`side`、`side_depth`，归属图另存审计目录。`perception/instances.py` 仅用灰度与深度归件，拒绝多余或重复字段、形状和类型不匹配的输入。编号只用于定位输入输出。归件完成后审计进程再读取归属图评分。

`boundaries` 核对 28 份输入按采集顺序拼接的摘要。运行 `nice -n 19 python3 -IB scripts/check_packets.py --inputs` 可直接核对本地原始包，此模式不读取含答案的评分表。两个入口均独立于归件决策。`perception/unwrap.py` 经 `instances.read_packet` 复用原始四数组，展开只取有深度支持的原始像素，缺测区单独标记。归件与展开不得按输入编号选择算法或读取评分表。轻测入口为 `nice -n 19 sim/.venv/bin/python -EB -m unittest perception.test_instances perception.test_unwrap`。

接触复核按完整记录的最小接触距离定位峰值。附加见证包需要另核 XML 摘要、原有全部数组和类型、编译后的柔性层与面编号、接触顺序及法向力。旧包的面号不能单独证明接触双方的层身份。独立几何反例用 `nice -n 19 sim/.venv/bin/python -EB -m unittest validation.test_enclosure` 执行。

双层实验检查内外层各自的节点、弹簧端点和刚性对照的自由关节。独立的 `validation/enclosure.py` 从三角面与内件几何检查穿出。`boundaries` 核对 47 号开发包的归档摘要记录与第 631 帧反例。八角都在内，仍有一条棱穿过第 88 和 95 号面，约 33.991 mm 是棱在外部的长度。合成回归另查切触、折弯和片面相交。归档记录核对不重新计算原始轨迹。

`telemetry/mixed_codec.py` 仅使用列明的本地标准库和 NumPy，解压从索引和分片还原字节，禁用网络、仿真和重放回填。用 `nice -n 19 sim/.venv/bin/python -IB -m unittest discover -s telemetry -t telemetry -p test_mixed_codec.py` 检查逐字节还原及缺片、换序、损坏。无损还原和严格重放一致都不能证明接触或包裹物理有效。

`perception/mixed_sensor.py` 离线建模与评分可使用面单。解码紧接成像，仅传灰度数组，帧号和相机参数均为空。控制与共享解码器禁止导入该实验。`research/bench173.py` 使用清单内三款原厂模型，单独添加固定台和自由试件，运行时仅写控制目标。`boundaries` 锁定台架源码，另用 `nice -n 19 python3 -IB scripts/check_stock.py --assets` 核对本地模型文件。台架与进料实验均不作为整机验收。

这些检查解析 Python 语法树和字面量，不能证明实际生成的模型没有隐式约束或实际发生了接触。仍需单独检查生成模型和接触记录。

## 静态检查的边界

静态规则只防误用，防不住有意绕过。主要防线仍是 0001 的 B5 非干涉测试和运行时检查。

- `getattr(d, name)` 中的名字是变量时看不到；跨函数、跨模块传递的别名看不到；经 C 扩展、`ctypes` 写状态，以及 `np.add(a, b, d.qpos)` 这种按位置传 `out` 的写法都看不到。
- `mj_copyData` 和 `time` 按名字区分实时数据和私有副本，属于启发式：把实时数据命名为 `d2` 就能绕过。`private` 豁免是作者自述，静态检查无法核验对象确实是副本，要靠评审和运行时检查。
- B4 只认上面列出的字段名；开跑前在 MjSpec 里改的参数不在这里查，要由模型检查和判分核对（参见 `out/audit-g1` 的摩擦和 gravcomp 反例）。
- B1 只按属性名判断，不知道对象是不是 `MjData`；同名字段会误报，改名或重新分类角色。
- 角色按路径划分。网关、技能选点等新模块出现时要把路径加进 `ROLES`，否则按 policy 处理。
- 同一进程里的对象引用看不到。例如 `cockpit/server.py` 和 `baseline.py` 与持有 Sim 的桥接同进程，可以经 `submit.__self__.sim` 拿到 Sim。这条路要靠浏览器一侧的白名单 JSON 和 B5 非干涉测试来挡。
- `sys.path.insert(0, p)` 中 `p` 是变量时看不到，例如循环变量。
- D3 只检查 Python。Node 脚本（如 `cockpit/e2e.mjs`）只过 Biome，npm 依赖的声明和安装位置不在这里检查。
- B8 只检查 git 能看到的批次目录，以及手动传入的目录。批次通常写在被忽略的 `out/` 下，正式批次要手动跑 `python3 -I scripts/policy_lint.py --batch DIR [REPORT.json ...]`。报告还没有唯一的 schema，也没有由它唯一生成的展示页，字段名靠别名正则匹配，新别名会漏。`belt_travel` 一致性不在这里。
- 策略检查器不验证 B3、B5、B6、B7。清单与事件的时间一致性不能证明模型步长或冻结来源，正式评分还需独立核查模型和物理基准。
- MVP 回归中的 `trace.json` 哈希只在 macOS arm64 上成立，其他平台的 PNG 编码可能不同。其他平台用 `SKYARM_TRACE_SHA` 记录自己的基线，不设就是 UNTESTED。
- `text` 只防 CR 换行，不检查文件编码；读写文本是否指定 `encoding="utf-8"` 也不在这里查。`scripts/` 已全部指定。

## 提交换行重写（2026-12-17）

513429f、fba711a、f2bfeac、febd9ba 的正文有超过 100 字符的行，commitlint 不通过。经协调者批准，只对这四条正文重新换行，内容不变。之后的提交只换了父提交，树、作者、提交者和时间都没变。原链永久保留在本地 ref `refs/archive/skyarm/pre-wrap-20261217`（指向 `cf3987e`），旧哈希仍可解析。

证据里的旧哈希不改，都指向原链：

- `telemetry/REPORT.md` 写的 `e35cd53`
- `telemetry/sample/manifest.json` 的 `f4332f8`
- 被忽略的 `telemetry/out/*/manifest.json` 里的 `febd9ba`

这些轨迹来自旧链，对应的代码树与新链相同。

| 旧 | 新 |
|---|---|
| `513429f` | `4eee124` |
| `03df21c` | `8b39e9e` |
| `fba711a` | `553d964` |
| `f2bfeac` | `2703540` |
| `febd9ba` | `f47aa0e` |
| `df44fde` | `2d23564` |
| `e398d61` | `5a0481b` |
| `f894ce8` | `9470e77` |
| `63cf362` | `4448f9b` |
| `8fc2abd` | `6521deb` |
| `a3e13ea` | `e9a5d92` |
| `f4332f8` | `0d1d63d` |
| `e35cd53` | `43982bf` |
| `cf3987e` | `02dd7a8` |

## 标题超长豁免（2026-12-18）

`c11f97bbd753fc3b66632ca68ef9ee7780d00e94`、`f40b3a51c74df083e2682c8afb8fdad1f768b9eb`、`bc5c39598eef97347795ccb73205e665762e7390` 的标题超过 100 字符。改写会改变它们及之后所有提交的哈希，破坏两轮 J02 盲测封存的 SHA（包括 `1e82081`），所以经主人决定不改历史，只在 `commitlint.config.mjs` 里按完整 SHA 登记豁免。commitlint 的 `ignores` 只拿得到提交信息，配置因此只跳过与这三条逐字相同的信息，并在检查的历史里发现其他提交带相同信息时直接报错。其他提交照常检查。`negatives` 分区核对这三条通过、新的或改过的超长标题仍被拒。

`e9614e0ec77f583297432fcf24971134f3c12094`（J02 第一轮盲集离线回放）的正文有一行超过 100 字符。作者在本地已重新换行，
但当时多个 worker 并行推送，另一个会话 `pull --rebase` 后把未改好的版本推上了 origin/main，重新换行的版本因内容相同被丢弃。
按主人对已推送超长提交的既定做法，不改写历史，同样按完整 SHA 登记豁免，`negatives` 一并核对它通过。

防止再次发生：`scripts/pre-push.sh` 作为 pre-push hook，对本次推送将发送的每个提交区间（远端已有提交之后到本地提交）
调用 `scripts/check.sh commits`，同一钉版 commitlint 和配置，不通过即拒绝推送。远端引用为新建或本地没有远端提交时，
从默认起点 `55b6d55` 全量检查。hook 不随仓库自动生效，每个克隆装一次：

```sh
ln -s ../../scripts/pre-push.sh "$(git rev-parse --git-common-dir)/hooks/pre-push"
```

工作树共享同一 hooks 目录。`git push --no-verify` 可绕过，只用于紧急情况并在提交说明里写明。

## 初版验收逐项对照（2026-12-17）

沿用[验收表](architecture/acceptance.md)和 [ADR 0001](architecture/0001-parcel-cell.md)，此处的 B、D 编号与上文策略规则分开。下列入口用于排期，历史数据按各模块报告摘录，不改原表结果。本轮直接核对 A1 与 A3。[独立台架](../validation/README.md)的纯测只覆盖判据，台架实测另排。以下简写「实验」指 [sim/experiments.py](../sim/experiments.py) 的场景，数值见 [sim 记录](../sim/README.md)。

| 项 | 入口 | 证据与缺口 |
|---|---|---|
| A1 | sim/.venv 中导入 mujoco、mink、zxingcpp 并查包版本 | Python 3.12.11，分别为 4.1.0、1.4.0、3.2.2 |
| A2 | validation/reach.py | 原 17/17 固定目标。新台架待跑 1000 随机姿态，首解和最多五次重启后分列 |
| A3 | scripts/check.sh mvp | 2.3.0 和 3.2.2 各 7 项通过，两版 trace 逐字节相同，SHA-256 均为 `2fe6063b522e412b73d482e4cb143da9032144385c5f23f28c70faeb7fec26ea` |
| A4 | 实验 perf、cockpit/station.py | 60 s 无节拍器探针。缺记录负载后含浏览器、网页、渲染的连续 600 s 守卫与实时比 |
| A5 | telemetry/replay.py | [整机 30000 步](../telemetry/REPORT.md)一致，但 9211026 段 06 第 15517 步分歧，需定位复验 |
| A6 | telemetry/reader.py、bench.py | 同报告无缺步，皮带累积误差 ≤1e−9 m，队列深度峰值 1。长线全负载待核 |
| B1 | validation/bench.py B1 | 未对照 atan(μ) |
| B2 | validation/bench.py B2 | 缺专门 10 s 持件相对滑移量，放稳后位移不可替代 |
| B3 | validation/bench.py B3 | 缺逐步增重和理论滑落点 |
| B4 | validation/bench.py pull、shear、peel | 缺单杯拉、剪、剥三向理论对照 |
| B5 | 实验 contact_matrix | 三场景 × 三步长成败一致，落点差最大 2.939 mm。另测 4 ms 偏差 7.14 mm，正式限定 2 ms |
| B6 | validation/bench.py B6 | ±0.3 m/s 探针及逻辑测试。缺光电停位 ≤10 mm 的物理量测 |
| B6a | 台架 B6、telemetry 的 contact_friction | 有实际接触列，缺逐样本与声明值对照 |
| B7 | 实验 big_350 | fc2eb3c 有单包，缺十次统计 |
| B8 | 实验 flip_300 | dff96d5 有单包，缺十次统计和指间 ≤3° 核对 |
| B9 | 实验 handover_220 | fc2eb3c 有偏置交接，缺十次及逐次 ≥10 mm 净空 |
| B10 | 台架 B10、实验 neg_frictionless | 零摩擦导致吸取前推开，未单独验证夹不起 |
| B11 | 台架 B11、实验 neg_no_force | 实测 3 N 滑落，缺 0 N |
| B12 | 台架 B12、实验 neg_offset | 两杯悬空，缺单杯跨缝 |
| B13 | 实验 neg_leak | 旧无叉记录有掉件事件。保留无叉对照，带叉恢复分列 |
| B14 | 实验 big_350 | 有超行程拒绝，缺逐面覆盖 |
| B15 | 实验 neg_centered_handover | 有居中拒绝，须复核指定插入 60 mm，现用筛选值 55 mm |

感知数据见[感知报告](../perception/README.md)，界面与评分记录见[操作台](../cockpit/README.md)、[评价](../evaluation/README.md)和[首次分段开发批](../runner/README.md)。

| 项 | 入口 | 证据与缺口 |
|---|---|---|
| C1 | perception/bench.py | 几何可读正常层 158/158，误码 0/254，限独立采样场景 |
| C2 | 同上 swap_top | 换标 24/24 符合预期 |
| C3 | 同上 blank、occluded_full | 空白、全遮各 24/24，未替代整机遮挡回归 |
| C4 | perception/station_check.py、station_projection.py | 底扫 Code128 70/110 mm 为 2.57/4.03 px，前者低于 3。新增投影计算，仍缺 350×250 一或两帧生产图像复核 |
| C5 | bench.py conflict_cross_face | 24/24 检出，已有底侧码时仍缺顶面冲突核对 |
| D1 | cockpit/test_server.py、test_protocol.py | 有字节转发及白名单测试，缺同像素只换真值的双运行 |
| D2 | 同上 | 有出口顺序、双臂协议测试，缺逐状态浏览器样式和点击检查 |
| D3 | evaluation/trial.py wrong_outlet、test_integration.py | 已见错投计分，缺同次页面无提示证明 |
| D4 | cockpit/baseline.py、test_integration.py | 有固定 A 开发负例，缺随机、固定 A、固定 Q、黑屏各走完整关卡 |
| D5 | cockpit/test_protocol.py、runner/test_batch.py Live | 有跨段旧帧拒绝，需对照两臂轨迹不动 |
| D6 | cockpit/test_station.py Heartbeat | 有失联入口，缺持件断线至重连复核全链 |
| D7 | 实验 neg_leak、Interlocks、trial.py fault_leak | 有掉件与隔离分项，缺同版身份作废、违规出口全链 |
| D8 | runner/batch.py、evaluation/prepare.py | 开发输入落盘。冻结版需核对管道封存和运行期磁盘，不能只看运行后清理 |
| E1 | dataset.py、baseline.py、grade.py | 单批 20 正常，五批脚本可合计 100，缺合格实测与 ≥95 成功核验 |
| E2 | 同上 | 单批 10 异常，缺五批 50 全隔离实测 |
| E3 | 同上 | 缺完整 150 零误投核对 |
| E4 | 实验 flip_300、handover_220 | 缺逐件枚举证明和专项成绩 |

F 需先满足 E、冻结、一次性台账及桌面前置条件。9211026 的 10 段脚本开发批整批无效，18 件开件，12 件未开件。下列数字仅用于检查失败归因。连续开发脚本即使运行五组也须逐组核验，不能替代 F 的首次正式运行。成片数据见[校准报告](../render/REPORT.md)与[开发短片抽检](../render/EDITS.md)。

| 项 | 入口 | 证据与缺口 |
|---|---|---|
| F1 | evaluation/grade.py | 无效批 0/20，缺正式首次连续结果 |
| F2 | 同上 | 无效批 0/10，异常类别与原表建议有差异，冻结前列明 |
| F3 | 同上 | 开发批 1/30，重复号进 A，缺正式结果 |
| F4 | grade.py grade-plan | 开发失败仍保留 30 分母，须复核连续模式中断与未开始件 |
| F5 | runner/batch.py --line continuous30_v1、grade.py | 每段重建物理，段内连续不能证明整批连续 |
| F6 | runner/batch.py、grade.py | 851.85 s 含段间 14.71 s，不报连续节拍。缺停带、安全停、脚本对照 |
| G1 | render/calib.py | 四开发包前方点最大 0.308369 px，正式包待核 |
| G2 | render/bundle.py、calib.py | 四包采样时钟差 0，正式剪辑时间映射待核 |
| G2a | render/calib.py、scene.py | 四包着色器位移最大差 0.000918 mm。两段开发 MP4 各抽六帧，窗口与双臂对轨迹最大偏差分别 0.363、0.176 mm，不能外推整片 |
| G3 | render/scene.py、verify_film.py | 两片已导出，19 镜首中末抽检及扫码切换有记录，正式片逐切点另核 |

建议先补独立台架和版本对照，再以同一冻结构型完成 E。F 只取首次正式连续批。开发包、分段汇总、窗口证据和正式成绩分开归档。

### D8 封存边界

`scripts/test_sealed_gate.py` 静态核对 runner 启动参数和管道，固定经复审的 `evaluation/sealed.py` 源码。更新摘要前逐项检查登记唯一性、抽样次数、跨批绑定、账本与回执摘要，以及私有文件的释放顺序。封存前只允许经管道传批次号、登记摘要和受控故障表，原始种子和评分真值须在核验回执并写入封存记录后才落盘。合成测试只验证协议和失败路径，不能证明操作系统级隔离或正式未见集成绩。

### 独立对照和冻结观测

- KP 原见证用接触总表第 627763 行、帧 1742 内索引 145。门禁复核七帧的世界力法向分量，分别保留引擎报告深度 1.981494 mm 和网格全局重叠 0.018455 mm。平带限删固定凸起，三组结果须绑定原带摘要。接触报告、几何距离与整段到达分别判读。
- 同态诊断从原 XML 开始，逐步核对位置和速度至帧 1742，随后仅在隔离副本收紧 CCD 容差或提高迭代数。整段容差对照从零开始。PB 求解器对照以已收紧容差的 PB 为基线，单独选择 CG 或 dense 雅可比，禁止叠加。保存原始与候选摘要、驱动、收敛统计和失败项。静态检查不执行积分。
- `scripts/check_packets.py` 固定 v3 推理源码、28 组输入的有序摘要、56 份预测文件与 8 张纹理的清单。另用 `nice -n 19 sim/.venv/bin/python -IB scripts/check_packets.py --inputs` 逐份核实本机文件。v4 只在审计侧比对原灰度和深度后分析可见性，禁止重跑解码、改写预测或向推理传入来源。展开拟合成功不计为新增读码。
- `research/faces173.py` 仅供选型。单独分配的 FK 数据可写一次静态姿态并做正解。禁止动态步进、驱动或接入策略。六个姿态求解结果不能证明指垫有效接触、承重或提举成功。
- 独立裸筒标定 `perception/drum_calibration.py` 固定两档焦距、22 个正组和 4 个负对照。解码只接收采集后未改动的全帧灰度，纹素归属与预期文本只用于审计。单独保留结果，原混合进料读码分母不变。
- `telemetry/contact_delta.py` 是独立接触压缩实验。原始包和直接字节协议 `mixed_codec.py` 保持不变。位姿及逐步网格保存在普通 `observed.npz`，仅接触重建需要固定版本的预测器。原始摘要、引擎、索引、分片和还原字节均须匹配。禁止采集、工位、渲染、重放验证或正式评分导入实验。合成测试使用替代预测函数，不启动物理。

### 离面载荷与同帧展开

- `scripts/check_boundaries.py` 固定 407796d 与 e4c713b 的预登记正文，允许在末尾追加报告。pb01 以 112f3b0 的三份原报告为摘要依据。检查 57 条离面记录的行号唯一性、法向冲量、条件上界及第 2411 帧的两侧力矩和。仅原组一条异常行有完整力，余下 56 条缺失方向，不得据此报告净力矩或撤销原接触异常。
- `scripts/check_packets.py` 锁定 26 帧原始表、同图配对和来源表。按原图读数与有完整像素来源的展开候选取并集，多码保留冲突。正组 22 张、负对照 4 张，均不得按拟合或解码结果删帧。独立标定不计入混合进料成绩。使用 `--inputs` 时另核对本地原 PNG、包含角点的读数 JSON、计划及配对输入包。预测端只读灰度、轴深和焦距，独立审计端才读取纹理与原读数。
