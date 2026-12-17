# 工程检查

`scripts/check.sh` 是门禁，不需要 git hook，不改全局配置，也不执行 `research/clones` 下的任何代码。工具都钉版本；工具缓存、MVP 虚拟环境和临时文件只放在项目根目录内（`.venv/`、`.cache/`，均被 git 忽略）。它要 bash。

两个入口分开：

- **`static`（默认）**：`py web sh swift text boundaries policy html research commits negatives`。只跑 linter 和纯单测，不启动仿真、回放、Blender、`demo.py` 或服务。
- **`full`（全量复验入口）**：在 static 之后加 `mvp`（`demo.py` 回归）、`tests` 和 `render`。全量复验含耗时的物理和渲染测试，要低优先级单独跑，不要和各模块作者的长测并发。`tests` 跑 sim、perception、telemetry、cockpit、evaluation、runner 各自的测试，设 `SKYARM_RUN_SIM=1` 和 `SKYARM_SIM_TESTS=1`，所以需要仿真的测试也会真跑。独立的 `render` 分区用 `BLENDER` 跑 `render/test_render.py`。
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
| `swift` | 只允许 `cockpit/window.swift`，用本机 Xcode 的 `xcrun swift-format lint --strict` 和 `swiftc -warnings-as-errors -typecheck`。不运行 Swift 程序，类型和格式各有一个反例 |
| `boundaries` | 检查窗口助手、runner 跨段管道与独立证据路径，运行内存变异反例，见下文 |
| `sh` | ShellCheck 0.12.0 和 shfmt 3.15（两格缩进） |
| `text` | 根目录 `.gitattributes` 为 `* -text`：不做换行转换，`core.autocrlf` 改写不了哈希证据。每个文本文件必须是 LF，出现 CR 即失败 |
| `policy` | `scripts/policy_lint.py`，见下文；先跑它的反例单测 |
| `html` | `results/` 下历史证据按 `scripts/evidence.sha256` 校验，不得覆盖；`results/index.html` 的完整性和它与 `results/metrics.json` 的一致性 |
| `mvp` | 旧 MVP 单测；`demo.py` 运行两次，字节一致，`trace.json` 等于 README 记录的哈希；生成页和 `benchmark.replay` 页过完整性检查和 html-validate |
| `research` | 克隆清单检查器的单测；克隆存在时只用 git 读取元数据 |
| `commits` | commitlint（Conventional Commits），默认从 MVP 末端 `55b6d55` 之后开始 |
| `negatives` | 每个外部工具都必须拒绝一个已知坏样本，CRLF 检查也一样 |
| `render` | Blender 后台运行合成包验包、篡改反例、插值与投影测试，不渲染画面。测试未运行或跳过时记 UNTESTED |
| `tests`（仅 full） | 各模块自己的单测，见上 |

`scripts/check_html.py` 只用于旧版回放：`results/index.html`，以及 `demo.py` 和 `benchmark.replay` 的生成页。它不会套用到 `cockpit/` 等新网页上，新网页只走 `web` 分区。它只读：页面只能有一个内联脚本，不能留模板占位符，不能引用网络，每步三视图都要解析成完整 PNG（逐块 CRC 和 IEND），嵌入数据要等于给定 trace 或与归档指标一致。

## 窗口和取证边界

`scripts/check_boundaries.py` 固定已审阅的 Swift 文件 SHA-256。改动后先逐行复核，再更新摘要。窗口助手只接收本地端口和可选的 `--segments`，使用全新 Chrome 实例和私有 UUID 目录，关闭同步、扩展及后台模式。启动地址和代理例外仅指向该端口的 127.0.0.1，不开调试端口。管道 EOF 后请求退出，4 秒后仅强退该实例，8 秒后若实例仍在运行则报错退出。清理时用 lstat 核对本次目录的类型、设备和 inode，最多尝试删除 8 次。清理失败会报告残留目录。参数检查不能证明操作系统级封网或实际窗口行为。

runner 复用一条空管道。非脚本运行只给第 i 段预留 `RUN/evidence/NN.json`，不得用工位事件、操作回执或评分结果写入。检查器按 AST 核对调用和路径，脚本拼接、别名和运行时数据流仍需独立复审。

只读取证命令 `evaluation/capture.py` 和合成测试 `evaluation/test_capture.py` 按精确路径登记为 audit。采集命令不得导入项目代码，只有合成测试可以导入它。两份源码也固定 SHA-256，改动须复核再更新。`boundaries` 将经核对的源码复制到临时目录，在禁止子进程和套接字的 Python 审计钩子下运行模拟输入。完整入口在发现测试前再检查一次源码，防止先前分区失败后继续执行未审阅的采集逻辑。

- 已审阅的命令只调用本机 Orca 的 `computer get-app-state`。操作台指定 PID 和窗口 ID。Launcher 首次指定 PID，先以不带图像的应用标识、标题、角色及辅助功能文本核对内容，取得窗口 ID 后要求后续元数据一致。真实窗口在预检和采图之间仍可能变化，模拟测试不能验证系统实际返回的像素范围。
- 图片仅接收内联 JPEG 或本机 Orca 临时目录内通过所有者、时效、大小、文件类型与链接检查的单窗文件。输出只在 `evaluation/out` 或 `runner/out` 新建，拒绝覆盖、符号链接和越界路径。采集记录不是系统级来源证明，不能用工位日志补齐。

## 策略检查

规则来自 [0001 第 10 节](architecture/0001-parcel-cell.md)。

| 编号 | 规则 |
|---|---|
| B1 | policy、skill 和工位决策函数不得读真值。真值包括 `xpos`、`xquat`、`xmat`、`xipos`、`ximat`、`xanchor`、`xaxis`、`geom_xpos`、`geom_xmat`、`site_xpos`、`site_xmat`、`subtree_com`、`cvel`、`cacc`、`cfrc_int`、`cfrc_ext`、`sensordata`、`contact` 及 B2 字段，含 `getattr` 常量名。policy 角色另不得触碰 `.sim`、`.parcels`、`.seal`、`.truth` |
| B2 | 任何模块不得写 `qpos`、`qvel`、`xfrc_applied`、`qfrc_applied`、`eq_active`、`mocap_pos`、`mocap_quat` 或 MjData 的 `time`。覆盖的写法：赋值、增量赋值、同一函数内的局部别名、`np.copyto`、`mju_*` 和 `mj_integratePos`/`mj_applyFT`/`mj_normalizeQuat` 写进这些字段、`out=` 参数、`.fill()` 等原地方法、`setattr`。不得调用 `mj_setState`、`mj_resetData*`，也不得用 `mj_copyData` 写进实时数据（目标名为 `d`、`data` 或 `*.data`）。代码和 MJCF 中不得出现 weld 或 connect 约束（文档字符串除外） |
| B4 | 运行期不得改物理模型参数：重力、摩擦、gravcomp、碰撞掩码、质量、solref/solimp、margin/gap、等式约束参数、`disableflags`/`enableflags` |
| B8 | 正式批次的清单必须显式记录 `dt=0.002`（500 Hz），缺失或 4 ms 即使不报吞吐也拒绝。只有能核验为连续、未暂停、不落后且有效的批次才能报节拍或吞吐。以下都算不可核验或不合格：缺 `manifest.json` 或 `events.jsonl`、事件为空、事件时钟与清单不符、`t_sim ≠ step × dt`、墙钟比仿真快 0.5 s 以上却标未暂停。节拍按别名识别（`items_per_hour`、`cycle_time_s`、`UPH`、`takt` 等），在 JSON、清单、HTML、Markdown 中都查，只查批次目录和显式传入的报告文件，不扫普通网页和历史文档。任何计数都要有固定分母（`denominators.total` 或 `denominator`），列出了 `items` 时分母必须等于件数 |
| D1 | 第一方代码不得导入 `research` 下的模块，也不得把它放进 `sys.path` |
| D2 | 导入不跨环境，各环境见下文“环境”。`sys.path` 指向别的环境目录、`importlib.import_module`/`__import__` 的常量名都按导入检查，名字是计算出来的直接报错。policy 角色只能导入 policy 角色模块和 numpy、zxingcpp、PIL。`evaluation/`、`render/`、`runner/` 各自只允许本目录代码导入。唯一例外是 `runner/segment.py` 的 `from evaluation.faults import FaultHook`，用于私有物理进程的故障注入，不允许别名、通配符或附带其他符号 |
| D3 | 每个第三方导入都必须在所属环境的依赖声明里 |

**环境。**

| 环境 | 文件 | 允许的第三方包 |
|---|---|---|
| root | 根目录 MVP | `requirements*.txt` 中声明的 |
| sim | `sim/`、`perception/`、`telemetry/`、`cockpit/`、`evaluation/`、`runner/` | `sim/pyproject.toml` 中声明的 |
| sim（收窄） | 仅 `render/mjref.py` | mujoco、numpy、PIL、zxingcpp |
| blender | 仅 `render/bundle.py`、`scene.py`、`calib.py`、`test_render.py` | bpy、mathutils、bpy_extras、numpy |
| tools | `scripts/`、`research/` | 只用标准库 |

`render/` 下其他文件只能用标准库。环境按确切路径给，角色另行授予：`render/` 的文件在读过代码之前都按 policy 处理。

**角色。** 在 `scripts/policy_lint.py` 的 `ROLES` 里按路径列出。未列出的文件按最严的 policy 处理，必须先分类。

- 只有 `telemetry/` 和工具目录 `scripts/`、`research/` 按目录授予角色。
- 其他文件必须读过代码后按确切路径列入，`test_*.py` 也一样。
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
- `evaluation/support_audit.py` 和纯数组反例 `evaluation/test_support_audit.py` 为 audit，不能导入控制器和工位代码。独立评分按几何接触方向及法向力核对双叉，检查升高超过 100 mm 前连续 50 ms 的预载与再抓前的持续承托。故障参数保留全漏 400/s、断气和脱离后 0.5 s 恢复。单凭故障事件、单叉载荷或碰到侧壁均不足以证明支撑。
- `full` 在各目录串行运行 unittest，逐项核对 `test_interlocks`、`test_support`、`test_station.Interlocks`、`test_batch.CodeHistory`、`test_support_audit` 的发现记录。缺项或跳过时记录 UNTESTED。静态入口不会启动物理、回放或渲染。

### 正式冻结前核对

1. 在同一干净提交核对工具、依赖和本机资产，先查提交快照的 static，再在独占时段完成 full。处理所有失败和 UNTESTED，独立复审另列。Git 导出的无身份快照不能用于冻结认证。
2. 明确是否启用双叉。启用时必须核对登记、参考模型、工位实际构型和评分选项一致，实际进料、故障注入、接触重放、再抓与隔离均需有记录。未启用时不能宣称双叉通过。
3. 重新验证开发集中的多件交接、同码重复件、失压、全漏、触发时序、物理回放分歧和碰撞深度。核对全部 30 件及未处理件的固定分母，不用短测或单段结果代替整批。参见 [开发集运行记录](../runner/README.md)。
4. 锁定阈值、代码和提示摘要，按[评价登记流程](../evaluation/README.md)保管一次性种子台账、每段参考摘要与独立来源证据。登记和运行应保持相同的干净提交。来源证据缺失时不得从工位日志回填。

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
