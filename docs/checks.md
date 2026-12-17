# 工程检查

`scripts/check.sh` 是门禁，不需要 git hook，不改全局配置，也不执行 `research/clones` 下的任何代码。工具都钉版本；工具缓存、MVP 虚拟环境和临时文件只放在项目根目录内（`.venv/`、`.cache/`，均被 git 忽略）。它要 bash：macOS、Linux，或 Windows 上的 Git Bash。

两个入口分开：

- **`static`（默认，Mac 用）**：`py web sh text policy html research commits negatives`。只跑 linter 和纯单测，不启动仿真、回放、Blender、`demo.py` 或服务。
- **`full`（只在 PC 上跑）**：在 static 之后加 `mvp`（`demo.py` 回归）和 `tests`。`tests` 跑 sim、perception、telemetry、cockpit、evaluation 各自的测试，设 `SKYARM_RUN_SIM=1`，所以需要仿真的测试也会真跑。另外用 `BLENDER` 跑 `render/test_render.py`。
- **缺运行环境不能算过**：没有 `sim/.venv`、没有 `BLENDER`、仍有 skipped 的测试，或本平台没有 `trace.json` 基线，都列为 `UNTESTED`，门禁以“incomplete”结束，退出码 3。

```sh
scripts/check.sh                 # = static，工作区：已提交内容加上别人尚未提交的文件
scripts/check.sh --rev HEAD      # 已提交快照：导出到 .cache/snapshot/<sha> 后单独检查
scripts/check.sh py policy       # 只跑指定分区
scripts/check.sh full            # PC：全量
```

每个分区独立运行并单独报告，最后汇总失败的分区。

### PC（Windows x64，Python 3.12，Blender）待执行清单

在 Git Bash 里，从项目根目录执行。脚本找 `python3`，找不到就用 `python`；虚拟环境的解释器用 `bin/python`，没有就用 `Scripts/python.exe`。

```sh
git config core.autocrlf                     # 有 .gitattributes 的 "* -text"，任何值都不会改写字节
(cd sim && uv sync)                          # sim/.venv：sim perception telemetry cockpit evaluation 的测试都用它
export BLENDER="/c/Program Files/Blender Foundation/Blender 5.3/blender.exe"
scripts/check.sh full                        # 首次会列出 UNTESTED: demo trace.json hash
export SKYARM_TRACE_SHA=<首次在本机生成的 trace.json 的 SHA-256>   # 记录为 PC 基线后再跑一次
scripts/check.sh full
```

需要在 PC 上确认、Mac 上没有跑过的：

- 各模块测试的实际结果，包括 `cockpit/test_station.py`、`evaluation/test_integration.py` 和 `telemetry/test_physbench.py`。
- 能否在 Windows 上创建离屏 OpenGL 上下文。
- render 测试的 Blender 调用方式：目前是 `--background --factory-startup --python-exit-code 1 --python render/test_render.py`，尚待渲染作者确认。
- Git Bash 下 `shasum`、`comm`、`cmp` 是否可用。

| 分区 | 内容 |
|---|---|
| `py` | Ruff 0.17.7 lint 和格式；覆盖校验：每个第一方 `.py` 都必须真的被 Ruff 检查，只排除 `research/clones` 和 `research/work` |
| `web` | Biome 2.6.11 对 JS/CSS/HTML（含内联脚本和样式）的格式与 lint，html-validate 11.29.0 校验 HTML。文件按 git 模式列出，所以 `cockpit/` 等任意深度的新网页都在内，只有 `results/` 例外。出现没有门禁的语言（TS、Vue、Svelte、Sass、Less 等）即失败 |
| `sh` | ShellCheck 0.12.0 和 shfmt 3.15（两格缩进） |
| `text` | 根目录 `.gitattributes` 为 `* -text`：不做换行转换，`core.autocrlf` 改写不了哈希证据。每个文本文件必须是 LF，出现 CR 即失败 |
| `policy` | `scripts/policy_lint.py`，见下文；先跑它的反例单测 |
| `html` | `results/` 下历史证据按 `scripts/evidence.sha256` 校验，不得覆盖；`results/index.html` 的完整性和它与 `results/metrics.json` 的一致性 |
| `mvp` | 旧 MVP 单测；`demo.py` 运行两次，字节一致，`trace.json` 等于 README 记录的哈希；生成页和 `benchmark.replay` 页过完整性检查和 html-validate |
| `research` | 克隆清单检查器的单测；克隆存在时只用 git 读取元数据 |
| `commits` | commitlint（Conventional Commits），默认从 MVP 末端 `55b6d55` 之后开始 |
| `negatives` | 每个外部工具都必须拒绝一个已知坏样本，CRLF 检查也一样 |
| `tests`（仅 full） | 各模块自己的单测，见上 |

`scripts/check_html.py` 只用于旧版回放：`results/index.html`，以及 `demo.py` 和 `benchmark.replay` 的生成页。它不会套用到 `cockpit/` 等新网页上，新网页只走 `web` 分区。它只读：页面只能有一个内联脚本，不能留模板占位符，不能引用网络，每步三视图都要解析成完整 PNG（逐块 CRC 和 IEND），嵌入数据要等于给定 trace 或与归档指标一致。

## 策略检查

规则来自 [0001 第 10 节](architecture/0001-parcel-cell.md)。

| 编号 | 规则 |
|---|---|
| B1 | policy 角色和 `sim/skills.py`（skill 角色）不得读真值。真值包括 `xpos`、`xquat`、`xmat`、`xipos`、`ximat`、`xanchor`、`xaxis`、`geom_xpos`、`geom_xmat`、`site_xpos`、`site_xmat`、`subtree_com`、`cvel`、`cacc`、`cfrc_int`、`cfrc_ext`、`sensordata`、`contact` 及 B2 字段，含 `getattr` 常量名。policy 角色另不得触碰 `.sim`、`.parcels`、`.seal`、`.truth` |
| B2 | 任何模块不得写 `qpos`、`qvel`、`xfrc_applied`、`qfrc_applied`、`eq_active`、`mocap_pos`、`mocap_quat` 或 MjData 的 `time`。覆盖的写法：赋值、增量赋值、同一函数内的局部别名、`np.copyto`、`mju_*` 和 `mj_integratePos`/`mj_applyFT`/`mj_normalizeQuat` 写进这些字段、`out=` 参数、`.fill()` 等原地方法、`setattr`。不得调用 `mj_setState`、`mj_resetData*`，也不得用 `mj_copyData` 写进实时数据（目标名为 `d`、`data` 或 `*.data`）。代码和 MJCF 中不得出现 weld 或 connect 约束（文档字符串除外） |
| B4 | 运行期不得改物理模型参数：重力、摩擦、gravcomp、碰撞掩码、质量、solref/solimp、margin/gap、等式约束参数、`disableflags`/`enableflags` |
| B8 | 只有能核验为连续、未暂停、不落后且有效的批次才能报节拍或吞吐。以下都算不可核验或不合格：缺 `manifest.json` 或 `events.jsonl`、事件为空、事件时钟与清单不符、`t_sim ≠ step × dt`、墙钟比仿真快 0.5 s 以上却标未暂停。节拍按别名识别（`items_per_hour`、`cycle_time_s`、`UPH`、`takt` 等），在 JSON、清单、HTML、Markdown 中都查，只查批次目录和显式传入的报告文件，不扫普通网页和历史文档。任何计数都要有固定分母（`denominators.total` 或 `denominator`），列出了 `items` 时分母必须等于件数 |
| D1 | 第一方代码不得导入 `research` 下的模块，也不得把它放进 `sys.path` |
| D2 | 导入不跨环境，各环境见下文“环境”。`sys.path` 指向别的环境目录、`importlib.import_module`/`__import__` 的常量名都按导入检查，名字是计算出来的直接报错。policy 角色只能导入 policy 角色模块和 numpy、zxingcpp、PIL。`evaluation/`、`render/` 以外的文件不得导入这两个目录，离线结果不能回流到运行 |
| D3 | 每个第三方导入都必须在所属环境的依赖声明里 |

**环境。**

| 环境 | 文件 | 允许的第三方包 |
|---|---|---|
| root | 根目录 MVP | `requirements*.txt` 中声明的 |
| sim | `sim/`、`perception/`、`telemetry/`、`cockpit/`、`evaluation/` | `sim/pyproject.toml` 中声明的 |
| sim（收窄） | 仅 `render/mjref.py` | mujoco、numpy、PIL、zxingcpp |
| blender | 仅 `render/bundle.py`、`scene.py`、`calib.py`、`test_render.py` | bpy、mathutils、bpy_extras、numpy |
| tools | `scripts/`、`research/` | 只用标准库 |
| deployment | `deployment/`（计划中） | 只用标准库；未列入角色，按 policy 处理，不得读真值或导入仿真模块 |

`render/` 下其他文件只能用标准库。环境按确切路径给，角色另行授予：`render/` 的文件在读过代码之前都按 policy 处理。

**角色。** 在 `scripts/policy_lint.py` 的 `ROLES` 里按路径列出。未列出的文件按最严的 policy 处理，必须先分类。

- 只有 `sim/`、`telemetry/` 和工具目录 `scripts/`、`research/` 按目录授予角色。
- 其他文件必须读过代码后按确切路径列入，`test_*.py` 也一样。
- `cockpit/protocol.py`、`server.py`、`baseline.py` 固定为 policy。`cockpit/station.py` 是唯一持有 Sim 的桥接，为 plant；`cockpit/test_station.py` 为 audit。
- `evaluation/dataset.py`、`grade.py`、`trial.py`、`test_evaluation.py`、`test_integration.py` 为 audit。`evaluation/faults.py` 是进程内故障钩子，为 plant。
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
- B3 到 B7 尚无可检查的代码或数据，未实现。
- MVP 回归中的 `trace.json` 哈希只在 macOS arm64 上成立，其他平台的 PNG 编码可能不同。PC 用 `SKYARM_TRACE_SHA` 记录自己的基线，不设就是 UNTESTED。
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
