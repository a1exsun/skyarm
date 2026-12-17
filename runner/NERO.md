# NERO 本机单例开发工位

## 本机单件专窗监督入口

仅用于本机开发。入口 `e494ae1`、纯测 `ea76df9`、专窗 `6f5d672`、门禁 `b90111a`。本轮只完成静态检查、内存替身和只读装配检查，**未运行受监督专窗或物理**。没有操作者认证、自动输入、应用接管或计分。

在主项目根目录用下列命令只读核对装配。无需手动准备端口、登记、复制场景或单独打开专窗。

```sh
nice -n 19 sim/.venv/bin/python -IB runner/nero_supervisor.py --check
```

本版预期 38 项，装配摘要 `c6337fbcf5504baea23b6baab036b4848895641f28ea543a791acbdb6291d042`。依据 scripts/check_boundaries.py 的受检清单逐文件核验源码，核对原厂清单及资产、a02 计划和 cube 场景。固定 `cockpit/native/out/Host-supervised` 的 SHA-256 为 `e8ff148f7774572b449b22d92241816eaa2d3c77db2dd0c54e1e04afc22b3267`，其他构建不自动替换。依赖原虚拟环境和本机 macOS 27 以上版本，装配摘要不覆盖操作系统及全部第三方二进制。

取得开窗和独占联测许可后，**唯一启动命令**如下。本次未执行。

```sh
nice -n 19 sim/.venv/bin/python -IB runner/nero_supervisor.py --run
```

**中止时在启动终端按 Ctrl+C**，等待监督进程退出。不要单独关闭工位或手动杀进程。关闭专窗或失焦会中断诊断，工位收到中止后锁停。正常操作时等待结果保持结束，由监督器发 finish 并等待两个子进程封存退出。退出码 0 仅表示工位返回 reviewed、专窗正常封存且监督检查通过，操作者始终为 unverified。超时、无点击、失联和异常均保留现场，不重试。

- 每次在 `runner/out/supervised-随机值` 独占创建登记和快照，启动时打印目录。registration.json 固定输入摘要、单件承诺、两个独立短码和 420 秒有效期。工位在发布端口前封存页面 32 位会话原文的 ASCII SHA-256。监督器对 registration_sha256 和 page_session_sha256 两字段按键排序、无空格 JSON 计算 binding_sha256，在启动专窗前独占封存 binding.json。原文不作为启动参数或登记输入。
- 只启动快照内工位和专窗。专窗仅接收本次端口、`--audit --supervised` 及私有管道单件登记行。工位持续使用 2 秒心跳守卫、180 秒思考上限、20 秒只读保持。端口等待限 45 秒，首个有效页面状态限 30 秒，此后等关服限 250 秒。正常封存时专窗退出限 8 秒，再等工位归档最多 75 秒。
- 接管或异常时只向自己持有的工位和专窗管道发 takeover。等待专窗最多 5 秒、工位最多 75 秒，仍未退出才逐个 terminate，3 秒后仍存活才 kill 并等待回收。监督进程意外消失时子进程依靠私有管道 EOF 锁停。强制结束可能导致材料不完整，不能据此补造诊断。
- native.json 是专窗直接输出的原始字节。工位报告和轨迹在 `snapshot/runner/out/session/`。result.json 保存阶段、退出码和产物摘要。独立核验使用报告、原始专窗记录和首击前封存的 binding_sha256，不能以事后重算值代替。该本机只读封存不防同账户恶意重写，也不产生独立应用侧动作证据。

纯替身测试不创建进程、不连接工位。

```sh
nice -n 19 sim/.venv/bin/python -B -m unittest -v runner.test_nero_supervisor
```

## 旧版独立工位协议与联验记录

仅用于获准后的独占联调。工位和专窗是两个进程，均由可信启动器管理。**当前仅做合成回环检查，未运行此入口的真实物理或专窗。** 固定 a02 的 cube，来源始终为 unverified，无来源切换、未见题、自动选点或计分。

已核对入口 `3c332df` 与页面 `245c689` 的协议。固定复现时，将同一提交中 `runner/nero_interactive.py` 的 FILES 清单 17 项及 `research/nero.sha256` 归档到项目内新目录。按相对路径复制原厂 `research/work/grip8e1/a/mujoco/agilex_arm/agilex_nero` 实体文件和 `sim/out/feed_arrival/a02` 下的 `plan.json`、`cube/scene.xml`。前后核对所有输入摘要，确保快照内 `runner/out` 可写。清除 PYTHONPATH，设 PYTHONNOUSERSITE=1，工作目录切到快照根，将下方解释器换成原项目虚拟环境解释器的绝对路径。

以独立标准输入、输出和错误管道启动下列工位。不要用会等待工位退出的命令替换来取端口。

```sh
nice -n 19 env OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 VECLIB_MAXIMUM_THREADS=1 MKL_NUM_THREADS=1 sim/.venv/bin/python -B -m runner.nero_interactive --ready-timeout 30 --think 180 --result-hold 20
```

1. 启动器保持工位 stdin 写端打开，不输入动作。只读 stdout 首行十进制端口，校验范围 1 至 65535。诊断走 stderr，须独立排空。按 [Swift Host 说明](../cockpit/native/README.md) 将该端口作为唯一参数传给同一次启动的 `cockpit/native/out/panel`，不用审计模式。禁止探测根页面或在第二个浏览器打开，第二次根请求视为接管。
2. 端口发出后等待 1 至 60 秒，默认 30 秒。工位先构建模型，须成功交付一次根页面和带会话标识的首个 `/state` 才开始步进。等待首拍时 `waiting=true`、`frame=0`。状态中的 step 是已记录积分步，照片时间另见 t_sim。页面每 500 ms 取状态，心跳中断达 2 秒即锁停，恢复连接不恢复权限。
3. 首拍发布后思考时限 1 至 180 秒，默认 180 秒。必须交付同帧 RGB、深度原始像素并取得最新 ack，页面才允许选择。无推荐点。操作者自行点选、确认、提交一次动作。等待期间物理持续按 2 ms 调度，沿用下文的滞后守卫。动作出队重新触发，须连续静止、同点复核和起动前帧龄不超过 5 秒。旧命令、失联和急停不重试。未选件到期记 no_selection，其他超时记 timeout 或 ready_timeout。
4. 结束后停止步进，只读保留 1 至 60 秒，默认 20 秒。保持专窗和控制管直到工位自行关闭服务，启动器等待工位封存退出后再收尾专窗。需要立即中止时，先向工位 stdin 写入 `takeover` 加换行或关闭写端，再等待其锁停、关闭服务并落盘。任何输入都按接管处理。窗口提前退出应及时关闭控制管。只读期提前失联或接管也记失败，保留此前终态。正常应用等待有时限，存档压缩和磁盘写入另计，强制杀进程可能留下不完整证据。

每次新建 `runner/out/interactive-时间戳`。除下文轨迹和图像外，report.json 的 session、timeline、receipts、heartbeat_ns、terminal、status 和 close_reason 分别记录会话、页面收发、回执、心跳、动作终态、最终状态和关闭异常。用同一会话下的帧号、操作 ID 和 ack 关联请求与回执。时间线以工位单调纳秒为准，页面送达只表示 HTTP 响应已写出，不证明已显示或由谁操作。没有系统输入事件。仅 reviewed、回执送达、未发生后续故障且源码核对一致时正常退出，物理结果仍待独立核验。

无操作联验可预登记 `--ready-timeout 30 --think 10 --result-hold 5`。客户端须持续轮询至工位关服。预期终态 no_selection、退出码 1、receipts 为空、first_control 为 null。若提早退出而收到 signal_lost 或 eof，应另记失败原因。

### 首次无输入离屏失联

专窗方已用 `1ff90dc` 做过上述联验。原包位于 `cockpit/native/out/observe-5010d40f/snapshot/runner/out/interactive-1797502840102301000`。本轮只读核对了报告及所列文件摘要，报告 SHA-256 为 `ac0438e391bd59156ae52c49f35f828d9a42c668e33c83326099059875d92e3d`。

共收到 10 次心跳，首拍前后各 5 次，最大相邻间隔 1094.432 ms。最后心跳为单调时钟 464679501488333 ns，锁停为 464681502681625 ns，间隔 2001.193 ms。此时距首拍发布仅 5.725 s，故先触发 2 秒失联守卫，未满 10 秒等待上限。终态 signal_lost，4354 步，滞后峰值 170.863 ms，未触发时钟守卫。无操作回执、无首控。工位关服记录为 464681524423791 ns，锁停会提前结束只读保持。专窗方记录工位退出码 1、专窗退出码 0，未记录精确进程退出时刻。单看退出码不能判定未选件。

旧包没有页面定时器或连接入站记录。末次心跳之后，无法区分轮询降频、请求未到或服务端阻塞。保留原始失败。以下诊断仅用于后续新包，未对旧包补写。

### 页面请求与独立核对

`c3aa9ba` 含页面 `7dba29e`。旧实现以回执 point 覆盖原值，且遗漏没有 ID 的拒绝。新实现把原始参数、控制决定和执行分开记录。服务端仍按原六键、会话、帧、ack、允许动作、连续静止、重拍、心跳和急停联锁决定能否执行。映射缺失或不符不能放宽这些检查，也不阻止急停。

- `timeline.command` 按进入命令处理的顺序分配 attempt，从 1 开始。command 保留六键合法字段及原始整数点对，含越界点，不从回执推算。无关字段、非法类型和任意文本不落盘。observed_ack、frame 是决定时的工位版本；reply 是即时决定，拒绝或重放即使没有回执序号也会留下记录。网关解析前拒绝另记 http_rejected，保留方法、状态和时刻，不保留正文或首部。
- `queued` 只表示受理。report.request_attempt 关联出队请求。实际完成首次施控步才写 execution，列出操作 ID、attempt、重拍帧、复核点、首控步和单调时间。timeline.outcome 关联首次受理的 attempt 和最终 receipts 序号，后续同 ID 重放不能替换原受理。terminal 与最终 status、close_reason 分开核对。
- `received_ns` 和 `sampled_ns` 是命令入口锁前的两次 time.monotonic_ns，中间的 uptime_ns 直接采自 CLOCK_UPTIME_RAW。夹取超过 1 ms 不匹配。事件 ns 是记账时间。click.at_ms 是页面 event.timeStamp，不能直接减原生纳秒。只有同会话、同帧、同 ack、未重用 ID、顺序及时间递增、目标和几何一致时才标 mapping=matched。该标记不证明受理、来源或操作成功。
- 仅保留本页有界点击诊断。client 与 rect 是 CSS 像素，左上为原点。视口要求零偏移、等比 1。原生边缘须由独立方核对同尺寸视口、边缘先后、抬起至工位接收在 0 至 2 秒内，以及最多 1 CSS 像素加量化误差。原生 16 位会话与页面 32 位会话不同，缺首击前独立绑定、缺边缘或顺序不唯一均不能认定来源。本轮没有建立真实绑定通道。
- `transport` 与 `timeline` 各限 4096 行，超限锁停。connection 的 accepted_ns 为网关处理连接起点，poll 的 started_ns 为 GET 处理起点，按 accepted_ns 对应 timeline.state 的响应完成时间 ns。页面只在已有状态请求中携带 X-Nero-Poll，记页面相对毫秒、可见性和前次请求阶段。无下一次请求时末次客户端阶段未知。合法状态请求才计心跳，诊断数据本身不续时。未增设轮询或修改 500 ms 轮询周期及 2 秒守卫。

纯测命令只使用合成观测和临时本机回环服务。

```sh
nice -n 19 env OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 VECLIB_MAXIMUM_THREADS=1 sim/.venv/bin/python -B -m unittest -v runner.test_nero_interactive
```

## 已有脚本入口

仅在获得独占时段、已有 a02 登记和厂家模型资产的项目根目录执行。每次运行须独立登记。下方命令已用于一次 `cube` 实测，请勿重复执行来替换失败。

```sh
nice -n 19 env OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 VECLIB_MAXIMUM_THREADS=1 MKL_NUM_THREADS=1 sim/.venv/bin/python -B -m runner.nero_station --case cube
```

无窗口合成检查可单独执行。

```sh
nice -n 19 env OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 VECLIB_MAXIMUM_THREADS=1 sim/.venv/bin/python -B -m unittest -v runner.test_nero_station
```

入口校验 a02 计划、场景 XML 和原厂清单。可选场景为 `cube offset edge pair large`，仅覆盖登记子集，未验证软袋和全部随机来料。每次新建 `runner/out/nero-时间戳`，增量预算 300 MiB。退出码非零时保留现场，不重置光幕或再次发起抓取。

## 控制与证据

工位独占物理，整面带运动进料，每 5 步采集 231 列光幕。停止触发时几何步 k 与积分后触发步 k+1 相差 2 ms。独立脚本只接收本机环回端口，经页面同源接口取公开图、状态和回执，按深度预览定位。点选经 select_ramp 和单爪 review，确认仅表达意向。动作排队后须新拍同点复核、连续静止、求解成功且心跳有效才可开始。脚本身份未证实，未接入人工、Skydive 或评分。进程分离不提供同账户文件隔离。

- `client.jsonl` 记录所见图摘要、点击、命令和回执。按动作 ID 关联受理与终态。
- `shotN.json`、`shotN.npz`、`shotN-*.png` 保留触发、实际图及公开预览。光幕原值在 `trace.npz`，回执在 `receipts.json`。
- `intent.json`、`scene.xml`、`trace.npz`、`report.json` 仅供工位侧核查。轨迹按步保存实际控制、带速、步前状态、力和有序接触，另录积分后终态。回执送达仅说明协议完成。

## 首例失败记录

入口版本 `da81fbe`，原包 `runner/out/nero-1797501394473930000` 共 45,798,186 字节。报告 SHA-256 为 `2a767c2df7490145691c32bfe13c2b96f4a9e15cc6f462b120e065265b616ad4`。依赖当时仍在修改，未冻结。离屏深度精度受 ARB_clip_control 不可用限制。

| 事件 | 相对点击墙钟 | 仿真记录 |
|---|---:|---|
| 制动、带速归零 | 未记录 | 步 780、1030 |
| 首拍 | −243.448 ms | 步 1405/1406，2.812 s |
| 点击 [639,406] | 0 ms | 点击瞬间步号未知 |
| 选择回执、确认回执 | 22.262、23.422 ms | 无运动 |
| pick_place 发送、受理 | 23.931、24.171 ms | 出队步 1441 |
| 复拍 | 26.571 ms | 步 1445/1446，2.892 s |
| 左臂首次施控 | 未记录 | 步 1446 |
| 末拍 | 3026.128 ms | 步 16695/16696，33.392 s |
| failed/review_rejected | 3151.240 ms | 原光幕锁存 lost |

动作 ID 为 `1cecd7eb8035c32f454d46c0334ae87f`，点击基准为单调时钟 463227015739166 ns。首版缺受理瞬间仿真时间、实际首末控墙钟、逐步滞后、心跳序列及独立 final_ctrl。轨迹结束后未通过复核，不据此判定物理成功或实时性能。

## 次版边界

`9adc2c2` 以单调时钟按 2 ms 调度，等候指令也推进，每 5 步检查队列。没有暂停和跳步。排队超过 2 秒拒绝，等待命令限 10 秒，新拍超过 5 秒不得起动，运动中失联 2 秒停止。瞬时滞后超过 500 ms 或持续 250 ms 超过 250 ms 预算触发 clock_lag。同步拍摄、编码与规划计入滞后。

新增 sources.npz 保存清单内源码，导入前后及结束核对，变动不可认证。新增 wall_ns、首末控时间、末步结束时间、心跳和独立 final_ctrl。仅通过八项合成测试，尚未动态验证。

## 一倍时钟实测与仅复看

版本 `9ebe9e0` 保留首例单爪规划和动作，接入 p02 的 ReturnWatch。首个 rest 采样后显式请求复看，末拍几何步须等于请求步加五倍后续采样数，绑定会话、原动作、同点与触发号。轨迹结束与复看结论分别记录。复看后仍锁存 lost，不授权再抓或走带。

本机固定归档 `runner/out/nero-1x-9ebe9e0` 含提交源码、原厂资产副本和 a02 输入。预登记 `prereg.txt` 的 SHA-256 为 `aeb1230a34ef1c53b31afe6640ec5b05d4f9e808fa67ac79af6af6b73293a6a8`。该目录下 `runner/out/nero-1797502082928871000/report.json` 的 SHA-256 为 `adb4fa729d9beb89fb66c74450cce5c0acae641dc42d15c291b8a9c1bcb4e600`。53 个输入前后摘要一致，包内 17 份项目源码逐字节与归档一致，报告列出的产物摘要及脚本所见两张 PNG 均已核对。总增量约 91 MiB。仅一次开发脚本，未重试。沿用本机解释器，未冻结操作系统和第三方二进制。仍有 ARB_clip_control 深度精度警告。

命令 `2b5c7a267a329740c0e4b8555c25d331` 使用与首例相同的公开像素 [639,406]。脚本收到两张图后保持心跳 6.151 秒再选点，首帧此时已过 5 秒。243 次状态心跳最大间隔 161.181 ms。

| 事件 | 物理步 | 相对点选墙钟 |
|---|---:|---:|
| 首拍，原光幕 stopped | 1405/1406 | −6397.287 ms |
| pick_place 发出、受理 | 无精确步号 | 23.604、23.832 ms |
| 出队 | 4621 | 32.640 ms |
| 重拍，连续静止复核 | 4625/4626 | 42.601 ms |
| 左臂首控 | 4626 | 219.863 ms |
| 末控 | 19875 | 30542.118 ms |
| 末拍，原光幕 lost | 19875/19876 | 30545.757 ms |
| done/reviewed | 轨迹结束后 | 30725.227 ms |

点选基准为单调时钟 463924239136750 ns。步 8860 失去遮挡，15255 重见，19630 请求复看，之后采样 49 次。末帧同点视觉和独立光幕仅支持复看，物理结果未独立评定，来源未证实，不计分。

从起步到末次积分共 19876 步，仿真 39.752 s，墙钟 39.753170 s。步间仿真时间为 2 ms，墙钟严格递增。保留 3976 组双向 231 列光幕和 113561 条接触记录。无暂停或跳步，峰值调度滞后 190.971 ms 位于步 1406，实际步前记录滞后 190.978 ms。未触发守卫。末拍与归档发生在末步之后，不计入步进峰值。

| 阶段 | 离屏渲染 ms | 感知和打包 ms | 原包及预览写入 ms | 面板发布或核验 ms | 其他实测 ms |
|---|---:|---:|---:|---:|---|
| 首拍 | 151.962 | 6.808 | 1.074 | 18.790 | 起步前构建工位 266.459 |
| 出队重拍 | 102.659 | 6.797 | 1.311 | 33.989 | 规划 31.950 |
| 释放后末拍 | 129.540 | 6.976 | 1.183 | 25.421 | 独立视觉复看 12.615 |

表中只列计时区间。首拍后建立回环服务、启动客户端进程和调度等未单独计时，不能将峰值全部归因于渲染。逐步起止见 `trace.npz` 的 `wall_ns`、`end_ns`，分项见 `report.json` 的 `clock.spans`。
