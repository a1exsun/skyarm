# cockpit：本地中文操作台与技能执行桥

本目录提供四样东西：一个只监听 127.0.0.1 的网页操作台，一个在后台连续运行真实 MuJoCo 工位并执行技能的桥，一个走同一 HTTP 接口、在独立进程里运行的程序化基线，以及统一的批次接口。

只做合成仿真，不接真机，不启动 Skydive。

## 1. 文件与角色

| 文件 | 作用 | 门禁角色 |
|---|---|---|
| `protocol.py` | 协议 v1：命令精确字段、拒收原因、观测白名单 `check_obs`，只用标准库 | policy |
| `server.py` | HTTP 网关，只持有五个回调：observe、frame、submit、beat、set_view；没有调试、文件、分数或真值端点 | policy |
| `baseline.py` | 程序化基线，独立进程。像浏览器一样从页面取会话挑战，再走 `/api/state`、`/api/frame`、`/api/cmd` | policy |
| `picking.py` | 顶视深度、量规、复试偏置及承托确认 | policy |
| `station.py` | 唯一持有 `Sim` 的桥。负责物理线程、技能线程、渲染线程、解码进程、日志、`run_batch` 和 `main` | plant |
| `web/` | 页面、脚本、样式 | Biome、html-validate |
| `e2e.mjs`、`package.json` | 无头浏览器流程，用 playwright-core 1.66.0，装在 `cockpit/node_modules`（已忽略） | Biome |
| `test_protocol.py`、`test_server.py` | 不起仿真的协议和 HTTP 测试 | policy |
| `test_station.py` | 真实工位场景与反例 | audit |

## 2. 启动

### 本机单件开发窗口

在 Mac 仓库根目录显式运行下面的命令。需要 Google Chrome、Swift 和已安装依赖的 sim/.venv。

```sh
nice -n 15 sim/.venv/bin/python cockpit/station.py --window --port 0 --source unverified --idle-end 600 --item-timeout 180 --heartbeat 2 --result-hold 45
```

- `--window` 包含 `--single --standby`。工位只在 127.0.0.1 监听，系统分配端口。页面显示合成标记、32 位随机会话挑战码、声明来源和按件回执。挑战码与来源也记录在 ops.jsonl 首行。来源声明不能替代独立来源证据。
- `window.swift` 请求 macOS 后台新建独立 Chrome 实例，将一次性用户目录和 TMPDIR 放入已忽略的 cockpit/out，使用应用模式和全屏，禁用同步和扩展。代理例外只放行本次环回端口，其他地址指向不可用代理。此配置不能代替操作系统网络隔离。无远程调试参数，也不接入 Playwright。
- 点击「启动进料」后等待止挡有件。顶视图选点，换抓用偏航 0°、箱中心下方约 15 个原图像素。吸取后等待回执，逐面扫码，按原文自行查表并选择出口。需要翻面时先左右交接，再翻面并交回左臂，重新扫码。放置、归位后点「完成本件」。失联急停后须复位并重看画面。
- 600 秒内没有进件则退出。单件从止挡开件计时，正常完成后保留约 3 秒末次回执，180 秒超时触发停机。可选的 `--result-hold 45` 在轨迹关闭后只读显示指令、扫码原文和回执 45 秒，再停服。该时间不计入物理时钟。辅助进程收到管道关闭后请求退出独立实例，实例退出后删除其临时目录。专用窗口不会在挑战失效后自动转入下段。一次实测自动退出后临时目录残留，已经单独清理。新版在删除前校验本次目录的设备号、inode 和目录类型，失败有界重试并报错，待实窗验证。
- 上述命令可选加 `--ax-reply`。仅在已录制的单件开发窗口正常结束、封存且禁用操作后提供「本地答复内容」。依次输入 8 位小写十六进制短码、SA 加 8 位数字的单号和一个出口字母，以单个空格分隔。点击「确认本地答复」后显示一次独立标题。页面没有期待值，只校验格式。答复不传回服务端，标签页只保存已确认标志，刷新不恢复原文或重新开放输入。45 秒计时不重置，来源仍为 `unverified`。
- 无窗口合成检查可运行 `node cockpit/test_reply.mjs` 和 `sim/.venv/bin/python -B -m unittest cockpit.test_station.Interlocks`。

### 多段复用

runner 在首段 ready 后用 `subprocess.Popen(["/usr/bin/swift", str(ROOT / "cockpit/window.swift"), str(port), "--segments"], stdin=subprocess.PIPE, cwd=ROOT)` 启动一次，末段后关 stdin 并 wait。中间各段共享同一端口，允许因挑战码失效重新加载。每段独立记录，禁止复用前段命令。分段不启用单件结束页。

### 固定承托构型和连续工位

`run_batch(support=True)` 为整批安装双叉，省略参数保留无叉版。工位将同一布尔值传给 `Sim`，在 `session.sim_kwargs.support` 留档。物理构型由注册计划固定。界面无切换开关，不能根据当前件或读码改变构型。

- 带叉取件使用零偏航。测高低于 26 mm 时，点中顶面后按「量规纠偏吸取」，使用经深度复核的量规中心，偏置为零。此时直接点吸、非零偏航和偏移重试都不执行。两个外展轴各伸出 51 mm，空间不足时停机。其余件保持收拢。
- 传感器区显示 `support.stage`、双叉法向力 `loads_n` 和五轴位置 `position_mm`，依次为 X、Y、Z、外展 A、外展 B。取件时核对承载事件和外展位置。退叉后五轴误差均须小于 0.4 mm，双叉载荷之和不超过 0.1 N。底扫前再次确认退叉。
- 正常件收到 `held support=clear` 后继续找标。失压后必须有承载、接管、关阀、重启真空、复吸压力、持件与退叉确认。仅收到 `quarantine_required support=recovered` 成功回执时，带叉基线才跳过扫码直送 Q。真实掉件、未确认承载或复吸失败均停机。手动仍可选择所有出口，指令与结果照常记录。
- `line=None` 使用原开发工位。`line="continuous30_v1"` 要求一次载入 30 件，由 `scene.check_line_layout` 核对布局，全程同一模型、时钟、挑战码和读码台账。拒绝导入前段指令或读码、待命、非实时、无记录和单件回复页选项。连续版在 `session.line` 与 `session.sim_kwargs.line` 登记同一标识。
- 末件关件后保留原有 3 秒回执窗口。连续版还会逐物理步检查五路 `outlet_stopped`，全部明确停稳满 0.5 秒仿真时间才可正常结束。缺读、重新运动或急停都会打断计时。末次连续停稳时长写入 `batch.json` 的 `outlet_still_s`。

### 只启动服务

```sh
nice -n 15 sim/.venv/bin/python cockpit/station.py --single --standby --heartbeat 2 --port 8790
# 分段输入需已生成 pos，每段单独运行，公开路由为单号到出口的映射
nice -n 15 sim/.venv/bin/python cockpit/station.py --station-input SEGMENT/input.json --routes DATA/routes.json --source script
```

- 省略单件选项和外部输入时启动三件开发集。普通页面在分段网关返回 bad_session 时重新加载，旧选点、回执及命令不会重发。
- 批次目录默认在 `cockpit/out/batches/<时间>/`，目标目录已存在时拒绝写入。
- 浏览器在页面顶部留了 64 px 空白，供 Skydive 浮层使用。

启动参数：

| 参数 | 含义 |
|---|---|
| `--source` | 来源标记，取值 unverified、script、skydive、human、oracle_truth、fixture，默认 `unverified`。浏览器发来的点击一律按未验证处理，页面不能自称来源。评分只承认登记过的来源，`unverified` 批次判为无效。程序化基线和脚本联测用 `script` |
| `--heartbeat S` | 网页超过 S 秒没有轮询就安全停。人和 Skydive 操作时建议设 1.0 |
| `--item-timeout` | 单件超时，默认 180 s |
| `--no-record` | 不录 telemetry，只用于调试 |

调试暂停只能在 Python 里调 `Station.pause(True)`，页面上没有这个按钮。暂停过的批次在 `batch.json` 里标 `clock=paused`、`valid=false`，不得报节拍。

## 3. 对接接口 v1

### 命令

命令从浏览器或基线发到 `POST /api/cmd`，字段必须精确匹配：

```json
{"v":1,"session":"<32 位 hex>","cmd_id":"c-...","item_seq":3,"frame_id":812,"skill":"place","args":{"arm":"left","outlet":"Q"},"client_ms":1734400000000}
```

技能与参数：

| 技能 | 参数 |
|---|---|
| `pick` | `cam=top`，`u`、`v` ∈ [0,1]，`yaw_deg` |
| `pick_aligned` | `cam=top`，`u`、`v` ∈ [0,1]，量规纠偏，固定偏航 0° |
| `place` | `arm`，`outlet` ∈ A/B/C/D/Q |
| `grip` | `opening_mm` |
| `rotate` | `deg` = ±90 |
| `jog` | `arm`，`dx_mm`、`dy_mm`、`dz_mm`，各 ≤50 |
| `home` | `arm` |
| `scan` | `yaw_deg` = 0、90、180、−90 |
| `start`、`release`、`handover`、`flip`、`item_done`、`estop`、`reset` | 无 |

拒收原因：

- `unknown_field`、`missing_field`、`bad_version`、`bad_session`、`bad_type`、`out_of_range`、`unknown_skill`：消息本身不合格。
- `duplicate`：`cmd_id` 重复，比如重复点击或重放。
- `wrong_item`：`item_seq` 不是当前件。
- `unknown_frame`：帧号不存在，或在急停复位时已作废。
- `frame_from_other_item`：所见帧来自别的件。
- `stale_frame`：所见帧比当前早 1.0 s 以上（仿真时间）。
- `estop_active`、`no_open_item`、`queue_full`：急停中、当前没有开着的件、队列已满。

急停从不因为画面过期被拒。

### 回执

回执的 `status` 取 rejected、queued、running、done、failed、dropped。件结束时，这件排队中的命令一律 dropped，`reason=item_closed`，不会跨件执行。

终态保留本件最近六条，格式为 `#<ops.seq> <cmd_id末8位> <skill> <status>`。挑战码是独立文本节点。回执表明技能执行情况，不能据此推断实物落点。

技能失败只给物理原因，例如：

- `no_seal kPa=[…]`：吸盘没吸住，附真空读数。
- `left_not_holding`：左臂没有持件。
- `right_arm_cannot_reach_outlet`：右臂只能放 C、D、Q。
- `estop`：被急停打断。
- `handover_height_mm`、`handover_length_mm`、`handover_clearance_mm` 表示测高超过 130 mm、测长低于 200 mm 或指尖余量不足 10 mm。动作前即拒绝，保持左吸与原姿态。

### 不提示答案

A、B、C、D 和隔离 Q 在任何状态下都并列显示，顺序、样式和可点性都不变。选错出口就真的送错，网关和页面都不做判断。

路由表全文公开，和扫码原文并列显示。码只来自扫码相机实际渲染的像素，经 `perception/decoder.py` 解码，不回填，不猜码。

### 观测

`GET /api/state` 返回的字段集合见 `protocol.OBS`。返回前都过 `check_obs`，多一个、少一个字段或类型不对都会抛异常，所以 `success`、`expected_outlet`、`remaining` 这类字段加不进去。

### 换件

止挡光电有件且第三段皮带停稳 0.2 s 后开件。上件必须先离开过止挡，上一技能必须已结束。

- `item_seq` 单调递增。`item_token` 取自 `os.urandom(16)`，和包裹身份无关。
- 完成本件要求本件止挡曾经释放、放置成功、两臂均未持件且无报警。次件已抵达不会抹掉离开沿。超时、掉件或量规故障停段，批次收尾记录不代表完成。
- 点选与纠偏都用止挡距离、侧隙和校准顶视深度复核最靠近止挡的连续顶面。深度在取件时按帧加入假定标准差 0.5 mm 的噪声。量规缺失、长度超过 350 mm、长高差分别超过 10 mm 或 4 mm、分界不清均禁止下降。
- 仅纠偏取件收到部分杯未密封、已垂直退让的回执，且关阀前压力分布、泄压、回原位和止挡复核通过，才可用新帧重新定位并偏移 8 mm 试一次。泄压后的零读数不能证明泄漏原因。第二次失败停段。升程失压仅接受底层确认安全回落并复抓成功的 `quarantine_required`，脚本直接左吸送 Q。
- 迟到的读码结果带原来的 `item_seq`，只写日志，不进新件的显示。
- `prior_codes` 是本批前件公开过的非空扫码原文，排序去重，同件多帧不计重复。仅开放件的 `observe` 首次发布扫码帧时写入 `scan_public`，按 `item_seq` 和 `frame_id` 关联 `decode.texts`。这是生成观测的记录，不能证明人眼看见。runner 从本批已结束段重建台账，传给 `run_batch(prior_codes=...)` 并在 `session.prior_codes` 留档。新批从空集合开始。
- 页面将同码记录置顶，保留全部出口。路由脚本对跨件重复送 Q，固定出口负对照仍按指定出口投放。
- 同一件多面读码时，每帧原样保留，冲突不合并、不覆盖。

### 批次目录

| 文件 | 内容 |
|---|---|
| `telemetry/` | Recorder 包，telemetry 部分已在 REPORT 中验证 |
| `ops.jsonl` | 操作日志，见下 |
| `frames/` | 扫码帧原始 PNG，3840×2880，文件名含 `frame_id` |
| `batch.json` | 批次摘要，最后写入 |

`telemetry/events.jsonl` 里另记这些 `mode` 事件：`batch` start（含 `register_sha256` 和会话挑战）和 end，`item` start 和 end。

`ops.jsonl` 的每一行都带上一行的 SHA-256。行的种类如下：

- `session`：会话挑战、来源、时钟、`register_sha256`、`seed_sha256`、公开路由表。
- `gateway`、`item_start`、`command`：命令行原样记录，只去掉 `session` 字段，并附上来源、步号和仿真时间。
- `receipt`。
- `decode`：`step`、`width`、`height`、`status`、`texts`、`codes`、`errors`、`png`、`png_sha256`。
- `item_end`、`estop`、`reset`、`lag`。
- `end`：`telemetry/manifest.json` 的 SHA-256。

`batch.json` 记录来源、时钟、实时倍率、`valid`、滞后峰值、停带和暂停时长、急停次数、步数，以及 ops 的行数和哈希。它不含真值、分数或节拍。

### 批次接口

`station.run_batch(parcels, routes, out, port=0, source=..., realtime=1.0, heartbeat_s=None, item_timeout=180, batch_timeout=5400, seed_sha256=None, register_sha256=None, plant_hook=None, on_ready=None, seen_cmd_ids=(), standby=False, result_hold_s=0.0)`

- 返回 `batch.json` 的内容。runner 每段传入先前各段的 seen_cmd_ids，使用新挑战和独立批次目录。
- `plant_hook(sim)` 在每个物理步的回调末尾调用，也就是下一步控制器写入之前。它由评分方提供，用于注入漏气和断气。
- 包裹名原样用作 MuJoCo body 名。
- `load_input(station_input.json)` 只读几何、质量、摩擦和面单图像，不读路由。

## 4. 线程与时钟

| 线程 | 工作 |
|---|---|
| physics | 连续步进，按 `t0 + step·dt` 对齐墙钟。不丢仿真时间，落后只计入滞后 |
| skills | 一次执行一个技能。技能调 `sim.step` 时只是等物理线程走完相应步数，所以 IK 规划和思考时间都计入仿真时间，等待期间手臂保持最后的目标 |
| render | 10 Hz。在步边界用 `mj_copyData` 拷到私有 MjData，再做 `mj_kinematics` 和 `mj_camlight`，渲染顶视、顶视深度和所选视角，输出 640×480 JPEG。不在活的 `d` 上刷新运动学 |
| 解码进程 | 3840×2880 扫码帧的解码和 PNG 编码放在独立进程里，避开物理线程的 GIL |

- 滞后守卫：落后超过 0.25 s 且持续 0.25 s，或者瞬时超过 0.5 s，本批 `valid=false`。批次照常跑完，结果如实写入。
- 急停：物理线程触发 `sim.trigger_estop()`，技能线程在下一次等步时退出，并作废它在急停后设置的轨迹。真空和夹爪保持不动，时钟继续走。
- 复位：清空急停前的所有帧号，操作者必须看到新画面后再下令。
- 失联：开了 `--heartbeat` 时，网页超过设定秒数没有轮询，就按 `link_lost` 安全停。

## 5. 安全与隔离

- 网关只绑定 127.0.0.1，所有 `/api/*` 都检查以下几项：
  - Host 必须是 `127.0.0.1:端口` 或 `localhost:端口`，用来防 DNS 重绑定。
  - `X-Cockpit-Session` 必须等于会话挑战。挑战只写在页面里，跨站页面读不到。
  - `Sec-Fetch-Site` 若有，必须是 same-origin 或 none。
- POST 另外要求：Content-Type 为 JSON，Origin 同源，正文 ≤8 KiB。
- 响应头带 no-store、nosniff、CSP（禁止被嵌入）和 `Referrer-Policy: no-referrer`。
- 页面上解码出的文本一律用 `textContent` 显示，不走 innerHTML。
- **进程内可绕过的边界**：server 和 Station 在同一进程，Python 代码可以经 `submit.__self__.sim` 拿到 Sim。静态规则拦不住这条路径，已记入 docs/checks.md。
  - 浏览器和正式基线只经 HTTP 访问，碰不到它。
  - `test_station.py` 里的 `Op` 类直接调用 Station，只用于测试，不得计入基线成绩。

## 6. 串行短测

在当前目录的上一级运行。每次只启动一个工位。

纯逻辑检查可独立运行，不构造物理模型。

```sh
nice -n 15 sim/.venv/bin/python -B -m unittest cockpit.test_station.Interlocks cockpit.test_protocol
nice -n 15 sim/.venv/bin/python -IB runner/test_batch.py -v SupportConfig
```

以下联合测试需要另行安排物理窗口。分段冒烟只验证启动、交接和停机。连续开发批次须待模拟器、注册和评分均支持该布局后再运行。去掉 `--support` 可测无叉对照。

```sh
nice -n 15 sim/.venv/bin/python -IB runner/batch.py smoke --support
nice -n 15 sim/.venv/bin/python -IB runner/batch.py run --line continuous30_v1 --support
```

单件联测可在以下脚本工位启动命令末尾加 `--support`，使用 HTTP 基线验证取件、退叉和底扫。

```sh
nice -n 15 sim/.venv/bin/python -m unittest -v cockpit.test_protocol cockpit.test_server cockpit.test_station
# 另起一轮，仅选下面两个客户端中的一个，在脚本工位启动后运行
nice -n 15 sim/.venv/bin/python cockpit/station.py --single --standby --source script --port 18790 --heartbeat 2
# 客户端一，HTTP 基线
nice -n 15 sim/.venv/bin/python cockpit/baseline.py http://127.0.0.1:18790/ --items 1
# 客户端二，1600×900 无头截图，需 cockpit/node_modules 及可用 Chromium
CHROME_PATH='/Applications/Google Chrome.app/Contents/MacOS/Google Chrome' nice -n 15 node cockpit/e2e.mjs http://127.0.0.1:18790/ cockpit/out/e2e-local 1
```

基线按顶视图暖棕色区域及止挡方向选点，深度、测长和止挡距离用于计算偏置。四个朝向分别采集底扫和侧扫，全部无读数才尝试交接翻面。尺寸或偏置超过交接边界时保留左吸并送 Q。固定出口负对照 `--mode fixed:A` 直接投放，不用于找标能力评测。冲突、破损、表外或翻面后仍无读数按 Q 处理。掉件、无安全持件或交接失败时停机。不同光照、遮挡和材质下的选点仍可能失败。无头脚本只验单件底扫交互，不能替代四向基线。

2026-12-17 的 Mac 开发短测中，macbase1 的 210 mm 箱吸取偏置为 −24 mm，四次扫码后送 A，时钟峰值滞后 64 ms，急停 0 次。旧版 dev1 和 dev2 的峰值滞后分别为 2.49 和 2.62 秒，两批无效。当前解码和 PNG 编码在独立进程中执行，初态记录移至物理线程启动前。另一次短箱实测 macflip6 完成侧吸、翻面和顶标扫码。macui2 的六张截图均为 1600×900，峰值滞后 144 ms。上述调试数据不含独立评分和完整实时验收。要测结束页，可在脚本单件服务上加 `--result-hold 45` 并在无头客户端设置 `EXPECT_HISTORY=1`。

## 7. C5 大箱顶面冲突检查设计（尚未实现）

现有脚本仅在底面与侧面均未读到码时翻面。不能翻面的大箱可能在顶面另有冲突码。下述方案仅经过光学估算和接口讨论，尚未用真实触发帧验证。

1. 保留定位相机。在吸取前，止挡和侧隙稳定、量规与深度互证、吸具退出视野后，用独立顶扫相机采集当前物理步的原生 RGB 帧。候选几何为 3840×2880、垂直视场 20°、向下看、画面上方沿 +Y，长边沿输送带，光轴位于止挡上游 175 mm，镜头高出带面 1.05 m。箱高 10 mm 时，0.41 mm 窄条名义约 3.22 px。箱高 200 mm 时，覆盖约 400×300 mm。偏航、安装误差、止挡间隙与标签静区均须计入四角余量。定位画面裁切或放大不能补足采样密度。
2. 按校准和带噪深度定位止挡端连续顶面，排除相邻件。保留原图、图像摘要、件序号、触发号、步号、相机、曝光设置及所有候选角点和解码错误。检查顶部轮廓、遮挡、局部连片饱和与黑白调制度。反光时改变曝光再触发，保留两次结果。仍有遮挡、裁边或疑似未解码符号时标记证据不足。不能根据整帧亮度或单次 none 判为无标。
3. 四次转腕分别核对成功回执与同件、同触发、同一步的底侧双帧，等待全部帧解码。合并顶面与底侧各次读出的全部原文。同码多帧只算一个，异码即冲突，即使其中一个码能查到路由也不放行。缺面、错配、超时、冲突、损坏、未知或跨件重复由脚本送 Q。已有安全联锁优先。手动仍可选择任一出口，显示原始证据并记录选择。
4. 用真实触发的空白、同码、顶底异码、顶面双码、反光、边缘遮挡和邻件干扰样本校准质量阈值，加入丢帧、乱序和跨件迟到反例。只允许传感器、实拍像素和公开回执参与决策，禁止读取标签元数据、物体位姿、分割、故障计划或评分答案。
