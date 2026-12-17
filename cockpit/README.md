# cockpit：本地中文操作台与技能执行桥

本目录提供四样东西：一个只监听 127.0.0.1 的网页操作台，一个在后台连续运行真实 MuJoCo 工位并执行技能的桥，一个走同一 HTTP 接口、在独立进程里运行的程序化基线，以及统一的批次接口。

只做合成仿真，不接真机，不启动 Skydive。

日期 2026-12-17。本机（Mac）只跑过两个 3 件开发批次。按协调者指令，Mac 已停止全部仿真，剩余实测改到 PC 上做，见第 7 节。

## 1. 文件与角色

| 文件 | 作用 | 门禁角色 |
|---|---|---|
| `protocol.py` | 协议 v1：命令精确字段、拒收原因、观测白名单 `check_obs`，只用标准库 | policy |
| `server.py` | HTTP 网关，只持有五个回调：observe、frame、submit、beat、set_view；没有调试、文件、分数或真值端点 | policy |
| `baseline.py` | 程序化基线，独立进程。像浏览器一样从页面取会话挑战，再走 `/api/state`、`/api/frame`、`/api/cmd` | policy |
| `station.py` | 唯一持有 `Sim` 的桥。负责物理线程、技能线程、渲染线程、解码进程、日志、`run_batch` 和 `main` | plant |
| `web/` | 页面、脚本、样式 | Biome、html-validate |
| `e2e.mjs`、`package.json` | 无头浏览器流程，用 playwright-core 1.66.0，装在 `cockpit/node_modules`（已忽略） | Biome |
| `test_protocol.py`、`test_server.py` | 不起仿真的测试，16 项 | policy |
| `test_station.py` | 真实工位场景与反例 | audit，待门禁作者登记 |

## 2. 启动

在仓库根目录执行：

```sh
# Mac/Linux
sim/.venv/bin/python cockpit/station.py                         # 3 件开发集，浏览器打开 http://127.0.0.1:8790/
sim/.venv/bin/python cockpit/station.py --station-input evaluation/<批>/station_input.json --routes evaluation/<批>/routes.json \
  --source unverified --heartbeat 1.0 --register-sha256 <台账哈希> --seed-sha256 <种子哈希>
sim/.venv/bin/python cockpit/baseline.py http://127.0.0.1:8790/ --items 3      # 另开终端；站点用 --source script 启动

# Windows（原生 x64，Python 3.12）
sim\.venv\Scripts\python.exe cockpit\station.py
sim\.venv\Scripts\python.exe cockpit\baseline.py http://127.0.0.1:8790/ --items 3
```

- 默认端口是 8790。本机 8765 已被别的服务占用。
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
| `place` | `arm`，`outlet` ∈ A/B/C/D/Q |
| `grip` | `opening_mm` |
| `rotate` | `deg` = ±90 |
| `jog` | `arm`，`dx_mm`、`dy_mm`、`dz_mm`，各 ≤50 |
| `home` | `arm` |
| `release`、`scan`、`handover`、`flip`、`item_done`、`estop`、`reset` | 无 |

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

技能失败只给物理原因，例如：

- `no_seal kPa=[…]`：吸盘没吸住，附真空读数。
- `left_not_holding`：左臂没有持件。
- `right_arm_cannot_reach_outlet`：右臂只能放 C、D、Q。
- `estop`：被急停打断。

### 不提示答案

A、B、C、D 和隔离 Q 在任何状态下都并列显示，顺序、样式和可点性都不变。选错出口就真的送错，网关和页面都不做判断。

路由表全文公开，和扫码原文并列显示。码只来自扫码相机实际渲染的像素，经 `perception/decoder.py` 解码，不回填，不猜码。

### 观测

`GET /api/state` 返回的字段集合见 `protocol.OBS`。返回前都过 `check_obs`，多一个、少一个字段或类型不对都会抛异常，所以 `success`、`expected_outlet`、`remaining` 这类字段加不进去。

### 换件

满足下面两个条件就开新件：止挡光电有件，第三段皮带停稳 0.2 s。

- `item_seq` 单调递增。`item_token` 取自 `os.urandom(16)`，和包裹身份无关。
- 件结束有三种方式：操作者点"完成本件"、单件超时、批次结束。
- 迟到的读码结果带原来的 `item_seq`，只写日志，不进新件的显示。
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

`station.run_batch(parcels, routes, out, port=0, source=..., realtime=1.0, heartbeat_s=None, item_timeout=180, batch_timeout=5400, seed_sha256=None, register_sha256=None, plant_hook=None, on_ready=None)`

- 返回 `batch.json` 的内容。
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

## 6. Mac 上的结果（开发集，脚本基线，非正式）

| 批次 | 内容 | 结果 |
|---|---|---|
| dev1 | 3 件，基线在技能执行与物理同线程的旧版上跑 | 3 件都经吸取、底扫、放置；1 件无标送 Q，2 件读码后送 C 和 A |
| dev2 | 3 件，技能已移到独立线程 | 同上 |

dev2 详情：

- 读码原文：第 1 件两台相机都是 none（无标），第 2、3 件 `scan_bottom` 为 ok。
- 单件仿真用时分别为 20.9 s、21.5 s 和 27.4 s。
- 两批都**无效**：dev1 滞后峰值 2.49 s，dev2 为 2.62 s。dev2 的最大单步间隔 1.0 s 出现在 t≈56.2–56.5 s：当时第 3 件已扫码完毕，没有技能在跑，而那次解码耗时 483 ms，是平时的 4 倍。
- 测量时机器负载均值在 60 到 85 之间，因此推断是整机过载加 GIL 争用，而不是技能规划造成的。之后已把解码移到独立进程，但还没有重新实测。
- 这两批的物理落点没有评分，只看了回执和读码。

性能量级，同样是高负载下测得：

| 项目 | 耗时 |
|---|---|
| 裸步进 | 约 45 µs/步 |
| 640×480 渲染 | 约 14 ms/帧 |
| 3840×2880 扫码帧解码 | 110–480 ms |
| 3 件的批次目录 | 约 136 MB，其中模型和网格约 100 MB |

## 7. 待在 PC 上执行

以下都没有在本机运行。运行前请先把 `sim/.venv` 建好（`uv sync --project sim`）。

```bat
REM 1 无仿真测试（Mac 上已通过）
sim\.venv\Scripts\python.exe -m unittest discover -s cockpit -p "test_p*.py" -t cockpit
sim\.venv\Scripts\python.exe -m unittest discover -s cockpit -p "test_se*.py" -t cockpit
REM 2 真实工位场景与反例（需要仿真，几分钟）
sim\.venv\Scripts\python.exe -m unittest -v cockpit\test_station.py
REM 3 一件真实工位加无头浏览器截图
sim\.venv\Scripts\python.exe cockpit\station.py --source script --out cockpit\out\batches\e2e1
cd cockpit && npm ci --ignore-scripts && set PLAYWRIGHT_BROWSERS_PATH=%CD%\out\browsers && npx playwright-core install chromium-headless-shell && node e2e.mjs http://127.0.0.1:8790/ out\e2e 3
REM 4 HTTP 基线三件，满负载实时检查（A4 的一部分）
sim\.venv\Scripts\python.exe cockpit\station.py --source script --out cockpit\out\batches\base1
sim\.venv\Scripts\python.exe cockpit\baseline.py http://127.0.0.1:8790/ --items 3
sim\.venv\Scripts\python.exe telemetry\reader.py cockpit\out\batches\base1\telemetry
```

Windows 上需要确认的几点：

- MuJoCo 在 Windows 上默认用 GLFW（WGL）建离屏上下文，而本桥在渲染线程里创建 Renderer。GLFW 文档要求在主线程建窗口，Win32 上通常也能在其他线程工作，但未验证。如果失败，就把 Renderer 的创建挪到 `start()` 里。
- 解码进程用 spawn 方式启动，`main` 已有 `__main__` 保护。
- Python 3.11 起，Windows 上 `time.sleep` 用高精度计时器，节拍对齐依赖这一点。

## 8. 真实缺口

- **没有无头浏览器截图。** `e2e.mjs` 已写好，语法和 Biome 检查通过，但从未运行。
- **`test_station.py` 从未运行**，场景里的断言可能需要调参。
- **没有有效批次。** 两个 Mac 批次都因滞后无效，满负载实时还没达标。
- **选点抓取的局限：**
  - 深度取自顶视深度图，从偏离中心的点吸取时，放置会有偏差。
  - handover 和右放需要量规长度，选点本身不提供长度；连续两件之间量规先进先出的对应关系没有做容错。
- **基线找件靠颜色。** 顶视灯光过曝，纸箱接近白色，阈值很脆，也没覆盖遮挡和异常件。
- **页面功能不全：** 不支持扫码帧缩略图回看，不能用侧扫相机单独扫侧面，没有"暂存"位。
- **失焦重连只测了 Station 层的心跳。** 浏览器后台标签被节流的情形，在无头模式下无法复现。
- **静态门禁拦不住进程内绕过。** 见第 5 节。
