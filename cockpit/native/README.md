# NERO 合成复看专窗

仅适用于 macOS 27 及以上（使用定位拒绝回调）。在本目录串行检查，仅执行 Checks，不运行 Host。

```sh
mkdir -p out
export TMPDIR="$PWD/out"
nice -n 15 xcrun swift-format lint --strict Audit.swift Checks.swift Host.swift Offscreen.swift
nice -n 15 xcrun swiftc -warnings-as-errors -j 1 -module-cache-path out/cache Audit.swift Host.swift -o out/panel
nice -n 15 xcrun swiftc -warnings-as-errors -j 1 -module-cache-path out/cache Audit.swift Checks.swift -o out/checks
nice -n 15 out/checks
nice -n 15 xcrun swiftc -warnings-as-errors -j 1 -module-cache-path out/cache -D OFFSCREEN Audit.swift Host.swift Offscreen.swift -o out/Offscreen
```

受信启动方须先绑定本次合成 nero_panel 的随机回环端口并保持独占。Host 只接受该十进制端口，可选第二参数 `--audit`。页面入口固定为 HTTP 127.0.0.1 根路径，限首次 GET。临时网站数据、精确响应 CSP、导航代理及 WebKit 内容规则共同限制资源。页面沿用本地 fetch 和画布交互。端口及 CSP 不能认证服务进程，不可接收任意来源提供的端口。纯测只检查规则文本的匹配和响应策略，未验证 WebKit 运行时拦截效果。

## 独立离屏核验

只在已分配的串行时段单独运行离屏目标。它仅接收临时合成工位端口，不编入生产入口、专窗和输入处理。两种目标共用 PanelBrowser。离屏程序检查自身实际激活策略为 prohibited，拒绝任何挂窗视图。加载完成 3 秒后只取一次 1440 × 900 点网页视图快照，保存到本目录 out 下的唯一 PNG。15 秒超时。退出 0 仅说明快照已保存，须另核工位请求、两幅画布和回执。

以 cockpit.test_nero_panel.Review 为合成样本，固定样本时钟，彩色背景取 RGB (45,65,78)，中央矩形取 (220,155,85)，与原样本深度区域相同。重新计算公开帧摘要后调用 publish 和 nero_panel.gateway。预期停带状态为 161 列、几何时刻 0.498 秒，复看版本 1。没有输入，操作回执列表应为空。纯测仅用内存请求模拟外源、越权路径、弹窗目标及下载，不能据此推断运行时攻击拦截结果。

### 同帧分段诊断

沿用上面的固定公开样本和 d7b97d3 离屏程序。真实 gateway 在原响应方法外核对图像类型、长度和内容，不更换请求路径、主体、导航规则或 CSP。页面 a0fba2f 在 [首次诊断图](out/panel-610F2434-71C8-4B40-9024-976D457B159E.png) 标出 `rgb-bitmap`。六次 RGB 响应均为 HTTP 200、image/png、4825 字节，响应内容与固定 PNG 一致。页面已读完 blob，在 createImageBitmap 阶段失败，未请求深度图。该标记不能区分 WebKit 内部失败原因。两幅画布取样均为背景色 (16,24,32)，回执未知。

固定页面与服务版本 cea3479 后复测。使用同一工位样本，两条路径各一次 GET 200，均为 application/octet-stream 和 no-store。X-Nero-Preview 为对应路径加空格及 1280x800。逐字节比较网关响应与同帧 PNG 解码结果，两路完全一致。

| 路径 | PNG 字节 | 响应字节 | 原始像素 SHA-256 |
|---|---:|---:|---|
| /1/rgb | 4825 | 3072000 | `53ccacc153dd3a585fff05b664424f7f0f67df0ae18a017965e9cc6c3782dd0d` |
| /1/depth | 1255 | 1024000 | `c33e333efdc9574eb0b82ee56c2b5d89ebc8b4ac27b442bfcbe61e55bbc5dc03` |

[复测截图](out/panel-537A8416-900D-4EAD-B8CE-BE1A46AFAA40.png) 的 SHA-256 为 `56703fd19f16b0131732e17fc9120afe3f835c519ce54fad03f3489589cb3bb3`。以 2880 × 1800 原图左上为原点，彩色图 (996,837) 与 (300,550) 分别为样本矩形色与背景色，深度预览 (300,1578) 与 (125,1578) 灰度分别为 51 和 0。截图含缩放与定位框，仅核上述四点和可见状态。页面显示已连接、第 1 帧、0.5 秒、停带待核光幕、161 列、几何时刻 0.498 秒及复看版本 1。两轮均保持 prohibited、未挂窗、无 POST、无操作事件。仅验证固定合成双图与状态显示，未验证动作回执或操作者身份。

## 可选诊断

默认不采集。启用时仅从专用标准输入管道读取 ASCII 行，必须在页面就绪前提供首行，以单空格分隔并以 LF 结束。

```text
window session registered_ns expires_ns pinned_sha256 commitment1 ... commitmentN
```

按 [离线协议](../../evaluation/README.md) 由独立登记方预先生成、固定并保管登记及摘要。窗口只验证登记与所给摘要一致，不接收挑战、内层摘要、进程标识或网页令牌。1 至 30 件，首件编号 1。独立登记方在两件之间发一行 `next 2`，依次递增。不得据帧号或预测推断件序。接管发 `takeover`。EOF、未知行、失焦、件序异常或事件脱节停止诊断，不阻止页面操作。管道异步处理，跨界竞态须按独立时间窗核查，不能补录。

正常退出时向专用标准输出写一份 JSON。无有效登记时无输出。registration 绑定整批，edges 按 order 记录左键按下与抬起，clicks 仅提取配对抬起，seq 从 1 连续。时间用 CLOCK_UPTIME_RAW 纳秒，坐标取内容视图左上原点，各轴按 floor(1024 × 局部位置 / 尺寸) 量化，限 0–1023。最多 8192 条边沿。保留整份诊断，停止、缺行、未配对或缺失独立流水不得当成完整记录。仅 clicks 可作为离线比较的窗口输入，不生成命令或会话动作。operator 恒为 unverified，不鉴别操作者，不接评分、授权或正式验收。

### 单件监督入口

仅显式 `PORT --audit --supervised` 使用监督协议。默认入口与原 `--audit` 保留原行为。此模式只做过编译和纯测，未启动正式专窗。与[两组离屏调度对照](SCHEDULING.md)分别冻结。

启动方在本次私有目录独占新建 0600 空文件接收标准输出，并单独提供匿名管道作为标准输入。Host 核对描述符类型、空文件、权限与单硬链接。路径独占性、管道对端及进程退出监护由启动方负责。启动后 30 秒内须完成单件首行登记与页面就绪。仅校验通过才打开该页面。就绪仅说明主导航完成，工位是否在线另查其首个状态响应。

启动方须在工位终态后发送 `finish` 加 LF。正常封存允许零点击，输出原格式 JSON 并同步文件，退出 0 仅表示写出成功。登记无效、提前 EOF、接管、未知行、过期、半对边缘、窗口关闭或失焦、主导航失败等均异常退出 13。已登记时尝试写 stopped=true，未登记、强行终止或输出故障时可能无可用 JSON。监督方须将异常退出、超时和残缺输出视为失败并锁停关联工位。Host 不向工位发送动作，不判断作业成败。

### 显式准备和一次让焦

v2 原档 `runner/out/foreground-dfe81b096f491c5d4e85506a5bb853b0` 中，完整外框和关闭控件均通过检查，应用仍未激活，窗口也未成为键窗。15 秒未就绪，随后读到停止确认并退出 0。本机 SDK 的 NSApplication.h 说明 activate 不保证成功，yieldActivation 仅允许目标稍后自行请求激活。v3 沿用普通二进制和私有管道。以下只做过编译及纯测，实际前台顺序待核。

在 cockpit/native 目录串行构建，输出应放入同一受监督快照目录。旧 Host 源可从 6f5d672 取得，旧背景源可从 13d1e01 取得。旧二进制与新入口分开保留。

```sh
swiftc -j 1 -warnings-as-errors -parse-as-library Backdrop.swift -o out/Backdrop-v3
swiftc -j 1 -warnings-as-errors -D HOST_V3 Audit.swift Host.swift -o out/Host-v3
swiftc -j 1 -warnings-as-errors -parse-as-library -D BACKDROP_CHECKS Backdrop.swift -o out/BackdropChecks-v3
swiftc -j 1 -warnings-as-errors -D HOST_V3 -D OFFSCREEN Audit.swift Host.swift Checks.swift -o out/Checks-v3
```

1. 监督方单独持有背景管道，核验本次两个子进程和摘要。背景显示后写 `prepared`，监督方限时 15 秒等待。随后单独留 180 秒供授权方在空闲期间准备 Launcher、确认屏幕范围并点左上“准备 NERO 背景”。若窗口被挡，可先由授权方正常切回。按钮不采集工位输入。所有协议行以 LF 结束。
2. 按钮只生效一次，背景写 `activating`，如尚未激活仅普通请求一次。此时开始 15 秒实际就绪检查，沿用下述完整外框、前台和键窗条件。写出 `ready` 后至让焦前失焦即报 `inactive`，永久拒绝让焦。不得切换到其他应用再回来，也不得在运行中补点。外部通过独立控制管道启用。
3. Host-v3 仅接受单件监督参数，启动完成后向独立 stderr 写 `prepared`。监督方须核对该首行和本次存活子进程，向背景发送一次 `yield <Host 十进制 PID>`。背景仅对该目标核对进程号、存活和同目录 Host-v3 真实路径，复查自身焦点与外框后调用 yieldActivation。仅 `yielded` 允许发送原登记行。此时仍未证明 Host 获焦。无效、重复、失焦或超时均锁停。
4. 登记有效后 Host 展示空专窗，必要时普通请求激活一次。仅应用激活、专窗为键窗且可见才开始创建页面，挂载及导航完成再核，仍限 30 秒，工位失联阈值仍为 2 秒。失焦即中止，不追焦。背景保留到 `stopped` 或用户关闭。普通窗口不能屏蔽其他内容，须另核遮挡、菜单栏、Dock、通知和人工停止路径。操作者始终 unverified。

### 独立普通背景（v2 历史协议）

Backdrop.swift 是独立无参数程序，不加载 WebKit，不访问工位。以下构建须使用 13d1e01 当时的源文件。以 `swiftc -parse-as-library -j 1 -warnings-as-errors Backdrop.swift -o out/Backdrop-v2` 编译背景，以 `-D BACKDROP_CHECKS` 编译独立纯测到另一文件。纯测分支不导入 AppKit。原 out/Backdrop 与[首次失败记录](../../docs/checks.md)保留。

监督方先单独提供背景的标准输入、输出管道。普通无边框黑色窗口以一个屏幕的完整 frame 为目标，关闭按钮放在可用区域内。背景尚未激活时仅请求一次 `NSApp.activate()`，系统可拒绝或延后。只有实际策略为 regular、应用已激活、本窗为键窗且可见、本窗外框与完整屏幕边界相等、关闭控件位于可用区域内时，才允许发一次 `ready`。监督方仍等待最多 15 秒。准备期间允许切换到 Launcher。此时不启动工位或操作面。外部核查实际可见范围并明确启用后，监督方才能另启工位与 Host。背景不接收启用指令。工位在线不证明 Host 已经获得键窗，Host 获焦后再失焦仍异常退出并由监督方锁停。

工位完成、异常或 Host 退出均不自动关闭背景。监督方收到独立停止确认才发送 `stopped` 加 LF，就绪前后均可接收，确认后退出 0。部分行阻止就绪，断管或无效行保留背景供用户手动关闭。用户可点“关闭背景”，提前关闭返回 13，监督方须立即停止关联操作。背景不核验外部应用状态，不能代替停止确认。

首例报告屏幕为 1728 × 1117，窗口仅 1675 × 1083，与旧版 visibleFrame 留出左侧 53 点、顶部 34 点相符。旧版在 ready 后才启动读取，未就绪时无法处理关停。首次缺少激活和键窗日志，不能判定哪项阻止了 ready。修订版 stderr 采用 CLOCK_UPTIME_RAW 纳秒，记录激活策略、前台请求、本窗条件、管道监听、ready 写出、停止行读取与退出前时刻。实际退出另由监督方核对。

实窗仍需核对四边、关闭按钮可用性、Launcher 手动切换、专窗前后顺序、人工接管和两种停止时序。普通层不置顶，不隐藏系统界面。菜单栏、Dock、其他屏幕、其他空间、通知和遮挡均可能可见。ready 仅证当时本窗几何及至少部分可见，不能保证全屏隔离。

### 原生与页面独立对照约定

此协议晚于[无人输入联测](OBSERVE.md)。该次专窗未采集输入，不补造点击。新增字段只在 Host 既有专窗内的左键记录生效。以下跨端关联由独立登记方和离线核对方负责，尚无真实输入联验。

- 首点击前，启动方独立固定 `{registration_sha256,page_session_sha256}` 的规范 JSON 摘要（排序键、紧凑分隔符、SHA-256）。前者为登记摘要，后者为 32 位页面会话码 ASCII 字节的 SHA-256。禁止以点击位置或时间倒推出绑定。原生 16 位会话码不替换为页面码，Host 不接收页面令牌。
- edges 仅含 order、click_seq、down、ns、item、target、viewport。第 n 对的按下和抬起分别为 2n−1 和 2n，click_seq 均为 n。抬起对应 clicks[n−1]。缺边、重边、按下至抬起尺寸改变或停止时保留不完整诊断。不得删除未触发请求的边缘来凑齐序号。
- viewport 为内容视图的整数宽高，单位为 AppKit 点。仅在页面视口 CSS 宽高相等、visual 比例为 1 且无偏移时核对。每轴 target=q 对应 [q×宽度/1024, (q+1)×宽度/1024)，纵轴换成高度。以该区间和最多 1 CSS 像素误差核对 client，坐标向右下递增，不乘 dpr，不加滚动量。由同帧实际绘制矩形映射到图像或按钮，歧义不配对。
- 逐一同序比对 click_seq、页面 click.seq 和工位 attempt。仅在会话、帧、版本、命令及 mapping 均匹配时对照。抬起至工位 uptime_ns 同用 CLOCK_UPTIME_RAW，允许 0 至 2 秒。工位用 received_ns、sampled_ns 夹取该时刻，单调时钟采样跨度须在 0 至 1 ms 内。页面 at_ms 只查顺序，不当作工位时钟。夹取跨度不是传输延时或跨端误差保证。缺桥接或证据冲突均保留未证实。

### 2026-12-17 本机离屏记录

macOS 27.2.1。首次 d88f2cb 在共用启动检查退出 2，无请求，未记录实际激活策略。修正 d7b97d3 后获准复测一次，初始与生效策略均为 prohibited（2），跳过设置，视图未挂窗。根页面、样式和脚本各一次，状态及 RGB 各六次，均返回 HTTP 200。没有深度请求和操作事件。截图显示双画布空白、失联禁止确认、回执未知。页面从 RGB 响应到深度请求之间未完成，具体失败点未证实。截图保存成功，工位验收失败。

本机保留 [离屏截图](out/panel-30FA6AC2-4248-4FE3-99F7-5464EE44C7CC.png)，2880 × 1800 像素，SHA-256 为 `e213e0cd764c7c6647ad65945d222475a2f7bf30ae061ea5cb9a35ba396e843a`。
