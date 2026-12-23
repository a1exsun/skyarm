# J02 公开单件监督预登记

本轮只做静态检查与替身纯测。专窗 86d9c3d，监督 0eb3fb2，门禁 e1f68ee。固定已公开 single 工装 0，空历史，只注入公开表原字节、已有纸样和原厂模型。无盲题、无评分、无来源认领。两模式不共享登记、页面绑定、会话、原生审计或输出目录。V4 观察原档独立保留。

从项目根目录执行 `nice -n 19 sim/.venv/bin/python -IB runner/j02_supervisor.py --check`。装配摘要覆盖 58 项，模式摘要覆盖各自 preregistration.json 的规范字节。registration.json 另列只读 mode.json。联测前逐项比对，缺项或不一致即停。

|对象|SHA256|
|---|---|
|装配|ea8960104625fd4f75e3053c853bb1ccccfc3cf63a0b81a85f67562a7dbdc55f|
|只读观察|e9c8b18f83ed9adb0857fa5991f723062c02ff61d9d61d5cd431c04c1055883d|
|独立交互|d31a552bd1fa5cecc1120307fb572b9d2bb96a2d3426610f1f7037bebd039c52|

纯测命令为 `nice -n 19 sim/.venv/bin/python -B -m unittest runner.test_j02_supervisor runner.test_j02_station cockpit.test_j02_gateway runner.test_nero_foreground runner.test_nero_supervisor`。67 项仅使用合成数据与内存替身，不证明真实专窗获焦、图像可见或实物落道。

## 首轮只读

另获独占授权后，独立控制器只运行一次 `nice -n 19 sim/.venv/bin/python -IB runner/j02_supervisor.py --observe`。禁止 Launcher、脚本操作、输入、重试或在本会话切换模式。真实首连才开始连续 1 倍进料，首组曝光发布后观察约 10 秒，终态只读 3 秒。观察时取消点位回调和执行权限，任何 POST 在读命令前锁停、记拒绝并返回 403，不入队。GET /state 正常续心跳，独立管道可随时停止。预期单组广窄图均已交付，零原生边缘、点击与请求，终态 failed / no_selection，工位与监督均退出 1，Host 及背景正常退出 0。仅 complete 为真并且 release 为 confirmed 才满足观察预登记，不能只看退出码。

## 另行授权的交互

唯一入口为 `nice -n 19 sim/.venv/bin/python -IB runner/j02_supervisor.py --interact`。缺参、无效模式、模式回读不一致均拒绝。沿用 [三拍协议](J02.md)，首拍只收 select、confirm、route、execute 意向，限 180 秒及 90000 步。禁止建议点、默认道、改道或回放。原地新拍后获许可才开始完整 3000 步换位，第三拍再核原点与原道。两次首动均限 5 秒且不足 2500 步，逐步许可、连续光幕和 2 秒失联锁停不变。230 仿真秒、260 墙钟秒含首连，终态只读至多 20 秒。监督等候关闭标记上限 285 秒，只给封存前退场留余量。completed 仅为动作流程结束，未核落道和身份。

## 控制器与退出

- 两条独立匿名管道分别接 stdin、stdout。stderr 首行给出唯一档案目录。控制按 LF 分行，不自动应答，不记录令牌。BACKGROUND、PREPARED 后只允许本人正常准备。按 15、180、15 秒分别等待背景初始化、准备、激活。READY 后等外部明确许可才发送 `enable 本次令牌`，限 180 秒。
- HOST 报本次子进程 PID。背景只让焦一次，Host 收到注册才开页。只放行本次根页、j02.js、j01.css、state、正整数/rgb 与 review，根页替换会话后为 2715 字节。工位 15 秒首连比专窗 30 秒准备期限更早。HOST_ONLINE 只代表首个状态请求已开始工位时钟。失焦、关闭、断管或 `stop`、`takeover` 均中止，不补点。
- SEALED 或 FAILED 后，外部独立确认已停才发 `stopped 新退场令牌`。EOF、超时或启用令牌不能撤背景。用户可自行关窗。禁止擅自恢复。
- 独立控制器对自己启动的直接监督子进程调用 `runner.j02_supervisor.wait_evidence(child)`，保留返回的实际 PID、wait 退出码、monotonic_ns 及 CLOCK_UPTIME_RAW 前后时刻。与 result.json 的监督和三子进程 PID、工位及专窗退出码、background.json 的退出码和回收时间、release.json 的确认结果核对。控制器将 wait 原值、这三份原件的 SHA256 与缺项用独占创建方式另存当次 controller.json。此文件由父进程实测生成，缺失不得用监督自报替代。
- 检查 runner/out/j02-observe-随机串 或 runner/out/j02-interact-随机串 内的预登记、登记、绑定、原生审计、stderr、终态及退场记录。snapshot/sim/out/nero_operator/会话/trial 内保留 runner.json、report.json、events.json、receipts.json、原图、模型、轨迹分块和终态。失败保留已有文件，不补造缺项。
