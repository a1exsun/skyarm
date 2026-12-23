# V4 单件无输入观察预登记

本轮仅实现和纯测，尚未实跑。146b303 的 runner/nero_v4.py 仍只接受 `--check`，43 项摘要固定为 `11592e7583759da5e45ac10855f5791a12ee343c1e68a871d65e42af0baa1fab`。独立监督入口另核自己和只读工位两个源码摘要，共 45 项。观察入口提交 65f1e4e，预登记摘要为 `81bf4ab678e1b02ce06c005de6713ad2ed35c0d11182eaaaf9b1eb7ee16f0d9d`。旧 V3、V4 入口和快照均保留。来源始终 unverified，不评分。

## 预约一例

只读核装配用 `nice -n 19 sim/.venv/bin/python -IB runner/nero_v4_observe.py --check`。纯测用 `nice -n 19 sim/.venv/bin/python -B -m unittest runner.test_nero_v4_observe runner.test_nero_v4 runner.test_nero_foreground runner.test_nero_supervisor`。

仅在另获独占时段、用户同意且本机空闲后，监督方从项目根目录用两条独立匿名管道连接 stdin、stdout，stderr 留给本次路径。唯一运行命令为 `nice -n 19 sim/.venv/bin/python -IB runner/nero_v4_observe.py --run`。单次单件，固定 a02 cube，不用 Launcher、脚本客户端或预录操作。不得把下列状态和令牌做成自动应答。每条控制消息以 LF 结束，令牌仅留管道。

1. 先封存 preregistration.json 与只读快照。BACKGROUND 和 PREPARED 只报本次背景 PID。等待 prepared 最多 15 秒，准备按钮最多 180 秒，激活核验最多 15 秒。仅允许本人在准备阶段正常聚焦和准备。准备不计工位输入。
2. 仅在 READY 后由外部明确同意，再于 180 秒内发送 `enable 本次启用令牌`。监督端登记、绑定页面原会话 ASCII 的 SHA256、启动 Host-v4。HOST 报本次 PID，prepared 后只向它让焦一次，收到 yielded 才登记。HOST_ONLINE 表示已收到页面状态请求，不证明看到了图像。禁止补点。失焦、提前关闭、协议错误和接管都退出本次尝试。
3. 真实首个状态请求前不进料。工位首连限 30 秒。进料至停带、发布与等待共用 1 倍单调时钟，每步 2 ms。首拍及显示归档后再观察 10 秒，终态只读 3 秒。心跳间隔达到 2 秒锁停，原时钟落后守卫不变，不跳步。仅开放急停，任何到达命令处理器的请求均锁停、记拒绝，工位不消费动作队列。外部可随时发 `stop` 或 `takeover`，或由用户直接关闭。证据不足不得重试或补心跳。
4. 预期工位 no_selection、退出 1，Host 正常封存退出 0，监督端也退出 1。SEALED 只表示原始状态、绑定、空输入、无抓取控制、同帧双图交付、时长和心跳核验符合预登记，不证明绘制、操作者身份或抓取成功。失败或外部停止保留实际原因、返回码和已有证据，发 FAILED。背景仍在时，必须独立确认已停止才可发 `stopped 本次退场令牌`。旧令牌、EOF 和超时均不能确认。用户始终可手动关闭背景。
5. 独立目录 runner/out/v4-observe-随机串。核对 registration.json、binding.json、native.json、result.json、background.json、release.json 及 snapshot/runner/out/session 的 intent.json、report.json、trace.npz、receipts.json 和图像。检查 background.json 的 no_input_observed 与 release.json 的 confirmed，不能只看退出码。中断可能只留下部分文件。监督时钟 CLOCK_UPTIME_RAW 与工位 monotonic_ns 分列。

## 后续双镜三拍封装方案

另设 J02 监督入口、专窗路由白名单、独立登记、独立会话及输出根目录，不复用本次观察工位、身份绑定、二进制许可或结果。分别锁定 J02 的网关、适配器、专窗、页面 PINS 和公开表原字节摘要。按 [J02 接入](J02.md) 私下注入 build 参数，公开端只接触已审核的页面、状态、两镜 RGB 和回执。启动前封存工装承诺与历史归属，页面不取工装索引。每组开新会话并独立绑定，不能由无输入的空记录推断交互有效。

首连 15 秒，drive 负责逐步调度，首拍意向期 180 秒。保留 select、confirm、route、execute 的原点、原道、前序请求号与点击映射。第二拍复核后完整换位 3000 步，第三拍复核后才可夹取。两次起动分别限 5 秒及 2500 步，失联 2 秒停。总计 230 仿真秒及 260 秒墙钟。接管先 cancel，终态 hold 至多 20 秒，关闭监听与请求后仅 seal 一次。单独关联 trial/report.json、runner.json、事件、三次双镜原图、分块轨迹与终态。实物落道和来源另核，不与 V4 观察记录合并。
