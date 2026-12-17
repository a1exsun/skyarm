# NERO 前台单件开发模式

本模式另设入口。76814a3 的监督入口和冻结材料保持原样。仅用于本机 cube 单件开发，来源始终为 unverified，不评分。空白背景是普通可关闭窗口，无法隔离通知、其他屏幕或同账户进程。监督器只管理自己启动的子进程，不操作 Launcher，不读取其他窗口或系统输入。

在项目根目录做只读核验和内存替身测试。

```sh
nice -n 19 sim/.venv/bin/python -IB runner/nero_foreground.py --check
nice -n 19 sim/.venv/bin/python -B -m unittest runner.test_nero_foreground
```

本轮未实启。后续获得前台联调授权后，外部控制器以独立匿名管道连接标准输入和标准输出，标准错误单独接收本次目录。唯一启动命令为 `nice -n 19 sim/.venv/bin/python -IB runner/nero_foreground.py --run`。直接连接终端会拒绝。控制器按阶段逐条收发，每条 ASCII 短行含一个 LF，一次写完。不得预填确认、复用令牌或用定时器替人确认。

1. 背景可见、成为键窗并显示后，监督器发 `READY <背景PID> <启用令牌>`。背景限时 15 秒，明确启用限时 180 秒。此时可由外部准备 Launcher，尚未启动工位和专窗。
2. 操作者明确同意后才由控制器回 `enable <启用令牌>`。监督器登记、启动工位并在专窗启动前封存绑定。工位首次处理页面状态请求后发 `HOST_ONLINE <专窗PID> <page_session_sha256>`，只表示页面已联通，无法证明键窗状态或操作者身份。保持工位 2 秒失联锁停、180 秒选件和 20 秒结果展示上限。
3. 随时用 `stop` 中止或 `takeover` 接管。中断信号、断管、提前关闭背景、异常指令及超时均中止启动或锁停运行中的工位，回收专窗和工位并尽力保留失败记录。用户始终可以自行关窗。背景已手动关闭时，若管道仍可用会报告 `BACKGROUND_CLOSED`。
4. 控制器收到 `SEALED <退场令牌>` 或 `FAILED <退场令牌>` 后，须由外部独立确认 Launcher 等已停止，才回 `stopped <退场令牌>`。SEALED 只说明封存核验完成，仍需查看工位结果。退场令牌与启用令牌不同。错误确认、接管和超时均不撤下背景。断管后须由用户手动关闭。没有确认时保留背景，无自动退场时限。

每次独占创建 `runner/out/foreground-随机值/`。binding.json 的 page_session_sha256 为页面会话 32 个小写十六进制字符直接按 ASCII 哈希，不加引号和换行。binding_sha256 仅对含 registration_sha256 和 page_session_sha256 的按键排序紧凑 JSON 求 SHA-256。bound_ns 单列，采用 CLOCK_UPTIME_RAW。不得对摘要再哈希替代原文字节，缺预先封存的绑定不得事后补认。result.json 记录封存前的状态与证据摘要，release.json 单列退场。未启用即取消时没有单件登记或页面绑定。仅 reviewed 且核验完成、外部确认正常退场时返回 0，含义仅为复看流程结束。

## 首次退场异常复核

原档为 `runner/out/foreground-45cbfcfd2d87edf643122d87fa1aea50`，原背景二进制摘要以 78d6ca15 开头。只读核对原档的四个文件即可区分两个等待阶段。

- `background.stderr` 为 0 字节。它与 `result.json` 的文件修改时间相差 15.048924125 秒。该差值只能辅助判断。原监督器在等待 ready 的 15 秒期限到达时抛出 TimeoutError，报告 status 为 background，events 为空，工位和专窗均未启动。
- `release.json.ns` 减 `result.json.ended_ns` 为 466192512329833 − 466152982450041 = 39529879792 纳秒。这 39.529879792 秒包括等待外部确认、写管道和回收进程。原档未记录外部确认时刻，无法分拆为各段耗时。
- 原版 release_error 只可能出现在外部 stopped 令牌匹配、管道写入和刷新成功后，背景返回非零。监督器退出 1。背景具体退出码和信号没有保存。确认后观察到约 5 秒等待，与首个回收期限相符，无法证明是否发送了终止信号。
- 原版背景只有在成功写出 ready 后才启动读取。未就绪时存在无人读取 stopped 的路径。无法从原档断定键窗、遮挡或读取情况，独立看到背景也无法证明 ready 已发出。

新版入口单独固定 Backdrop-v2。复核时另看 `background.json` 和 `background.stderr`，两者均采用 CLOCK_UPTIME_RAW 纳秒。前者记录实际发生的阶段，后者由原生背景记录。external_confirmed_ns 只表示监督器收到有效外部确认，pipe_flushed_ns 只表示写入成功，背景读取应查原生 stopped_read。terminate_requested_ns 和 kill_requested_ns 分别表示等待 5 秒和再等 3 秒后请求升级，最后再等 3 秒仍未回收则记 unreaped_ns。exit_code 为实际等待结果，负值表示信号。发生超时升级后即使返回 0 也记 release_error。诊断不包含令牌，不进入七文件独立比对，缺失字段不能补作成功。
