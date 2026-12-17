# 紧凑版专窗的首击前交接

原档 `runner/out/j02-compact-interact-925432a43e332a61d092c078a5c04ef4` 中，监督侧从 online 到 ended_ns 相隔 19.046 秒。Host 退出 13，原始边缘为空，stopped 为真，标准错误只有 prepared。旧记录不能确定退出首因或当时持焦进程。

新目标沿用 [J02](../j02/README.md) 的单件登记、页面心跳、左键对照和独立背景。背景只向同目录 Host-Compact 让焦。进入 ready 后、首条边缘前仅允许一次临时交接。失焦起最多 30 秒，每 50 毫秒计划复核一次，另在窗口通知和真实边缘时复核。前台未知或系统仍指向本实例时，转场限 250 毫秒，未验证禁止操作。前台为其他进程时，只核当前官方候选的标识、路径、存活、动态签名和前后台一致性，失败立即退出。签名限定本机已核版本的 Apple 锚、团队、标识和 CDHash，更新后须重新核验。日志不写 PID、路径或事件内容。

交接时本窗遮片隔离网页，页面继续自行轮询。首按进入时仍在交接且已核官方来源，整对仅用于系统回焦，原始边缘保留。须在 250 毫秒内且抬起前恢复前台、激活、键窗及可见状态。只有回焦完成后开始的新按下才可操作页面。回焦后再次失焦、已有边缘时失焦、完全遮蔽、超时或关闭均锁停。仅检查本窗可见信号，不能排除局部遮挡或两次采样间的变化。官方持焦不证明操作者身份，operator 保持 unverified。

host.stderr 首行仍为 prepared。之后每行写 CLOCK_UPTIME_RAW 纳秒和固定事件码。lost_key、lost_active 是观察到的失焦通知，verified 和 returned 区分官方核验与实际回焦。activation_down、activation_up 标识仅用于回焦的边缘，不能据此补齐页面命令。首条 fail_ 为原生首错，不能用监督方稍后的退出观察时刻替代。

在 cockpit/native 目录串行编译。仅运行 Checks 目标。实际专窗、Launcher 交接及物理仿真均未在本轮启动。

```sh
swiftc -j 1 -warnings-as-errors -D HOST_V3 -D OFFSCREEN j02/Audit.swift Host.swift compact/HostCompact.swift -o out/Host-Compact
swiftc -j 1 -warnings-as-errors -parse-as-library compact/Backdrop.swift -o out/Backdrop-Compact
swiftc -j 1 -warnings-as-errors -D HOST_V3 -D OFFSCREEN -D HOST_CHECKS j02/Audit.swift Host.swift compact/HostCompact.swift -o out/Checks-Compact
swiftc -j 1 -warnings-as-errors -parse-as-library -D BACKDROP_CHECKS compact/Backdrop.swift -o out/BackdropChecks-Compact
```
