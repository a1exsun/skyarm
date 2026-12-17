# 登记后才允许前台

V3 原档 `runner/out/foreground-6941928774105157240751baa4330569` 保持不变。背景的 regular、active、key、visible、full、close 均为真，写出 ready。以下为 CLOCK_UPTIME_RAW 纳秒，以监督方发出 Host 通知为基准。

| 记录 | 原值 | 相对通知 |
| --- | ---: | ---: |
| host_notice_ns | 467699434737416 | 0 ms |
| 背景 stderr 的 inactive_written | 467699764986833 | 330.249417 ms |
| 监督方 background_inactive_ns | 467699815217291 | 380.479875 ms |

两次观察相隔 50.230458 ms，包含管道和监督方处理时间。原生记录是写出后的采样，不能精确定位系统焦点变化时刻。没有 yield_requested_ns 或 registered_host_ns。Host 标准错误仅有 prepared，不能据此确定它何时获焦或由谁引发失焦。

V3 在登记前初始化 Station、设置 regular 并运行应用，显式显示与激活请求在登记后。依据本机 SDK 的 NSRunningApplication.h，未打包的普通二进制默认采用 prohibited，不能激活或创建窗口。V4 只接受这一初始状态，准备时与处理首行时再核非活动、无专窗和时限。提前激活异常退出。监督方仍须先核本次背景 yielded 才能发登记。登记通过才改 regular 并核实际策略，创建专窗。只在实际激活、键窗且可见时创建浏览器并加载，失焦即锁停。无新输入、额外请求或心跳变更。按钮、让焦、外部停止确认和手动关闭沿用[原协议](../README.md)。

从 cockpit/native 目录串行编译。HOST_V3 和 OFFSCREEN 使原 Host.swift 仅提供 HostFocus 与 PanelBrowser，V4 不接入离屏调度或快照。原背景的目标路径固定，故单列仅更换目标文件名的副本。两个版本各自独立核源与摘要。

```sh
swiftc -j 1 -warnings-as-errors -parse-as-library v4/Backdrop.swift -o out/Backdrop-v4
swiftc -j 1 -warnings-as-errors -D HOST_V3 -D OFFSCREEN Audit.swift Host.swift v4/HostV4.swift -o out/Host-v4
swiftc -j 1 -warnings-as-errors -parse-as-library -D BACKDROP_CHECKS v4/Backdrop.swift -o out/BackdropChecks-v4
swiftc -j 1 -warnings-as-errors -D HOST_CHECKS -D HOST_V3 -D OFFSCREEN Audit.swift Host.swift v4/HostV4.swift -o out/Checks-v4
```

仅运行两个 Checks 目标。纯测不能证明系统会向 prohibited 进程保留让焦许可，也不能证明转 regular 后一定获焦。后续须另行授权验证，失败不得补点、追焦或放宽心跳。
