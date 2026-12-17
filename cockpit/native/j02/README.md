# J02 三拍专窗

沿用 [V4 准备与让焦](../v4/README.md)，背景仅向同目录的 Host-J02 让焦。单件登记、独立控制管道、接管、失焦、封存和退出规则不变。原始左键边缘按同一视口、序号和时钟记录，操作者始终为 unverified。三拍属于同一件，不产生三次登记。

监督方须固定 [J02 网关和页面](../../J02.md) 的源码与资源摘要。主导航仅一次，限定传入端口的 127.0.0.1 根页。核对 CSP、禁缓存、同源资源策略、nosniff 和响应长度。当前模板 2694 字节，将唯一的 11 字节占位符换为 32 字节 ASCII 会话后为 2715 字节。长度仅检查版本差异，不能替代网关摘要。改模板须同时复核此值。

内容规则只允许根页、/j02.js、/j01.css、/state、/正整数拍号/rgb 和 /review。两镜头分别使用广角拍号和下一拍号。只读 GET、当拍可见性、会话、同源 POST 及 select、confirm、route、execute、estop 的顺序与许可由网关核验。专窗不生成操作或心跳，旧脚本及深度路径不开放。

在 cockpit/native 串行编译。HOST_V3 和 OFFSCREEN 仅用于从 Host.swift 复用焦点检查和浏览器实现。宿主入口仍为 v4/HostV4.swift。保留旧源与旧锁，j02/Audit.swift 从 Registration 起与原文件一致。

```sh
swiftc -j 1 -warnings-as-errors -D HOST_V3 -D OFFSCREEN j02/Audit.swift Host.swift v4/HostV4.swift -o out/Host-J02
swiftc -j 1 -warnings-as-errors -parse-as-library j02/Backdrop.swift -o out/Backdrop-J02
swiftc -j 1 -warnings-as-errors j02/Audit.swift j02/Checks.swift -o out/Checks-J02
swiftc -j 1 -warnings-as-errors -parse-as-library -D BACKDROP_CHECKS j02/Backdrop.swift -o out/BackdropChecks-J02
swiftc -j 1 -warnings-as-errors -D HOST_CHECKS -D HOST_V3 -D OFFSCREEN j02/Audit.swift Host.swift v4/HostV4.swift -o out/PreparationChecks-J02
```

本轮仅运行三个 Checks 目标。真实 WebKit 加载、前台让焦、两镜头显示和动作回执均未实测。
