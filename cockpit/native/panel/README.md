# 非激活面板的首击前交接

原档 `runner/out/j02-handoff-interact-d62d60e1b6689e0d147bc277dd77d533` 中，lost_key 后 266.590375 毫秒记录 fail_transition_timeout。没有 lost_active、verified 或左键边缘。该次记录不能证明哪个窗口取得焦点。

独立目标沿用[紧凑版](../compact/README.md)的登记、授权边界和封存。仅在页面就绪、没有输入边缘、本应用仍为前台且 active、专窗可见但失去键窗时，按本窗编号请求其上方的在屏窗口元数据。只对层 104 核对进程号、矩形和透明度。无窗口标题、图像、进程号或坐标写入日志。

以主显示器为限。接受一个矩形或两个相交矩形，必须同属一个存活的官方进程。每个矩形须在屏内，宽至少 180 且不超过屏宽 60%，高至少 24 且不超过屏高 45%，顶部在屏高前 10%，水平中心偏差不超过屏宽 12%。这些是根据本次两组参考几何选定的限制。路径、签名、团队和 CDHash 沿用上版，进程不得更换。仅凭几何不能确定实际键盘焦点。

缺层时仅允许 250 毫秒禁用输入的转场，未核验便回键窗也不放行。未知前台、非官方、应用失活、失焦复发或完全遮蔽锁停。一次等待从失去键窗起最多 30 秒。panel_verified 仅表示候选通过检查。交接中真实按下只用于回焦，activation_down 和 activation_up 与页面操作分列，不补命令，不产生运动许可。来源始终 unverified。

新增首错码按 fail_ 后缀区分。panel_query 表示查询失败，panel_missing 表示转场到限，panel_owner 表示进程号缺失、冲突或不可用，panel_geometry 表示几何或透明度异常，panel_signature 表示官方身份校验失败，panel_changed 表示进程更换，panel_inactive 表示不再满足交接焦点条件。

在 cockpit/native 目录串行编译，仅运行两个 Checks。真实前台、窗口元数据与回焦未实测。

```sh
swiftc -j 1 -warnings-as-errors -D HOST_V3 -D OFFSCREEN j02/Audit.swift Host.swift panel/HostPanel.swift -o out/Host-Panel
swiftc -j 1 -warnings-as-errors -parse-as-library panel/Backdrop.swift -o out/Backdrop-Panel
swiftc -j 1 -warnings-as-errors -D HOST_V3 -D OFFSCREEN -D HOST_CHECKS j02/Audit.swift Host.swift panel/HostPanel.swift -o out/Checks-Panel
swiftc -j 1 -warnings-as-errors -parse-as-library -D BACKDROP_CHECKS panel/Backdrop.swift -o out/BackdropChecks-Panel
```
