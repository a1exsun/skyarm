# J02 紧凑样式独立预登记

本次仅静态与内存验证。原版单件记录见 [独立退出核验](J02_OBSERVATION.md)。页面 1454618，入口 a6d2518。独立装配先核 [原版](J02_SUPERVISED.md) 58 项，再用 cockpit/j02_compact.css 的原始字节映射快照内 cockpit/j01.css。仅在内存构造快照时将 cockpit/j02_gateway.py 唯一的 `j01_gateway.PINS["/j01.css"]` 换为新样式摘要字面量。反向替换逐字节还原旧源。旧版原件、HTML、JS、专窗、原地复拍和逐步许可逻辑均保留。

|项目|SHA256|
|---|---|
|原装配|ea8960104625fd4f75e3053c853bb1ccccfc3cf63a0b81a85f67562a7dbdc55f|
|原样式|da998af7fc5f407afcf62860857057b4b298b7ba780871d42b9c6ade1c5748fb|
|原网关|e3a985e2cf78edc134521cc229c1503b5cc3b350ca0f05c7e942d2010a50073d|
|新样式|08e9e9f8362c1d058d4850160e38d71e003352fd926b970899ada4900dddb594|
|新快照网关|b294ddfd1c3fc1bf308bf24402cf69bbf3f4de27b317faba07d4602c0b2969ab|
|新装配 59 项，含入口|a37100f8a27810085d171b04cda454ce06fc5af8262cdbc95fd496ba8abfa51d|
|只读观察|63a363b12f78e12ab8ae1eea73ab674892d3db0c4e5f7f29cf3c7d725b0e534a|
|交互|3260bc31a4e88e0f8356faa2ced6cfe9e8c5875444b1897dd41240220e595027|

只读核验用 `nice -n 19 sim/.venv/bin/python -IB runner/j02_layout.py --check`。纯测用 `nice -n 19 sim/.venv/bin/python -B -m unittest runner.test_j02_layout runner.test_j02_supervisor runner.test_j02_station cockpit.test_j02_gateway runner.test_nero_foreground runner.test_nero_supervisor`。覆盖缺失、重复、已改写的摘要表达式，旧包数量或内容错误，伪造源，混合模式与自选路径。另以实档字节在内存核对原样式冒充新版、追加空格的样式或网关均被拒绝。

后续单独授权才可将入口参数换成 `--observe` 或另行登记的 `--interact`。两者分别写入 runner/out/j02-compact-observe-随机串 和 runner/out/j02-compact-interact-随机串。登记原文包含原装配摘要和两项替换前后摘要。沿用原版两条匿名管道、本人准备、外部启用、独立中止及退场确认。控制器仍用 runner.j02_supervisor.wait_evidence 对自己的直接子进程独立封存 controller.json。只读固定公开件 0，观察 10 秒，全部 POST 锁停拒绝，预期 no_selection 及退出 1。交互保留 180 秒意向、两次新拍及首动许可，心跳 2 秒。来源未证实，不评分。

实际专窗需另行核对 1200×800 下双图、读数、路由表所有行和控件完整可见。样式预算、预览交付和无输入封存均不能单独证明实际可读。
