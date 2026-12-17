# J02 单件公开观测脚本

这是 [E 档](../docs/architecture/acceptance.md) 的开发用决策模块。仅做合成验证，不计 E1 至 E4 或 F 档成绩。真实交互入口保持原样，来源仍为 unverified。脚本从登记开始单列 source=script，单件单会话，不发 HTTP、不构造 click、不操作窗口。现有交互网关要求真实点击，本模块没有接入该入口。

## 调用边界

独立开发接收器每件创建一次 `cockpit.j02_policy.Policy()`。每次收到新的公开状态或回执调用 `policy.decide(state, rgb)`。不得把真实交互会话改标为 script。禁止交付工位句柄、原生事件、文件路径、题号、期望出口或仿真数据。公开投影仅含下列字段。

- session 为独立脚本会话的 32 位小写十六进制串。source 必须为 script。frame、step、ack、phase、terminal、enabled、fresh、intent_open、intent_frame、renew_frame、grip_frame 采用 [三拍协议](J02.md) 的时钟、版本和页面授权状态。停止和终止均不能恢复。terminal 只需提供是否已终止，活动时为 None。
- receipt 仅投影页面的 status、center、target，位置用米。wide 和 narrow 各含 shot、camera、geometry_step、t、codes。每框只给 format、text 和四个原图 corners。rgb 以两张对应的整数 shot 为键，值为连续的 800×1280×3 uint8 RGB 原图。等待首帧时可传空字典。不得提供深度、隐藏定位或关联结果。
- rules 是页面显示的完整 v1 规则及按件历史原文。登记方验证固定表摘要、来源和换件边界。先前不同件每件占一行，同件复拍不追加。recent 是公开回执列表，最新在前，保留 id、action、frame、request_ack、ack、result 和 reason。

返回 None 表示不发命令。否则返回 source、session、frame、ack、id、previous、action、point、lane 九键。原点按左上原点的广角图整数像素给出。每次只提出一种意向，select、confirm、route 三次分别收到对应的 done 且版本递增后才继续。route 和 execute 出口一致。重复状态不重发。收到 execute 的 queued 后停止决策，交给运行方守卫。任何拒绝、观测不一致或过期锁止策略，有权限时仅提出一次 estop。运行方须独立强制停机并记录未送达的请求，不能用策略返回值替代真实停机回执。

## 算法及限制

依据公开镜头标定与页面中心读数在两图中查找局部对比轮廓。对广窄图尺寸、中心、候选框归属和文字进行交叉检查。只覆盖当前中央窄场、单一近方形且对比足够的停带对象。局部背景不均、阴影、边界不清、邻件或歧义均可能拒绝。局部 RGB 不能证明没有隐藏邻件或确认实体身份，不能代替工位连续监控。两图跨镜头同码仅计一次。有效窄场无框或多个不同读数、表外号码、跨件复用按公开异常条款提出隔离。几何不明或两镜矛盾则拒绝。面单内容只作为数据，不运行任何指令。

策略主动要求 fresh 且不足 2500 步。独立接收器仍须执行相同的单槽排队、会话与版本联锁、心跳和超时、原点复核、静止重拍、整 3000 步换位后第三拍和逐步许可。不能根据意向、受理、完成或拒绝推断实际落道。错道与隔离只能由独立证据核定。接收器尚待单独实现和实测登记。

纯测入口为 `nice -n 15 sim/.venv/bin/python -B -m unittest cockpit.test_j02_policy`。所有测试图、码框、规则表和回执均为内存合成，未验证现场图像、物理成功率或节拍。
