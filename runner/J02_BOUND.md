# 隔离三拍工位

此入口只给单件受信工位进程使用，沿用 [保管协议](../telemetry/THREE_BINDING.md)。
它没有 CLI，不走旧监督入口、样例编号或紧凑版的源码替换。旧锁和旧档不变。
启动方须另行冻结清单，纳入本次新增的两个运行模块、所有实际加载依赖、原厂资源和页面。
清单覆盖复核侧 REQUIRED。工位快照只部署受审工位依赖，排除 telemetry、私有装配源码和
evaluation 下除公开表外的文件。共享文件逐字节一致，禁止在快照里改写网关。

## 单件交付

1. 保管方按原账由 Batch.prepare 交付一件独立编译的模型及 initial 原文。每件使用新进程、
   新快照和独占单向管道。同码件也单独开始。工位不得继承保管进程内存、Witness 句柄、
   路径或回调。启动方限制描述符继承、工作目录、导入路径、超时、文件权限及错误输出。
2. 工位调用 `initial, model = runner.j02_receive.receive(stream, pin)`。pin 为受信外带的完整管道
   SHA256 小写十六进制，不能接受随模型自报的摘要。二进制内容依次为 ASCII J02MJB01、
   ASCII 4.1.0、两个四字节大端无符号长度、UTF-8 原文、自包含 MJB，随即 EOF。
   原文 1 至 1048576 字节，MJB 1 至 201326592 字节。发送方写完关写端，监督方负责超时中止。
   完整摘要核对后才解码和加载。仅接受同版引擎和可信冻结装配器的内存模型。
   禁止 pickle、外部资源、用参考 XML 重建或换样例。解包失败立即停止派件。
3. 工位创建 `p = runner.j02_bound.Pending(initial, model, rules, prior_reads)`。rules 是冻结的
   nero_routes.txt 原字节，prior_reads 只含本组允许的公开历史。此时不监听，不构造 HTTP
   控制通道。工位用实际原厂单臂零位偏置与增益计算 16 维 home，按复核算法独立计算装配摘要。
   独占模型所有权，不得另行修改。原始纸张、模型、纹理、候选池和账本均不可通过页面传输。

## 签收与封存

- 工位通过独立可信通道送出 `q = p.request()`，仅含原始 session 和 assembly_sha256。
  保管方调用 `b.authorize(q["session"], q["assembly_sha256"], snapshot)`，持久签收成功后
  在该件专属通道回显 q 并仅增 release_sha256 原文。不得由浏览器、命令、文件名或环境变量注入。
  此摘要对工位是不透明的，工位核对格式、会话、重算的装配和单次状态，无法凭格式证明已签收。
  来源依赖受信通道，签收内容及时序由独立账和 Batch.complete 最终核验。
- 专用工位进程在快照根 snapshot 执行 `p.run(reply, port_fd)` 一次。标准输入为独立停止管道，
  port_fd 为大于 2 的另一匿名管道写端，均由监督方提供。收到停止字节或 EOF 会锁停，
  等待签收时可调用 p.cancel()。拒绝、超时、重复签收或异常均不得复开。签收成功后才允许
  监听。使用同机 monotonic_ns，顺序为 session 事件、外签、工位收件、首次 root。
  首步前再核装配和 root。真实 state 驱动心跳，原有 15 秒首连、2 秒失联、180 秒意向、
  原地复拍、3000 步换架及第三拍许可不变。保持 source=unverified，不评分。
- 根事件只在私档记录 release_sha256。runner.json 另有 assembly_sha256、release_sha256 和
  release_received_ns。mode 为 interact，两份报告的 fixture=0 仅兼容旧投影，无选模作用。
  停止监听后沿用原 14 项源码报告及全部三拍封存字段，目录为
  `snapshot/sim/out/nero_operator/<session>/trial`。交付目录后不再写入。
  保管方独立执行 b.complete(folder)，批尾 b.close()。任何失败保留已有证据并按原账收尾。

## 离线核验

`nice -n 19 sim/.venv/bin/python -B -m unittest runner.test_j02_receive runner.test_j02_bound runner.test_j02_station cockpit.test_j02_gateway`

39 项内存测试通过。合成装配摘要与 three_binding.assembly 一致，并用合成时钟顺序核过
match_release。未在工位侧加载真实 MJB、出题、开窗、监听或步进。跨进程模型往返由保管侧单列，
不据此宣称已完成真实签收或三拍复演。
