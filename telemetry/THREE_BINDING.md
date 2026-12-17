# 新批次的三拍保管与工位接口

复核侧 f660775，静态门禁 6548e0c。仅做内存合成核验。未出题、调用装配、步进、渲染、启动服务或读取历史试卷。
受控入口在独立复核进程中按模块名 `three_binding` 导入，使用冻结仓库和 telemetry 两个受信导入根。
本接口只用于新提交和新账。原 [Operator](../sim/NERO_OPERATOR.md) 和旧档均不符合开场签收条件。

## 工位方最小改动

1. 新建受控入口，接收隔离装配方交付的 `initial: str, model: MjModel` 与公开规则和组内历史。
   原 `j02_cell.main → build(0) → trial.build(fixture)` 会重建固定单纸件，不能用于此路径。
   用传入模型构造全新 Cell，保留原三拍、停机、实控、传感器、时间层及全部封存字段。
   工位只拥有本件模型，不接收复核进程、Batch、随机量、候选池、身份盐、参考单号或目标道。
   跨进程传递按受控方式恢复相同编译模型，禁止将模型或含纹理的序列化字节交给浏览器。
2. 先创建会话、记录 session 事件，尚不监听。私下交回 `session, assembly_sha256`。
   装配摘要按 three_binding.assembly 算法在首步前计算。初始 XML 的 UTF-8 摘要、模型及 opt 的
   非下划线数组与数值字段映射、实际 home 数组签名组成有序三元组。opt 键加 `opt.` 前缀。
   数组签名为 dtype.str、shape 和 C 序字节 SHA256。整体用排序键、无空格、ASCII 转义、
   禁非有限数的 JSON 取 SHA256。工位方在受信装配边界实现该计算，不从页面或命令取值。
3. 仅收到保管方返回的 `release_sha256` 后才开放根页。在私有 root 事件写入该字段，
   runner.json 写入同一字段及 `assembly_sha256`、`mode="interact"`、`fixture=0`。
   report.json 同样写整数 0，作为旧投影允许的固定兼容值，禁止用它选场景或识别实体。
   以独立账中的清单键和会话绑定识别实体。同码两件必须分别 begin、建模、签收和封存。
   不向页面公开摘要。保留原报告列出的 14 个源码名，新源码加入事前快照清单。
4. 文件沿用 `snapshot/sim/out/nero_operator/<session>/trial`，封存后停止所有写入。
   保管方只接收快照根与原档目录，不接收工位计算的落道结论、home、回放模型或事后生成的可信摘要。

## 独立保管顺序

- 在 [Journal](../evaluation/NERO_CUSTODY.md) 的新上下文内先按原协议 register，
  用 5e46b7b 的 private_fixture.verify_domain 核完整候选域。抽取随机量前构造
  `b = Batch(j, plan, pins, append, build=private_fixture.build, arm_type=nero_press.Arm, binding=nero_three.binding, receipt=nero_three.receipt, verify=nero_three.verify)`。
  pins 来自事前审定的完整提交，键为项目相对路径，值为逐字节 SHA256，至少包含 REQUIRED，
  同时覆盖新入口、实际加载依赖、原生程序和资源。复核侧逐文件核对，另锁原厂清单和装配源。
  工位快照按相同路径核对共享项，不部署 telemetry、私有装配源码及 evaluation 中除公开表外的内容。
  独立启动方仍须控制加载路径、引擎版本、原厂资产、快照额外文件和进程隔离。
- 外签接口 `append(commit, previous, phase, pin)` 必须由第二保管方排他比较前缀并持久追加，
  首项 previous 为 None。按提交拒绝重开和重放。返回同机 monotonic_ns 的实际签收整数时刻，
  严格递增，禁止用布尔值、墙钟或事后填时。外部只需保管摘要、顺序和签收时间。
  私下保存 b.chain.private_log 的每次新增项，供重算摘要。链按 freeze、draw、每件
  begin → release → archive → proof → record、最终 close 连接。另按原账保存检查点。
- 独立抽取一次后调用 `b.drawn(j.book.start(plan, seed, candidates, rules))`。
  每件调用 `initial, model = b.prepare(seed, candidates, rules, store)`。
  该方法调用原账 begin 和 fixture，核实清单与两份原纸字节，再由冻结回调编译。
  另在原厂单臂的静态副本取零关节、张开双指的偏置力矩，除以前七轴增益，
  补一个零指令后复制为 16 维 home。与实录首行无关。
- 工位交回摘要后调用 `release_sha256 = b.authorize(session, assembly_sha256, snapshot)`。
  绑定签收时刻必须在 session 事件与首次 root 之间。封存后调用
  `pin, archive, bound = b.complete(folder)`。先外签全部现场文件摘要，再核对签收链、初态和架体，
  重新编译独立模型并重算 home，调用 [project](THREE_REPLAY.md) 和原评价 verify，签收投影后记 completed。
  按原槽位私存三个返回值。完成全批后用 `b.close()` 返回的账头和原协议 reveal 核全账。
  缺项、拒绝、失败均保留原档，停止派件，按原账 close_batch 或 recover 将悬空及剩余件记败，禁止重开。
  若外签失败，保留本地账与最后外签前缀，不得宣称已经外签封尾。

## 证据边界

模型纹理、初始 XML、轨迹、事件、文件清单和私有日志可能暴露题目或可关联实体。只允许公开相机、
公开规则、回执及本组允许的历史跨过工位边界。回调来源与文件摘要检查不能防御同进程替换代码，
也不能证明外签人独立或操作者身份。当前尚缺新工位入口、实际外签和获准后的完整重积分验证。

纯测命令为 `nice -n 19 sim/.venv/bin/python -B -m unittest discover -s telemetry -p 'test_three*.py'`。
六项保管测试与八项原投影测试通过。合成替身只检查字节、实体、装配与签收约束，不产生实物成绩。
