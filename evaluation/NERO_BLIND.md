# NERO 单件开发对照协议 v1

范围仅为今后的独立开发组。j02 在步进前已有 803c974 的[离线开发预期](../sim/NERO_PRINTED_REFERENCE.md)，未向操作者发布统一路由表，不能追认公开规则正确率。这里不加载 j02 包，不改前台 v3、正式 E/F、30 件单时钟要求或身份门槛。单件和两件组都不能抵作 30 件连续测试。

## 对操作者公开的唯一规则

所有组由启动方注入同一份 [nero_routes.txt](nero_routes.txt)，UTF-8 原字节含末尾 LF，SHA-256 为 `94a48df244d9a583f89ebb591eb19089c01b0a897c902d0133b83f11d7041e41`。本表是新定的开发规则，不代表业务现场。沿用完整单号独立查表，SA 后跟八位 ASCII 数字。解析入口为 `routes(raw)`，公开规则参照函数为 `route(table, texts, prior_reads)`。保留 A 到 D 的分流和 Q 隔离，禁止根据数字推算。无有效几何或复拍变化时停机，不能用查表函数替代安全互锁。

工位只接收固定规则文本、其摘要及本组此前各件公开读数，每一件一行。网关按原样将前两项传入 Station，另传 prior_reads。每件只取该件最后一次已实际送达两幅预览后的 public_reads 累积集合，按单号排序去重。读数不得源自隐藏标签。独立单件组清空历史，两件组第二件带上第一件历史。同件多拍不算重复。未观察到第一件同号时不能把第二件作为已识别重复得分。禁止把候选、种子、场景组、配额、顺序、参考出口、抽样键、核验包或分数送入页面、操作端、控制器或渲染可见元数据。工位和网关均不导入本评价模块。

## 私有登记与揭示

`nero_blind.py` 是无文件、网络、随机源及运行器导入的受控端接口。版本为 nero-dev-v1，散列均为 SHA-256。对象使用排序键、紧凑分隔符、默认 ASCII 转义的 JSON。以下描述接口，不提供题库或实际种子。

1. 在抽样前用 `freeze(commit, rules, candidates, quotas)` 固定完整 40 位提交、规则、候选有序列表摘要、各组配额及件数。每个候选为 kind、fixtures、texts。fixtures 是私有场景构建清单的唯一摘要列表，清单须覆盖件身份、几何初态、物性、纸源原字节哈希与印刷位置。texts 是独立核对过的印刷真实单号，排序去重。normal、wrong、reject 用表内单码，blank 无码，conflict 两个不同码，unlisted 用合法但未列的单码。repeat 为两件不同实体共享一个表内码，不能复制第一件轨迹。各组按块计配额，repeat 每块两件。提交和候选须由独立保管方预先核验，接口不验证纸面像素或源代码。
2. 用 `Ledger(append_once).reserve(plan)` 先独占本版本提交槽。外部保管方的 append_once(commit, index, previous_digest, event_bytes) 负责跨进程原子校验当前条数及链头、独占追加、持久同步后返回 True。首条 previous_digest 为 digest([])。不允许覆盖、删除、截断或用新目录重抽。默认内存模式仅用于测试，不能保证跨进程独占。单机同账号不能证明独立保管。本轮未接真实存储或抽样源。
3. 保管方在预登记后私下取得未知的 32 字节高熵种子。调用 `start(plan, seed, candidates, rules)` 先登记 running，承诺为 SHA256(提交 ASCII 字节拼接种子)。分层内按 SHA256(种子拼接 digest([plan, "sample", 候选]) 的 ASCII 字节) 升序无放回取额，再以 "order" 同法排序选中块，两件块保持先后。顺序另加种子承诺。任何中断均占用原槽，准备失败保留整批登记分母，不可换种。
4. 每件启动前 `begin(commit, head)`。仅受控场景构建方可通过 `fixture(plan, head, seed, candidates, rules)` 解析当前私有键。以 `record(commit, head, status, evidence)` 封存当前证据摘要。已开始的槽只能 completed 或 failed，未开始只能 not_started。完成仅表示取得记录。所有步骤接续上一返回链头。调用 `close_batch(commit, head)` 将中断件记 failed、剩余记 not_started 并固定末摘要。保管方另存末摘要，若崩溃则从独占原账恢复，禁止重新登记。
5. 仅封存后，独立评价端调用 `reveal(plan, seed, candidates, rules, records, pinned_head)`，重算全序、配额、种子承诺、证据及完整链。records 按全部槽位排列，失败或未开始填 None。缺行或篡改整批拒绝，不能取部分成功分。返回总数、正确数与分项，不返回种子、候选、标签和期望答案。声明来源单列，始终 operator=unverified、formal=false。

## 证据与口径

记录严格含 fixture_sha256、rules_sha256、source、requested、prior_reads、public_reads、physical。requested 来自最终提交的实际请求，不能以目标带或轨迹倒推。physical 为独立核验端按 [j02 统计](../sim/nero_printed_score.py) 产生的 JSON 基本类型投影，不能用页面自报代替。上游须先复核封包、载荷、原始帧与归属、物理轨迹及解码，核验缺失按 failed。本接口仅做字段一致性对照，不验证同源整包重写。

- 每次 seen 的 texts、associated、reasons 均与实印对照，单码须实际归属。空白和冲突分别保留 none 和 conflict，不能把漏读当空白。正常送出要求两次一致，拒绝只取首组。
- ABCDQ 顺序的 support_steps 只允许一个出口承重。settle 和 stop 各 250 步独立承重，送出 290–310 mm，末速不超过 0.01 m/s，腕系漂移不超过 1 mm。要求无错误、异常接触、非法指面及求解警告。实际承重带、执行带、请求和按真实单号得出的路由须一致。隔离也须实到 Q。actual 仅表示唯一出现正承重的带，完整送出另见 physical_delivery。
- wrong 为故意错普通带对照，只有真实送达所请求的错误普通带才记 deliberate_wrong。reject 要求无效点、明确拒绝、250 步安全停和独立核验。两者均不计正确送出。禁止将失败或未启动从分母剔除，total 是所有开发槽位，不能将混合对照比例用作正式正确率。

纯合成回归在项目根目录运行。

```sh
nice -n 19 python3 -IB -m unittest discover -s evaluation -p test_nero_blind.py
```
