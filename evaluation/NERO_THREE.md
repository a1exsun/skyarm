# J02 双镜三拍开发核验

`evaluation.nero_three` 是独立保管方的内存接口。它只处理[运行器](../runner/J02.md)、[网关](../cockpit/J02.md)与[适配器](../sim/NERO_OPERATOR.md)的三拍协议。旧 [v1](NERO_BLIND.md) 仍用于原两拍合成对照。两种账不能互换，不追认历史数据，不改变 E/F、前台版本和连续 30 件要求。此版本只做过合成验证。

## 谁保管什么

1. 在报名和生成随机量前，由工位及操作者之外的保管人核对冻结提交、装配、实印原纸、场景配额、顺序规则和唯一的[公开表](nero_routes.txt)。私有 `candidates` 是有序列表，每项仅有 `kind, fixtures, texts`。每件的 fixtures 键为含独立身份、私盐、构型、几何、初态、物性、贴位与原纸字节摘要的规范清单摘要。独立重解原纸并验证实体不复用，texts 为实际印刷单号排序去重。每组一件，repeat 为两个不同实体同码，连续运行。normal、wrong、repeat 为表内单码，unlisted 为表外合法单码，blank 无码，conflict 为两码。每类按组固定配额。旧 reject 组依赖另一种安全停判据，这里禁止登记为成功类别。任何实际拒绝仍占原件名额。
2. `freeze(commit, rules, candidates, quotas)` 产生 nero-dev-three-v1 计划。只把公开规则和本组已交付的前件历史交给页面。独立保管方预存有序私域及计划摘要，调用 `Ledger(append_once).reserve(plan)` 占用整个冻结提交。外部存储必须对 `append_once(commit, index, prior_digest, canonical_event_bytes)` 做排他比较并追加。核对唯一提交、连续序号、前缀摘要后，以不可覆盖的序号写入并同步持久化，再向第二保管方交付不可替换的签收，成功才返回 True。拒绝覆盖、截断、重置和换目录重开。默认内存账仅供测试，同机文件和普通摘要无法证明历史未被整体替换。
3. 独立保管人在占位后仅抽取一次 32 字节不可预测随机量，留在受控内存。用 `start(plan, seed, candidates, rules)` 先记 running，再承诺 SHA256(commit 的 ASCII 字节拼接 seed) 与 SHA256(seed 拼接有序抽样结果摘要的 ASCII 字节)。规范摘要为排序键、紧凑分隔符、默认 ASCII 转义的有限 JSON 的 SHA256。按 SHA256(seed 拼接 [plan, tag, candidate] 摘要的 ASCII 字节) 升序，先用 sample 分层无放回取额，再用 order 排组，组内次序不变。任何中断均保留占位，禁止补抽。启动时未能完成承诺也保留整个计划的失败名额。
4. 每件先 `begin(commit, head)`。只有装配方可调用 `fixture(plan, started_head, seed, candidates, rules)`。构造后、开放根页前，独立保管人用 `binding(plan, started_head, fixture_sha256, session)` 将计划、该件起始账头、私有装配键和 32 位小写十六进制会话的 ASCII SHA256 绑定，另册按顺序独占签收。工位不得事后提供替代签收。核验函数本身无法证明登记时间，缺外部保管记录时只能做本机诊断。现有工位只接收开发构型 0 至 3，不能凭该索引证明实印装配。
5. 停机封存后，保管人先固定原始文件摘要，再由独立物理复核方出具下述投影。将 `pin = receipt(raw, physical)` 交独立账，`record(commit, head, "completed", pin)` 仅表示材料已齐。拒绝、接管、掉线、缺失或不完整协议均保留原始失败材料另册，登记 failed，未开始用 not_started，二者 evidence 为 None。`close_batch(commit, head)` 将悬空件及余项记败并封尾。独立留存最终账头，禁止按结果挑件。
6. 全部封尾后在私域调用 `ledger.reveal(plan, seed, candidates, rules, records, pinned_head, archives=archives, bindings=bindings)`。按原槽位传 pin、(raw, physical)、独立预绑定摘要，缺项用 None。核对全账、抽样与会话唯一性。任何异常整份拒绝，保留全部分母，禁止跳过坏件沿用其余成绩。预定错道组不计正确。只有前件实际公开读数与实印均吻合，第二件才能按重复判 Q。同件复拍不算重复。异常需实际到 Q，不能把停机当送达。

## 原始记录和物理复核的边界

`verify(raw, physical, pinned_receipt)` 只核单件记录一致性。raw 严格为 events.json、report.json、runner.json 原始 bytes 的同名映射。它检查哈希链、时钟、心跳、四次操作及确认关系、首次两镜预览、原地复拍、换位 3000 步、锁定复拍、两次许可、全阶段区间和轨迹块覆盖。只接受无额外拒绝的单次完整链。终态 done 只代表动作结束，要求原始 verified 为 false、actual_lane 为空。操作来源始终 unverified，formal 始终为 false。专窗、脚本、点击映射和同机原始记录都不能证实操作者身份。

物理复核方必须从独立冻结的模型和全部原始轨迹、图像、轴深及光幕重新计算，禁止从终态或请求道填实到道。physical 为下列私有投影，必须独立交付和固定摘要。

- files 为上述三文件逐字节 SHA256 映射。fixture 为核实过的构型索引，fixture_sha256 为私有装配键。rgb_sha256 为三组宽、窄镜按拍号 1 至 6 排列的原始 RGB 字节摘要。
- checks 仅含 trace、clock、controls、curtain、frames、depth、pose、ownership 八个布尔值。依次覆盖源和模型及全块逐步一致性、2 ms 时钟与持续滞后、逐步许可和实控、全程停稳及相对首拍光幕、六张原图与独立解码、原点轴深及静止复拍、同点姿态、角点与本件实印归属。缺项不能填真。旧 validation/pick.py 的两拍 j_case 不能直接提供这些结论。
- positive_steps 按 ABCDQ 统计全程各带真实正载步，仅一带可有载。自 settle 至末 4250 步连续独撑且无指触，settle、stop 各 250 步，post_faults、airborne_loss、invalid、warnings 均为零。permit、locked、empty 均须成立。full.max_mm 从起升至降末不超过 1，min_vertical_N、min_load_N 均为正，margin_mm 非负，last_mm 至多 10，depth_mm 至多 1，iterations 小于 100。moved_mm 为 300±10，end_speed_mm_s 至多 10。rail_mm 记录全部行程极值且须在 0 至 50 内，负偏不得抹零。dp、dh 上限分别为 1e-6、1e-5。另保留落带间歇和全部超限原始细节。

本模块不读 NPZ、不实现外部签收服务，也不生成随机量。未取得独立三拍复核及事前签收时，不得将自填投影或现场包称作独立实测。纯测命令为 `nice -n 19 python3 -IB -m unittest discover -s evaluation -p 'test_nero*.py'`。
