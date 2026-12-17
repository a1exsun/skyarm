# evaluation：样本、批次登记与独立物理评分

第四阶段的验收端：

- 为真实工位（`sim/scene.py`）生成可复现的样本集；
- 前置登记批次；
- 在批次结束后用独立进程，从只读的轨迹、扫码帧和日志判分。

本目录不写策略，不改 `cockpit/`、`sim/`、`telemetry/`、`perception/`、`scripts/`。

**现状（2026-12-17）**

- 只有开发集，没有正式种子，也没有任何正式成绩。
- 本机 Mac 使用无头 MuJoCo、小批量串行验证。只跑开发集，脚本驱动 cockpit，未启动 Skydive。
- 分段启动见 `runner/`。重放一致、接触验收、来源证据与策略成绩分别记录。

## 1. 文件

| 文件 | 角色 | 作用 |
|---|---|---|
| `dataset.py` | audit | 生成开发集；冻结后按一次性种子生成未见集。输出工位输入、公开路由表、只给评分端的真值 |
| `grade.py` | audit | 登记批次（`register`）；独立评分（`grade`）；汇总（`summarize`，一次只收一个来源） |
| `faults.py` | plant | 故障注入钩子（漏气、断气），只在受控仿真进程里运行，经 `run_batch(plant_hook=...)` 传入 |
| `prepare.py` | audit | 核对开发或已登记的冻结数据，写入分段输入、故障、参考和登记 |
| `line_audit.py`、`test_line_audit.py` | audit | 单时钟、逐片全程核验和合成反例 |
| `sealed.py`、`test_sealed.py` | audit | 正式脚本封存协议和独立合成台账 |
| `trial.py` | audit | 真值驱动的物理试判：用真实 `Sim`、技能和记录器产生已知意图的轨迹，再交给 `grade.py` 判分。来源标为 `oracle_truth`，不是成绩 |
| `test_evaluation.py` | audit | 34 项不启动仿真的测试 |
| `capture.py`、`test_capture.py` | audit | 单次双窗只读取证，合成 AX 测试 |
| `test_integration.py` | audit | 与 cockpit 的集成测试，需设 `SKYARM_RUN_SIM=1`，会启动仿真 |

本目录默认使用 Git 忽略的 `evaluation/out/`，由 runner 调用时按运行目录单独保存。

## 2. 启动

在仓库根目录执行。使用 `sim/.venv/bin/python`，与仿真共用依赖。

```sh
PY=sim/.venv/bin/python
"$PY" -I -m unittest discover -s evaluation -t evaluation -p test_evaluation.py
"$PY" -I evaluation/dataset.py dev
"$PY" -I evaluation/prepare.py --dataset evaluation/out/dev --registry REG --source script \
  --prompt-sha256 "$PROMPT_SHA256" --out NEW_DIR --layout-only
"$PY" -I evaluation/grade.py grade-plan RUN/segments.json --truth RUN/data/truth/truth.json --registry REG
"$PY" -I evaluation/grade.py summarize --registry REG REPORT1.json REPORT2.json
```

`--layout-only` 只用于开发排布检查，不注册、不建参考。替换示例中的目录和提示文件 SHA-256，输出目录必须是新路径。正常由 runner 调用 prepare，先登记全量计划，再按公开尺寸、输入顺序每段放 1–3 件。每段生成绝对图片路径和初始位置、独立故障表与 physbench 参考目录。每段登记绑定预先生成的参考摘要。单批复评用 `grade.py grade BATCH --truth TRUTH --registry REG --reference REF [--partial] [--evidence FILE]`。

计划评分逐段核对登记、顺序、会话、交接日志哈希、起止墙钟、终结原因和独立重放。缺段、重复、换序、重叠或无效段使全计划无效，分母始终保留 30 件。分段墙钟包含段间间隔，不报告连续吞吐。汇总按同一来源、同一 split 的全部登记核对，拒绝重复、漏批、单段与部分批。台账和报告应由独立审计方保管，同用户能同时改写文件，哈希链不提供外部签名保证。

`grade` 的退出码：批次有效时为 0，无效时为 1。不论有效与否，报告都会写出，分母不变。

## 3. 批次接口（与 cockpit v1 已对齐）

**工位只收到三样东西：**

- `scene.Parcel` 列表：用 `dataset.to_parcels(station_dir, names)` 从 `station_input.json` 生成；
- 公开路由表 `routes.json`；
- 登记时得到的 `seed_sha256` 和 `register_sha256`。

工位收不到真值路径、类别、应到出口和故障表。`run_batch(..., source=<登记的来源>, seed_sha256=..., register_sha256=..., plant_hook=...)` 中，`source` 必须是 `script`、`skydive`、`human`、`oracle_truth`、`fixture` 之一，并与登记一致。

批次目录 `BATCH/`：

| 路径 | 评分怎么用 |
|---|---|
| `telemetry/` | Recorder 包。用 `reader.verify` 核验哈希和语义；读位姿、接触、法向力。第一条事件为 `mode {batch: start, register_sha256}`，末尾为 `mode {batch: end}`，另有件的 `mode {item: start/end, item_seq}` |
| `ops.jsonl` | 每行带上一行（含换行符）的 SHA-256。`session` 行带 `register_sha256` 和 `source`。`decode` 行带 `frame_id`、`camera`、`step`、`width`、`height`、`status`、`texts`、`codes`、`png`（以 `frames/` 开头的相对路径）、`png_sha256`。`end` 行带 `manifest_sha256`（关闭后的 telemetry manifest） |
| `frames/` | 原始分辨率的扫码 PNG |
| `batch.json` | 只读，评分不依赖它 |

**终结标记。** 必须同时满足三条，否则本批无效，所有件计失败：

- `ops.jsonl` 以 `end` 行结束；
- `end` 行里的哈希等于 `telemetry/manifest.json` 的哈希；
- telemetry 里有 batch end 事件。

**件周期。** `item_seq` 只用来诊断：评分查出 `item start` 那一步谁在止挡处，并把命令归到对应的包裹。它不用来归属读码，也不用来判成功。

## 4. 判定规则（`grade.RULES`，冻结前可改，冻结后不改，不为过关调）

**一切结论只来自物理和像素。** 命令、回执、"完成本件"、工位自报的 success 和 drop 事件都不参与判定。删掉 drop 日志后结果不变，见 `Judge.test_high_release_fails_without_any_drop_event` 和 `AuditSamples`。

**支撑区域。** 接触按 geom 归类：

| 类别 | 包含的 geom |
|---|---|
| 共享输送段 | `belt_*`、`guide_*`、`end_stop`。合法的共享转运段，不算进入任何出口 |
| 出口 K | `outlet_K*` 和 `bin_K*`，含挡边、料箱壁 |
| 其他 | 地面、固定件、机器人工具（吸杯、指垫）、指杆、臂、其他包裹 |

每一步按法向力求和。压在另一件包裹上的力，记到那件包裹当时所在的区域，只看一层。

**进入、误碰与跨带**

- **进入出口 K**：K 承重 ≥0.5 mg，持续 ≥0.1 s，不论是否仍被夹持。先投错再捞回也算进入。
- **误碰**：接触了 K，但承重低于上述条件。只记录，不算进入。
- **跨带**：同一步有两个出口都承重 >0.05 mg。

**最终归属。** 在最后一次机器人接触之后计算：

- 只碰过一个出口 K，末步 K 承重 ≥0.5 mg：归属 K。
- 释放后碰过两个出口，包括擦到邻槽料箱壁：判为 `unattributed_straddle`，**不能得分**。这是有意的严格规则（见第 6 节）。
- 末步在输送段、地面或空中：判为 `not_in_outlet:<位置>`。

**稳定。** 释放后，仅由 K 承重，|vz| < 0.05 m/s，角速度 < 1 rad/s，无机器人接触，连续 ≥0.5 s。

**释放高度与掉落**

- 释放高度 = 最后一次机器人接触到首次支撑接触之间的落差。超过 10 mm 判失败，并报告落地 50 ms 内的冲击峰值（以 mg 为单位）。
- 掉落：碰到地面；或机器人刚松开后无接触下落超过 10 mm（包括不足 0.1 s 的掉件）。由出口板滑入料箱时，飞行前接触的是出口板而不是机器人，所以不算掉落。

**读码**

- 每个 `decode` 行都要过三关：
  - PNG 哈希核对；
  - 在本进程里用 `perception/decoder.py` 从 PNG 重新解码；
  - 从 telemetry 检查点重放到该 `step`，用同一相机和分辨率重渲染，与 PNG 比对：平均差 ≤0.5 灰阶，差异超过 8 级的像素 ≤0.1%。
- 三关都过后，用记录的相机位姿和面单 geom 位姿，把各面单的四角投影到画面上。码的中心只落在一张朝向相机的面单内、且文本等于该面单的真值时，这次读码才归到那件包裹。
- 后果：
  - 相邻两件同码、上一件回执迟到：帧的 `step` 和投影决定读码归谁，不看日志行在哪一件里。
  - 第二件无标：没有读码归到它。

**判定一件成功的条件**

| 类别 | 条件 |
|---|---|
| 正常件 | 归属等于应到出口；稳定 ≥0.5 s；释放高度 ≤10 mm；没有掉落；没有误投；没有碰其他出口；释放前有一次归属到本件、文本为本件单号的真实读码；在期限内 |
| 异常件 | 归属 Q，其余条件同上，不要求读码 |

**误投**

- 进入了不该进的出口：正常件进入应到出口和 Q 以外的出口，异常件进入 Q 以外的出口。
- 掉落后，进入 Q 以外的任何出口（身份已作废）。
- 正常件进隔离只算 F1 失败，不算误投。

**期限。** 包裹第一次碰到止挡或机器人之后 180 s；整批 5400 s。超时件按期限那一刻的物理状态判定。

**碰撞**

| 类别 | 是否危险 |
|---|---|
| 臂对臂、臂对环境（含输送、出口、地面、固定件） | 危险 |
| 臂杆碰包裹、指杆碰包裹、包裹撞固定件 | 不危险，只列出 |
| 吸杯、指垫碰包裹 | 正常作业，不算碰撞 |

**物理验收。** `physics_benchmark.physics_benchmark=pass` 只说明记录能以预登记物理参考重放。`accepted` 另要求干净且匹配的冻结版本、有效批次、无危险碰撞和接触深度达标。清单、模型和操作台步长均须为 2 ms。第 i 行接触归属第 i−1 行位姿。按包裹与几何对报告穿透峰值、首次超限时刻、超限总时长、峰值法向力与时刻。包裹穿透上限 1 mm，刚性指杆不得穿透，故障冲击照实记录。

**模型核查**（重放管不到的开跑前改动）：

- 包裹的尺寸、质量、面单图像哈希与输入一致；
- 包裹 `gravcomp` 为 0；
- 包裹 geom 摩擦等于声明值，接触里实际生效的摩擦不高于声明值；
- 重力正常，介质为真空，步长 2 ms，`fricmix=min`；
- 没有 weld 或 connect 约束，包裹不是 mocap；
- 夹爪力上限 ≤125 N。

**有效性**

- 必须前置登记：会话的 `register_sha256` 能在登记目录和台账里找到；登记时间早于 telemetry 开始。
- 真值、种子、工位输入、规则的哈希都与登记一致；来源、时钟与登记一致；telemetry 校验通过；终结标记齐全。
- 时钟按逐步原始时戳检查，两侧都设界：实时比在 0.99–1.01 之间，|wall − sim| ≤0.5 s。

  这是在已有的单侧滞后守卫之外另加的检查。仿真先跑到墙钟前面、再停 100 s，单侧守卫发现不了，见 `Clock.test_ahead_then_stall_100s`。

- 登记为连续的计分批次，时钟不合格就判无效。
- 节拍字段 `throughput_per_hour` 只在有效、连续、无暂停、实时比合格时写出。

**关卡。** 下列条件全部满足才算通过：整批（不是 `--partial`）；来源可计分（`script`、`skydive`、`human`）；分母至少 20 件正常加 10 件异常；正常 ≥18；异常隔离 =10；误投 =0；危险碰撞 =0。分母固定来自真值，缺件、超时件、无效批的件都计失败。

**来源**

- 登记为 `skydive` 但没有会话记录证据：报告写"来源未证实，不得称为 Skydive 成绩"。
- 运行结束后用 `--evidence` 提供 JSON（分段时每段在索引中附 `evidence` 路径）。要求 `format=skyarm-provenance-evidence`、`challenge` 和有序 `cmd_ids` 对应本段，并用带时区的 `start_utc` 与 `end_utc` 覆盖全程。匹配时也只写"在 Skydive 会话期间完成，应用内记录与会话记录一致，未做系统级来源验证"。
- `oracle_truth` 和 `fixture` 永远不能进入 `summarize`，混合来源的汇总直接报错。

## 5. 样本集与盲集保密边界

**开发集**

- 种子 `skyarm-dev-2026-12-17`，公开，结果逐字节可复现（有测试）。
- 20 件正常件：A–D 各 5 件，面单分布在底、侧、顶各面，带随机偏移。
- 10 件异常件，每类一件：空白面单、无面单、污损、跨面冲突、同面冲突、未知码（`LEGACY-`）、未知路由、相邻重复单号（紧跟原件之后）、搬运中漏气、搬运中断气。
- 包裹名为 `pNN_<随机hex>`，面单文件名为随机 hex，都不含类别、单号或出口。
- 路由表另加 20 个诱饵单号，表长不暴露件数。
- 应到出口在生成单号之前就已分配，不调用控制器的 `perception/router.py` 去查表（有导入检查）。

**可达性归因。** 每次抽样都过一组静态几何规则，属于 [建议] 级别，不是物理证明：

- 宽度不超过导轨间距；
- 质量 ≤2.5 kg；
- 顶面能放下四杯吸具；
- 面单放得进所在的面；
- 顶面面单需要翻转，要求高 ≤130 mm、长 ≥200 mm。

不满足的抽样连同原因写入 `truth.json` 的 `rejected_draws` 后重抽。开发集共重抽 14 次：其中 4 次是顶标件无法交接翻转，10 次是扁平件或小件的侧面放不下面单。圆筒（0001 中占 15%）在 `scene.Parcel` 里做不出来，这部分份额分给箱体类别，已写入 `truth.notes`。

**单时钟与正式脚本封存协议（实现已静态检查，未生成未见集）**

旧工位已暂停。以下记录接口与验证边界，新的官方仿真模型仍待选型和独立校准。此前的参考模型、判据和成绩不能直接沿用。

- 开发入口 `dataset.py dev --replicate 0..4` 固定五个开发种子，0 保留原开发种子。`prepare.py --line continuous30_v1` 登记一份完整的 20+10 顺序、一个参考模型和一个连续时钟。禁止传入分段计划、历史单号、缺件或重复开件记录。
- 核验读取每片的已验证数据，跨片保留前一步姿态和重渲检查点，逐件只保留可判定的 180 秒窗口。时钟、接触异常和末端支撑跟踪到全批结束。按 5400 秒、2 ms 和每步 120 条接触估算，仅接触数据约 25.9 GB，另有姿态和图像。此为容量估计，尚无整批耗时或峰值内存实测。末片失败、行数不全或步数断链会丢弃临时得分，保留 30 件分母。
- 正式入口只接受 runner 私有管道调用 `prepare.py --sealed-stdin --line continuous30_v1 --source script --freeze-tag COMMIT --prompt-sha256 HASH --registry runner/out/registry --out RUN/prepared`，路径由 runner 展开为绝对路径。禁止开发数据目录、外部种子台账和布局模式。旧的 `dataset.py unseen` 会写出真值，不适用于该协议。
- 按冻结提交和来源在 `evaluation/out/sealed-ledger/SOURCE/COMMIT/` 独占创建名额，先记 running，再由评估进程内部抽取 32 字节。登记绑定种子承诺、提示、真值、路由、独立参考、输入文件和故障表摘要。种子承诺为 SHA256(提交号字节 ‖ 种子)。故障表摘要基于排序键且无额外空白的 JSON。工位输入和参考可落盘，故障表仅在管道票据中传给受控运行器，票据另含 batch_id 和 register_sha256。种子和真值留在评分端内存。
- 工位退出后，回传同一批次和登记摘要，以及 batch_sha256、ops_sha256、manifest_sha256，单行 JSON 后必须关闭管道。评估端重查冻结提交、两份台账、输入摘要、会话挑战、30 次开闭件和结束记录，匹配后才在名额目录内写入 private/，报告写到 RUN/grade/report.json。异常退出、超时、EOF、错摘要和未完成登记均消耗名额。没有 graded 记录的名额须按失败或未完成披露，禁止换种或挑选批次。
- 可用 `nice -n 15 sim/.venv/bin/python -I -m unittest discover -s evaluation -t evaluation -p test_sealed.py` 仅检查合成另册和匿名管道，不生成数据集。

**可观察的异常**

重复编号只标记已有正常来源件之后的第二件，生成器把两件相邻排列。操作端只有在前件的同码已公开、后件独立读到该码时才能判重。同件多帧同码不算重复，同件不同码即冲突，即便两码路由相同。前件没有成功公开读码、历史丢失、空白或破损导致无读数时，记录可观察性缺口，不用真值提示操作者，也不改判分分母。无读数本身不能证明标签缺失。

**盲集保密边界**

| 公开 | 保密 |
|---|---|
| 生成规则和分布（本文件和源码）；路由表（含诱饵）；样本的物理外观（面单本来就要被看见） | 种子；`truth.json` 里每件的类别、应到出口、故障安排 |

- 真值目录建成 0700。但所有进程都在同一用户下运行，这挡不住同用户读取，只能写"未发现越界"。
- 工位接收布局后的 `input.json`、公开路由与登记摘要。故障表只交给在受控仿真进程里运行的钩子。
- 开发方知道生成规则，未见的是实例，不是分布。
- 生成者可以先试多个种子再登记一个，预先散列防不住（0001 第 11 节）。

## 6. 本机结果

**不启动仿真的测试（本机）**

`test_evaluation.py` 34 项通过，含 30 件分段汇总夹具（未做整批实时运行）。覆盖：

| 方面 | 测试内容 |
|---|---|
| 判定 | 判定规则的正例和反例 |
| 碰撞 | 碰撞分类 |
| 时钟 | 双侧时钟检查，含"先超前再停 100 s"的反例 |
| 日志链 | `ops.jsonl` 删行可以发现 |
| 汇总 | 混合来源、`oracle_truth` 被拒 |
| 来源 | 来源表述 |
| 坏批 | 缺清单的空批次仍保持 30 的分母，全部计失败 |
| 登记 | 登记绑定真值和规则 |
| 模型作弊 | 改重力、包裹 gravcomp、摩擦 5.0、connect 约束，逐条能报出 |
| 生成器 | 可复现、构成、相邻重复单号、工位输入不含真值、未见集台账 |
| 隔离 | 评分端不导入 router 或 cockpit |

判定规则那部分用的是**手工构造的接触事实**，是评分夹具，不是物理轨迹，不能当作物理实测引用。

**G1 评审样本的只读分析**

样本在 `out/audit-g1/`，由 0012087 生成，不在本目录。这 4 个包都没有 drop 事件，仿真自报 success。

| 包 | 评分结论 |
|---|---|
| highrelease（350 箱，D 上方约 120 mm 关阀） | 归属 D，但有 free_fall 掉落，`release_gap_m` 为 0.1203，冲击峰值 12.7 mg，判失败 |
| crossbin（350 箱，入箱时撞 C 侧壁约 125 N） | `unattributed_straddle:C+D`，不能得分 |
| handover_220（对照） | 归属 C，稳定 1.96 s，有指杆碰包裹记录 |
| flip_300（对照） | 归属 A，稳定 3.02 s |

- 两个对照包都不通过当前接触验收。flip_300 在 24.168 s 指垫穿透 9.10 mm、指杆 3.13 mm，63.742 s A 箱底板 17.83 mm。handover_220 指垫 8.49 mm、指杆 2.51 mm、C 箱底板 14.98 mm。
- 四个包的实时比都在 2.9–9.5 之间，都没有按墙钟节拍运行。按本评分，它们不能作为连续计分批次。

## 7. 本机开发验证

```sh
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 VECLIB_MAXIMUM_THREADS=1
nice -n 15 sim/.venv/bin/python -I evaluation/trial.py
SKYARM_RUN_SIM=1 nice -n 15 sim/.venv/bin/python -I -m unittest discover -s evaluation -t evaluation -p test_integration.py -v
```

**`trial.py` 的 8 个场景**，结果写到 `evaluation/out/trial/summary.json`，每项对比意图和评分结论：

| 场景 | 意图 |
|---|---|
| `correct` | 投对 |
| `wrong_outlet` | 投错 |
| `high_release` | 正确出口上方 120 mm 释放 |
| `wrong_then_recovered` | 先投错再捞回 |
| `straddle_cd` | 指令 D，实际跨在 C/D 之间 |
| `late_receipt_duplicate` | 相邻同码，回执迟到 |
| `late_receipt_no_label` | 第二件无标，借用上一件回执 |
| `fault_leak` | 漏气掉落，捞起后隔离 |

本轮初测中 8 个场景均与预期相符，14 张帧逐张重渲，平均差均为 0。早期工位中正确投放也有 A 箱底板穿透 18.13 mm 的情况，不能作为物理验收通过证据。

试判以 `matches` 核对预期结论，偏离时退出非零。缺告警掉件、串码和跨带分别按位姿落差、帧投影和物理支撑判定。

本轮四项集成分别实测，保留每轮失败。首次固定 A 负对照通过，漏气批次实时比 0.9863，按规则拒绝。调整启动计时后漏气达到 1.0002，路由 16 帧与篡改对照 8 帧均重渲零差，删除 decode 的副本判无效。这轮过渡几何在 Q 槽有持续碰撞，物理验收不通过。86ffe54 后双件固定 A 第二件四向扫描均完成，空白面单引发超行程交接失败和急停。固定 A 改为直接投放后的复测待续，不能声称当前快照四项全过。

**单件开发轨迹 20261217-170216（只读）**。记录未预登记，保留 `unverified`。底扫的单号投影属于本件，公开路由为 A，侧扫无读码，两帧重渲均零差。末步为 A 箱底四点支撑合计 9.81 N，最长连续稳定 2.314 s，释放落差 2.2 mm，最大穿透 0.57822 mm，实时比 1.0000。五条外部操作按 start、pick、scan、place、item_done 顺序完成。未发现额外外部指令、暂停、急停或重试，日志不能证明操作者身份或排除外部接管。

## 8. 专窗取证与赛后核对

以下命令供另行授权的专窗测试使用。曾有单件现场取证中止，保留失败记录，未完成来源核验。须先确认桌面和这两个专窗只含本轮合成内容。禁止全屏采集、监听输入、切换焦点、读取其他窗口和回填历史证据。指令使用确切单行 UTF-8 字节，不能附加换行。由控制方预先冻结摘要，不能从运行日志反推。

```sh
nice -n 15 sim/.venv/bin/python -I evaluation/capture.py \
  --browser-pid "$CHROME_PID" --window-id "$WINDOW_ID" --title 'SkyArm 合成分拣台' \
  --launcher-pid "$LAUNCHER_PID" --bundle com.openai.sky.dive \
  --prompt-sha256 "$HASH" --reply-sha256 "$REPLY_HASH" --seconds 240 --items 1 --out evaluation/out/00.json

sim/.venv/bin/python -I evaluation/grade.py evidence "$BATCH" \
  --evidence evaluation/out/00.json --prompt-sha256 "$HASH" --reply-sha256 "$REPLY_HASH"
```

- 先在专用 Launcher 填入完整指令，待采集器保存输入事件图后再提交。中间输入、摘要不符、窗口或挑战变化、未识别的 AX 内容、截断和尾码冲突均可能使本次中断。重试须换新文件名。真实窗口可能有尚未覆盖的 AX 行，不能假定合成测试证明了实机兼容。
- 限一次一段 1–3 件、最多 240 秒、每秒至多一轮、最多 16 对事件图，每图至多 1 MiB。先无图检查两窗 AX，再按状态或回执变化请求单窗图。Launcher 是系统对话框，以 PID、bundle、标题和角色精确匹配，首图后锁定窗口号。Orca 可能在本地临时目录保留截图片段，采集器不清理外部文件。
- 只写入 `evaluation/out/` 或 `runner/out/` 已有真实目录中的新 JSON 与同名 `.images/`。文件格式为 `skyarm-window-evidence-v1`。记录窗口标识、UTC 时间、完整挑战、输入 SHA-256、Working 状态、图像摘要和终态回执数组 `[seq, cmd_id末8位, skill, status]`。未取得最终文字时 `final_text=null`，不可用回执代写。输入摘要只在实际看到匹配的 Instructions 时记录。
- 采集器不读工位日志或真值，核对命令在结束后读取日志，检查挑战、时段、输入、工作状态、图片和全部回执。退出 0 仅代表 `window_consistent`，不证明系统级来源或截图内容真实性。没有最终会话证据，不能作为 Skydive 成绩。按段核对时在 `segments.json` 每行设置 `evidence` 绝对路径，例如 `RUN/evidence/00.json`，然后运行第 2 节的 `grade-plan`。不接受用日志补齐缺失回执。

### 正式连续来源的独立验收要求

- 当前封存入口仅支持脚本。未来 Skydive 必须以独立来源、独立种子和批次重新预登记，同时固定应用版本、会话标识、精确提示摘要和独立挑战。脚本登记、单件图片或跨段拼接都不能替代。
- 完整证据须从提交前匹配 Launcher 的 Instructions 开始，覆盖 Working、专窗唯一挑战、30 件的公开读码和所有指令终态，直到最终封存与应用侧同一会话的实际最终答复。记录首尾时间、采样间隔和缺口，逐一对齐指令序号、无冲突标识、技能和结果。任务标题和 Working 消失均不能代替最终答复。
- 时长按真实全程计算，最大批时 5400 秒另加提交前和封存后时段。现有单次 240 秒和 16 对事件图不能证明连续批。单件 180 秒操作加 45 秒保留页只余 15 秒用于提交准备，超时按缺证处理。
- 缺失、矛盾、图片或摘要不符时保持 unverified。单件可事先承诺 8 位小写十六进制短码的 SHA-256，仅在 Launcher 指令中提供短码。封存后专页显示的本地答复须与短码承诺、实际公开单号和成功放件动作相符，物理落点另判。全部吻合最多为 window_consistent。连续来源当前禁用 app_consistent 升级，后续仍需独立可核验的应用会话原始记录。同账号窗口和本地回执不能证明系统级操作者身份。
- `scan_top` 仅预留取证词表。工位触发、止挡归属、跨件负例与重渲尚未联验，不能作为已上线能力。

## 9. 边界

没有正式实时整批或未见成绩。软袋按刚体处理，没有圆筒。可达性只做静态筛选。同用户运行，没有系统级输入来源验证。
