# evaluation：样本、批次登记与独立物理评分

第四阶段的验收端：

- 为真实工位（`sim/scene.py`）生成可复现的样本集；
- 前置登记批次；
- 在批次结束后用独立进程，从只读的轨迹、扫码帧和日志判分。

本目录不写策略，不改 `cockpit/`、`sim/`、`telemetry/`、`perception/`、`scripts/`。

**现状（2026-12-17）**

- 只有开发集，没有正式种子，也没有任何正式成绩。
- 协调者要求本 Mac 停止一切仿真和渲染后，真实轨迹试判（`trial.py`）和 cockpit 集成测试（`test_integration.py`）**都没有运行**，留到 Windows PC 上执行（第 7 节）。
- 本机只跑了不启动仿真的测试和静态检查。另外只读分析了 G1 评审者录好的 4 个包：读数组，不步进、不渲染。

## 1. 文件

| 文件 | 角色 | 作用 |
|---|---|---|
| `dataset.py` | audit | 生成开发集；冻结后按一次性种子生成未见集。输出工位输入、公开路由表、只给评分端的真值 |
| `grade.py` | audit | 登记批次（`register`）；独立评分（`grade`）；汇总（`summarize`，一次只收一个来源） |
| `faults.py` | plant | 故障注入钩子（漏气、断气），只在受控仿真进程里运行，经 `run_batch(plant_hook=...)` 传入 |
| `trial.py` | audit | 真值驱动的物理试判：用真实 `Sim`、技能和记录器产生已知意图的轨迹，再交给 `grade.py` 判分。来源标为 `oracle_truth`，不是成绩 |
| `test_evaluation.py` | audit | 26 项不启动仿真的测试 |
| `test_integration.py` | audit | 与 cockpit 的集成测试，需设 `SKYARM_RUN_SIM=1`，会启动仿真 |

所有缓存和产物都写在 `evaluation/out/`，该目录被 git 忽略。

## 2. 启动

在仓库根目录执行。macOS 用 `sim/.venv/bin/python`，Windows 用 `sim\.venv\Scripts\python.exe`，下文统一写成 `PY`。环境与 `sim/` 相同：MuJoCo 4.1.0、zxing-cpp 3.2.2、numpy、Pillow，没有新增依赖。代码只用 `pathlib` 处理路径，不依赖 shell。

```sh
PY -I -m unittest discover -s evaluation -t evaluation -v      # 不启动仿真的测试，约 0.5 s
PY -I evaluation/dataset.py dev                                 # 开发集 -> evaluation/out/dev，约 0.2 s
PY -I evaluation/grade.py register --truth evaluation/out/dev/truth/truth.json \
     --source script --clock continuous --registry evaluation/out/registry   # 打印 register_sha256
PY -I evaluation/grade.py grade BATCH --truth evaluation/out/dev/truth/truth.json \
     --registry evaluation/out/registry [--partial]             # 报告写到 evaluation/out/grades/<batch_id>/
PY -I evaluation/grade.py summarize R1.json R2.json             # 同一来源、同一样本集才能汇总
```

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
- 掉落：碰到地面；或机器人刚松开后无接触飞行 ≥0.1 s（约 49 mm）。由出口板滑入料箱时，飞行前接触的是出口板而不是机器人，所以不算掉落。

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
- 有证据：也只写"在 Skydive 会话期间完成，应用内记录与会话记录一致，未做系统级来源验证"。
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

**未见集（本轮未生成）**

1. 冻结 `evaluation/` 及代码、阈值，打标签。
2. 由没有写生成器的进程执行 `python -c "import os;print(os.urandom(32).hex())" | PY -I evaluation/dataset.py unseen --freeze-tag TAG --ledger LEDGER --out DIR`。
   - 要求 `evaluation/` 没有未提交的改动。
   - 种子只从标准输入读一次，不落盘。
   - 台账只记 `SHA256(冻结提交 ‖ 种子)`；同一冻结提交第二次登记会被拒绝（有测试）。
3. 提交台账后，再按第 2 节登记批次、开跑。

**盲集保密边界**

| 公开 | 保密 |
|---|---|
| 生成规则和分布（本文件和源码）；路由表（含诱饵）；样本的物理外观（面单本来就要被看见） | 种子；`truth.json` 里每件的类别、应到出口、故障安排 |

- 真值目录建成 0700。但所有进程都在同一用户下运行，这挡不住同用户读取，只能写"未发现越界"。
- 工位进程只接收 `station_input.json`。故障表只交给在受控仿真进程里运行的钩子。
- 开发方知道生成规则，未见的是实例，不是分布。
- 生成者可以先试多个种子再登记一个，预先散列防不住（0001 第 11 节）。

## 6. 本机结果

**不启动仿真的测试（本机，1 次）**

`test_evaluation.py` 26 项全部通过；`test_integration.py` 的 4 项因为需要仿真而跳过。用时 0.5 s。覆盖：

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

- 四个包都没有危险碰撞，模型核查无问题。
- 四个包的实时比都在 2.9–9.5 之间，都没有按墙钟节拍运行。按本评分，它们不能作为连续计分批次。

**性能（本机，只是量级）**

| 操作 | 耗时 |
|---|---|
| 读 14184 步、23.6 万条接触的包 | 0.06 s |
| 支撑与碰撞分析 | 0.03 s |
| 生成开发集 | 0.2 s |

重放加重渲染一帧 3840×2880 的耗时未测。

## 7. 待在 Windows PC 上运行（本机不跑）

```sh
PY -I -m unittest discover -s evaluation -t evaluation -v                  # 先确认 26 项在 Windows 上通过
set SKYARM_RUN_SIM=1   (PowerShell: $env:SKYARM_RUN_SIM="1")
PY -I -m unittest discover -s evaluation -t evaluation -p "test_integration.py" -v   # cockpit 集成 4 项
PY -I evaluation/trial.py                                                    # 8 个真值驱动的物理试判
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

**未验证、需要在 PC 上首先确认的：**

1. cockpit 帧重渲染能否在 0.5 灰阶内复现。Windows 和 macOS 的 OpenGL 不同；同一台机器上录制和评分应当一致，跨机器不保证。
2. 从检查点重放到帧的 `step`，位姿要逐位一致。
3. `trial.py` 的各个技能动作在新的 sim 版本下能否完成。场景失败时，`summary.json` 会写出 `oracle_ok=false` 和原因；那是工位侧的问题，不是评分的结论。

## 8. 真实缺口

- 真实轨迹试判和 cockpit 集成测试都没有运行，没有任何真实批次的整批评分结果。
- 30 件的整批要靠 cockpit 进料：`to_parcels` 只能把放得下的几件同时摆上 2 m 皮带。
- 料箱几何：C、D、Q 料箱在 y 方向互相重叠，D 口大箱擦到 C 壁就判为无法归属。这是有意保留的严格规则，应由仿真修改料箱几何，不放宽评分。
- 规则阈值（0.5 mg、0.1 s、10 mm、0.5 s、渲染差 0.5 灰阶）是冻结前的设计值，没有用开发集数据校核。
- 软袋按刚体处理，没有圆筒；可达性只是静态规则。
- 整批 90 min 的包会把全部步数据读进内存，可能达到数 GB；没有做分段流式处理。
- 同用户运行，隔离有限；没有做系统级输入来源验证。
