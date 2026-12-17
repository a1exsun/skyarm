# Skydive 机器人工程深度对照（SkyArm 首轮里程碑 1/2）

核查日期 2026-12-17。本文只基于下列固定 SHA 的源码静态阅读。没有执行任何第三方仓库的代码、脚本或提示词，没有启动 Skydive、模拟器、GPU 服务或真机服务。所有“文件:行”都相对于 `research/clones/<目录>/`。所有数字都抄自源码或其 README，作者自报的成绩没有复现。

## 1. 结论摘要

- 索引 `LambdaHumanoid/Awesome-skydive-robotics@9b1147f`（CC0-1.0）的 `data/resources.json` 共 202 条。按 GitHub 仓库归一（含改名）后共 37 个不同仓库。本轮克隆 14 个有实现代码的工程，形成 13 条独立谱系，SkyRUA 在其中。其余 23 个逐一排除并写明理由。索引本身不计入。逐条结果见 `research/index-triage.tsv`：78 条落在已克隆仓库，27 条落在排除仓库，97 条是小红书、X 等平台的帖子，没有仓库。
- 与“固定工位双臂快递分拣”最相关的三件事都已经有可读的实现。一是把仿真暂停在决策间隙，二是让双臂真正并发但先做间隙预测，三是对策略只给像素和关节读数、评分只由仿真器独立给出。对应实现分别是 SkyRUA/Harness、ThreadRUA/skydive2robot、Harness/Robodive/RoboDojo。
- 主要架构争议：暂停时钟和实时时钟之争、Python 代码作动作和受限技能之争、双臂串行、分区和并发间隙之争、抓取辅助是否让成功率失真，以及许可证限制（GPL、无许可证的工程只能借鉴思路）。见第 7 节。
- 部署约束：SkyRUA 和 ThreadRUA 的沙箱依赖 Linux Landlock 和 x86_64 seccomp，RoboDojo 依赖 NVIDIA RTX 和 Isaac Sim 5.1。本机 macOS arm64 两者都跑不了。MuJoCo 系工程（robo-panda、skydive-in-robotics、DexJoCo、SkydivetoLab、Embodied-RUA）是本机可行的复现路径，但本轮没有运行。

## 2. 来源、固定与校验

| 项 | 内容 |
|---|---|
| 克隆方式 | `git -c core.hooksPath=/dev/null clone --depth 1 --single-branch --branch <b> --no-recurse-submodules`，环境变量 `GIT_LFS_SKIP_SMUDGE=1`、`GIT_TERMINAL_PROMPT=0` |
| 存放 | `research/clones/<owner>__<repo>/`，已被 `.gitignore` 忽略，不入库 |
| 清单 | `research/clones.manifest.json` 记录仓库、URL、分支、目录、40 位 SHA、是否 fork、SPDX、许可证文件及其 SHA-256、谱系、角色和对应的索引条目 id；另含 23 条排除理由和两条改名别名 |
| 校验 | `python3 -I research/check_clones.py`，退出码 1 表示有问题，每行一个问题。它检查克隆数至少 10 个且必须包含 SkyRUA，检查 repo、dir、url、sha 不重复（repo 不区分大小写），检查 HEAD 与清单 SHA 一致、origin 与 URL 一致、工作区未改、代码文件至少 5 个（否则按空壳拒绝）、许可证文件哈希不变、不是 fork、目录里没有未登记的目录，并要求索引中每个仓库要么已克隆、要么写明排除理由，排除项不能是陈旧项 |
| 负例 | `research/test_check_clones.py` 用临时本地仓库覆盖以下情形：缺失、不足 10 个、缺 SkyRUA、重复（含大小写变体）、磁盘上 SHA 漂移、清单中 SHA 漂移、fork、工作区已改、空壳、未分类、陈旧排除、许可证被改 |
| 总门禁 | `bash scripts/check.sh` 依次运行 ruff 检查和格式检查、语法门禁、上述测试、commitlint（范围 `55b6d55..HEAD`）、`scripts/gate-negatives.sh` 和真实克隆校验 |

### 2.1 克隆证据

| # | 工程 | 分支@SHA | 许可证（文件） | 代码文件 | 谱系 |
|---|---|---|---|---|---|
| 1 | HexaFuture/SkyRUA | main@4e645c2995da | Apache-2.0（LICENSE+NOTICE） | 77 | L01 HexaShell 系 |
| 2 | cskrren/ThreadRUA | main@54dceb3561d2 | Apache-2.0（LICENSE+NOTICE） | 66 | L01，NOTICE 声明改编自 SkyRUA@4c8f20d，已用 GitHub API 核实该提交存在 |
| 3 | DAGroup-PKU/PyRUA-Lean | **Skydive**@80838c818d8c | Apache-2.0 | 104 | L02 |
| 4 | by-luckk/skydive-robot-harness | main@078a2cd803f4 | MIT | 72 | L03 |
| 5 | Hooraydaydayup/skydive2robot | main@1cf31d38a41c | **无** | 33 | L04 |
| 6 | vegetabledogzy/robo-panda | main@6952f4c2d143 | Apache-2.0，部分资产 CC BY-SA 4.0 | 114 | L05 |
| 7 | Roboparty/skydive-RUA | main@1c0b1e301d32 | **GPL-3.0-only** | 39 | L06 |
| 8 | 619lyz/skydive-in-robotics | main@5ec0550ab250 | MIT | 24 | L07 |
| 9 | Liang-ZX/SkyDive-RUA-DexJoCo | main@90fdd5dcdc00 | 只有 LICENSE.DexJoCo（上游 MIT），本仓库自身许可证不明确 | 5 | L08 |
| 10 | RLinf/RUABench | main@4defb6d2d73b | Apache-2.0 | 601 | L09 |
| 11 | OpenDCAI/Robodive | main@86b6f09d9f0f | **无** | 40 | L10 |
| 12 | HaochengWang23/SkydivetoLab | main@5f73ce8b3c98 | MIT（上游资产另有条款） | 33 | L11，原名 SkydiveLab |
| 13 | FBddcz/Embodied-RUA-Skydive | main@ba043a36bbdd | MIT | 38 | L12，抽取自 FBddcz/embodied-jev@a5470b7 |
| 14 | RoboDojo-Benchmark/RoboDojo | main@d419d611ff7c | MIT（资产 Apache-2.0） | 133 | L13，上游基准 |

完整 40 位 SHA 以清单为准。表中每个工程都已登记许可证文件的哈希；没有许可证文件的工程填 null，这类工程只用于理解思路，不复制代码。

### 2.2 谱系判定依据

“独立谱系”指没有声明的代码派生关系，也不是 GitHub fork。依赖同一上游（RoboDojo、XPolicyLab、DexJoCo、Freefall）不算同一谱系。

- L01：SkyRUA 的 NOTICE 写明 kernel、robot、motion、vision、xpl 都来自 HexaShell。ThreadRUA 的 NOTICE 写明改编自 SkyRUA。
- PyRUA-Lean 和 SkydivetoLab 都使用非官方的 Freefall 客户端，但这是第三方依赖，两边代码各自独立。
- 619lyz/skydive-in-robotics 与 gulucaptain/skydive-GUI 是 fork 关系，后者排除。

## 3. 索引全量筛选

筛选标准：必须是可克隆的 GitHub 仓库，至少有 5 个实现代码文件，不是 fork 或镜像，不是索引或网站，与固定双臂操作、MuJoCo 或 RoboDojo 仿真、任务评测与回放直接相关。真机专用、人形、无人机按“不在本轮范围”排除。另外核对了索引中的 README、docs、projects、papers，其中出现的 GitHub 链接都已被 resources.json 覆盖，剩下的只有 `owner/project`、`test/*` 这类模板占位。

| 排除仓库 | 理由 |
|---|---|
| Admire-ljb/AeroDive | 无人机导航，不是机械臂，无许可证 |
| Hu-xiao-max/robot_skydive | 只有 12 个文件，是钢琴视频的配套脚本，无许可证 |
| Intelligent-Interaction/RoboTenon | 面向 Galbot 真机，无许可证，本轮禁止真机路径 |
| MuQY1818/Skydive-Robot-Use | 单臂 tkinter，7 个代码文件，已被 L07 覆盖 |
| QiuQiuCave/Humanoid-Use-Agent、ShengqianChen/Skydive-Humanoid、jinjjm/graspdock、ryanrahman27/taku-live、swirl-uk/BiGym2 | 人形机器人或单臂，不是固定双臂工位 |
| RoboAgentLab/RoboAgentLab.github.io | 网站仓库 |
| RoboProbe/RoboProbe | RoboDojo 上的探测基准，与 L09、L13 重叠，列为缺口 |
| TianyuCodings/NanoSkydive | 单臂 MuJoCo，与 L05、L07 重叠，列为缺口 |
| Wanli-Lee/awesome-skydive | 另一个索引 |
| google-deepmind/mujoco、mujoco_menagerie | 引擎和资产，属于依赖 |
| gulucaptain/skydive-GUI | L07 的 fork |
| jimmy-h16/skydive-RUA-interface | 默认模拟器自己生成反馈，无许可证 |
| linker-bot/linker-sim-mujoco | 灵巧手视频的配套仿真 |
| monicaffy108-alt/skylive-so-arm101 | 14 个文件，接近空壳，无许可证 |
| phy17/RoboSky | 许可证 NOASSERTION |
| roboclockai/roboclock | 只作视频引用，实时评测与 L09 重叠，列为缺口 |
| showlab/Show-Harness | 约 518 MB 的通用 harness，MVP 已借鉴其受限技能思路，列为缺口 |
| tzhazuma/agentic-sim2real-repro | 一份原型报告，无许可证 |

## 4. 逐项 trace

每项按“输入 → 决策 → 物理动作 → 评测”的链路列出关键符号，随后是复现依赖、快递适配、失败模式和取舍。

### 4.1 SkyRUA（深读见第 5 节）

浏览器或 HTTP 提交 Python → 沙箱 worker 执行 → `robot.goto` 等 11 个调用（`skyrua/robot/host.py:30 CALLS`）→ `Driver.goto` 做逆解和路径规划（`skyrua/motion/driver.py:332`）→ 生成关节目标 → `Bridge.act` 交给 XPolicyLab 的 `get_action`（`skyrua/xpl/bridge.py:89`、`:47`）→ RoboDojo 执行 `take_action` → `_verdict` 读取 success 和 progress（`xpolicylab/SkyRUA/deploy.py:42`）。

### 4.2 ThreadRUA

- trace：左右臂各有一个沙箱和一个驱动，`Parallel.spawn` 启动作业（`threadrua/board/parallel.py:143`）。`advance` 只写本臂那一半的目标后等待（`:317`）。唯一的写者 `clock` 合并两臂的待执行目标（`:340`）。执行前在插值 t=0.5 和 t=1.0 两点计算连杆最小间距 `clearance`（`:327`），小于 `NEAR_ARM_M=0.08` 米就中止整局（`threadrua/motion/driver.py:46`，`parallel.py:369`），然后才调用 `host.act`。
- 依赖：Linux x86-64、Python 3.11、Landlock、seccomp、Mesa EGL。内置 preview 用简化接触和本地评分，覆盖一个 RoboDojo 任务的 6 个布局。
- 快递适配：左臂托件、右臂翻转扫码的交接正好需要“释放臂撤离后接收臂再启动”的节拍。0.08 米阈值可以直接作为双臂交接的软互锁参数。
- 失败模式：只在 t=0.5 和 1.0 两点检查，大步长时中间可能穿模；间隙不足时中止整局而不是重规划，代价高；预览评分不是 RoboDojo 官方评分。
- 取舍：换来了真实的双臂并发，代价是只有单一写者时钟，还多了 22 ms 和 5 ms 的会合等待窗口（`:358`、`:360`）。

### 4.3 PyRUA-Lean（Skydive 分支）

- trace：仿真相机拼成 1280×720 的 HUD，以 15 Hz 编码推流（`src/pyrualean/skydive/runtime.py:461 _transmit`），经 Rust Freefall 的 WebRTC/SCTP 到达 Skydive。Skydive 的动作经 `dispatch`（`:381`）进入 `_decode`（`:335`）：click 映射为 `back_project` 像素反投影到三维（`hud_canvas.py:111 camera_pixel`），按键映射为 state、home 或夹爪，文本经 `parse_calls` 做 AST 白名单解析，只允许字面量参数，`max_calls=1`（`:59`）。然后执行 RobotBase 原语。评测由 `robodojo_judging.derive`（`src/pyrualean/robodojo_judging.py:170`）从 RoboDojo 任务源码里静态提取阈值写进任务卡，`eval/run.py:203 run_robodojo` 批量运行。
- 依赖：Linux、Python 3.11 以上、Rust 2024、FFmpeg libx264、SAM3，还需要登录开通 Skydive 的 ChatGPT 账号（Codex CLI）。这是外部服务，本轮禁止使用。
- 快递适配：AST 白名单加字面量的文本动作，比 MVP 的 JSON 技能更有表达力，又不执行任意代码。15 Hz 推流和点击反投影适合做传送带上的视觉定位。
- 失败模式：`_EVENT_BYTES=7500`（`sim_pipe.py:13`），长提示会被分片；反投影依赖深度，反光或透明包装会失败；依赖非官方协议客户端，协议变化后整条链会断。
- 取舍：实时视频换掉了回合制截图，降低了延迟，但必须依赖外部服务，复现门槛最高。

### 4.4 skydive-robot-harness

- trace：观测经 `safe_observation` 白名单（`policy_io.py:26`）只放行三路 RGB 和关节、夹爪状态，异常时 fail closed。命令经 `joint_target` 以 25 Hz 生成关节目标（`:58`），每条命令可以跨多个 40 ms 步。MuJoCo 算运动学，Isaac Sim 在远端 GPU 上算物理。评分由 `finalize` 复用 EvalEnv 的终止判定，同时输出 valid、success、score 和 reason（`sky_score.py:13`），不稳定的 episode 判为无效。回放由 `replay` 重新发送记录的请求，并与 `reference/<task>/result.json` 比较（`replay.py:11`）。`./reproduce` 默认离线核对哈希并重算 RESULTS（`reproduce:9`）。
- 依赖：报告模式只需 Python 3.9 以上；check 需要 3.12 和 X5 URDF；replay 需要 Isaac Sim worker；live 需要 Skydive。
- 快递适配：观测白名单、valid 与 success 分离、SHA256SUMS 加 `reproduce` 的证据链，可以直接作为 SkyArm 评测的“结果可复查”模板。
- 失败模式：物理在命令之间暂停而墙钟继续走，节拍类指标会失真；选择“最近一次成功”的展示有选择偏差，作者自己也说明了这一点。
- 取舍：离线可复查性强，但实时性没有被评测。

### 4.5 skydive2robot（无许可证，仅借鉴思路）

- trace：浏览器按钮生成 JSON，`parse` 严格校验：拒绝重复键，字段集合必须精确，位移只能取 1/5/10/20/50/100 mm，角度只能取 1/5/15/30/90 度（`bridge/protocol.py:31`）。双臂动作先用 `_resample` 限制关节步长（`adapter/skydive_bridge/robot.py:75`），再用 `_x5_clearance` 沿采样路径计算到 X=0 的最小有符号距离，实现分区保守保护（`:25`）。之后进入 RoboDojo 循环（`adapter/skydive_bridge/episode.py:23`）。
- 快递适配：离散步长加精确字段校验，是给外部 agent 开放动作时最小的攻击面。X=0 分区也是双臂工位最简单的互斥方案。
- 失败模式：分区禁止了交接区域内的协作；离散步长导致精细对位很慢；按住式控制依赖 hold_ping 保活。

### 4.6 robo-panda

- trace：浏览器里用 WASM 运行 MuJoCo 双 Panda。agent 只拿到截图 PNG，返回鼠标动作（`agent/parallel.mjs:73`），页面网络除了内存里的应用之外全部 `route.abort()`（`:81`），有 action-limit 和看门狗超时，trace 只存图像哈希和动作。Python 版 `Session.advance` 把每个事件变成有限脉冲加自由沉降（`evaluation/session.py:29`）。评测 `verdict` 检查数值有限、稳定帧数、直立度和支撑关系，并要求双手回到 home 环（`src/judge.js:129`、`:125`）。
- 快递适配：“松手后物体静止才计分，并要求双臂归位”的判据可以直接迁移到包裹放到出口后的稳定性检查。页面网络隔离可以用来做盲测。
- 失败模式：软件 WebGL 截图在高负载下会卡住；阈值硬编码（例如 0.016 m、0.98）；300 秒时钟在 agent 思考时也在走。

### 4.7 Roboparty skydive-RUA（GPL-3.0，仅借鉴思路）

- trace：模型异步提出下一动作。执行器每个伺服周期都调用 `valid` 检查动作租约（`rua/policy.py:343`）：动作未超时、画面未过期、未暂停、未中断，任何一项失败都撤销。`predict_next` 允许对已知终点做一次投机预测（`:363`）。`feedback` 只有在 `endpoint_ok=True` 并且完成时才保留投机动作，否则丢弃（`:383`）。运行时二进制按摘要校验（`rua/runtime.py:62`）。
- 快递适配：动作租约、画面新鲜度和终点核验后才释放下一条命令，是传送带实时场景下防止“按旧画面动作”的关键机制。
- 失败模式：README 自报 2/6 通过 100 mm 抬升，阈值附近的失败（99.83 mm）说明终止判断依赖 agent 自己判断；Go 服务和 WebRTC 增加了部署面。

### 4.8 skydive-in-robotics

- trace：浏览器里用 WASM MuJoCo 和 Three.js 渲染，可选的本机 Python 桥 `valid_call` 对每个方法的参数个数、类型和向量维度做白名单检查（`bridge/server.py:52`）。`handle_request` 只接受 127.0.0.1 或 localhost 的 Host，并检查同源 Origin 和 Sec-Fetch-Site（`:229`）。双臂任务 lift_pot 和 stack_blocks_two 移植自 RoboTwin（`web/dual/tasks.js:65`）。
- 快递适配：Host、Origin、Sec-Fetch-Site 三重本机同源校验，可以用来防止浏览器 DNS rebinding，SkyArm 的回放页如果接入本机服务应照此实现。
- 失败模式：没有独立评测器，成功由页面任务逻辑判断。

### 4.9 SkyDive-RUA-DexJoCo

- trace：键盘 → `Hand.adjust` → 23 维（单臂）或 46 维（双臂）动作 → `Session.tick` 推进物理（`control.py:126`），其中有意把 `step_count` 清零以绕开基准的时限（`:139-141`）。`save` 和 `undo` 用 `mj_getState`、`mj_setState` 加任务标志实现撤销（`:148`、`:161`）。POST 只接受本机 Host（`app.py:261`）。
- 快递适配：整态快照加撤销可以支持人工示教和失败回滚演示，但不能出现在评测路径里。
- 失败模式：清零 `step_count` 后基准的时限失效，结果不可当作基准成绩；本仓库许可证不明确。

### 4.10 RUABench

- trace：`PolicySpec` 声明策略种类（vla、wam、agent）、端点和控制频率，默认 20 Hz（`ruabench/runner/evaluation/policy_spec.py:15`）。`RealtimeGuard` 和 `_TimingSignal` 对滞后和图像年龄设警告线、宽限和硬上限，超出后抛出 `RealtimeOverrun`（`ruabench/runner/rollout.py:80`、`:22`）。录制按 200 Hz 记录控制轨迹以供物理回放校验（`ruabench/runner/recording/episode_recording.py:7`）。
- 快递适配：四档时间制式（offline、0.125×、0.25×、1×）正好可以回答“暂停时钟得到的成绩是否代表实时节拍”。
- 失败模式：依赖 Isaac Sim 5.1 和 Isaac Lab 2.3.2，本机不可跑。

### 4.11 Robodive（无许可证，仅借鉴思路）

- trace：慢时钟云端规划（0.4–1.3 Hz）、中时钟 SAM3 RGB-D 跟踪（5–30 Hz）、快时钟轨迹融合（50–100 Hz）。`RGBDRingBuffer`（`src/async_clocks.py:144`），`IntentOverrideChannel` 支持中途改意图并记录中止延迟（`:198`）。RoboDojo 适配器在 `allow_sim_oracle=True` 时直接拒绝（`src/robodojo_env.py:1546`）。
- 快递适配：零 oracle 约束和“只用 RGB-D 加编码器”的观测口径应写进 SkyArm 的评测协议。
- 失败模式：README 用一个未公开模型做“对抗审计”并宣称 PASS，属于不可复核的自报，不能作为证据；单文件 5000 到 6000 行，维护风险高。

### 4.12 SkydivetoLab

- trace：任务端口场景里有一个 `grasp_assist` weld 约束，夹爪靠近样品时直接焊接（`scripts/task_ports.py:240`）。`checks` 输出逐项判据（`:209`），汇总时如果 success 与 checks 不一致就报错（`dist/modules/metrics.mjs:13`）。记录里包含场景和实现的 SHA-256 以及上游 revision。
- 快递适配：“success 必须等于全部 checks 通过”的一致性断言，以及在记录里写上实现哈希和场景哈希，可以直接采用。
- 失败模式：weld 抓取辅助会让抓取成功率失去物理意义，作者已在记录里标明 `grasp_model: proximity-gated weld`。

### 4.13 Embodied-RUA-Skydive

- trace：`submit` 依次检查会话归属、代际、命令幂等（同一 id 对应不同动作时拒绝）、上限 2000 条、状态为 ready、心跳不超过 2 秒、画面年龄不超过 1.5 秒、帧序号不早于上次动作，任何一项失败都停止，不排队（`src/skydive_rua/cockpit/session.py:111`、`:124`、`:128`）。服务只信任 localhost、127.0.0.1、[::1]（`cockpit/server.py:49`）。
- 快递适配：命令幂等、心跳加画面新鲜度、忙时拒绝而不排队这三条，是 SkyArm 接入外部 agent 时最少应有的控制面约束。
- 失败模式：成功只是观测到仿真器评估器给出的 success 事件，没有逐项判据。

### 4.14 RoboDojo（上游基准）

- trace：`EvalEnv.eval_one_episode` 动态导入策略包里的 `deploy.eval_one_episode`（`src/eval_client/eval_env.py:373`）。`is_episode_end` 在步数达到 `step_lim` 或 `success` 被置为 False 时做最终检查（`:1048-1072`）。分数由任务的 `get_score` 声明分级条件，经 `reward_manager.get_score` 计算（`env/reward_manager/reward_manager.py:728`），例如 stack_bowls 的 `step_lim=800`（`task/RoboDojo/tasks/stack_bowls.py:9`）。布局按种子文件枚举（`env/seed_manager/seed_manager.py:45`）。
- 注意：子模块 XPolicyLab、IsaacLab、curobo 没有克隆（按规则不递归），所以策略服务端协议只能从 SkyRUA 和 PyRUA 的适配层反推。SkyRUA 声明使用 RoboDojo `87c8315`，与这里克隆的 `d419d61` 不同。

## 5. SkyRUA 深读

### 5.1 接口

- 页面和 HTTP：manager 负责大厅和代理，每个 episode 有自己的 HTTP 服务。只允许 11 个机器人调用（`skyrua/robot/host.py:30`），`dispatch` 在调用名不在白名单时直接拒绝（`:74`）。
- XPolicyLab：`Model` 只支持单环境，批量接口直接抛 NotImplemented（`xpolicylab/SkyRUA/model.py:36-40`）。`PolicyHost._check_robot` 要求 `action_type=joint`，并且只接受 ARX X5 双臂（`arm_dim [6,6]`、`ee_dim [1,1]`，`skyrua/xpl/adapter.py:26`、`:54`）。
- RoboDojo 补丁：通过 `ROBODOJO_LAYOUT_IDS` 精确指定布局（`scripts/robodojo-layout-ids.patch:8`）。

### 5.2 时钟

- 仿真时钟只在动作发生时前进。`Bridge.next_actions` 在 `poll_s=20` 秒内没有动作就回答 WAIT（`skyrua/xpl/bridge.py:47`，`deploy.yml:20`），`deploy.py` 在 `while _is_wait` 循环里反复询问（`xpolicylab/SkyRUA/deploy.py:83`），期间 RoboDojo 不步进。因此“看和想”不消耗步数，但这个成绩不能代表实时节拍。
- 墙钟只用于运维：空闲 3600 秒结束（`deploy.yml:18`，`board/episode.py:207 _loop`）；`wrap_up_s=30` 秒必须小于客户端 120 秒超时；单段代码 CPU 上限 120 秒、总时长 1800 秒（`skyrua/kernel/host.py:73`）。
- 真机没有暂停，单段代码最多 10 分钟；Franka 服务在 3 秒无人跟随时停止运动（`skyrua/real/franka/service.py:300 _watch`）。README 写明 URAI 没有这个看门狗。

### 5.3 并发

- XPolicyLab 请求线程和 episode 线程之间通过一个 `threading.Condition` 交接（`bridge.py:28`）。`act` 放入一个动作后阻塞，直到下一帧观测到达（`:89-99`），保证一动作对应一观测。
- 每个 episode 里代码串行执行：`submit` 在 `busy` 时直接拒绝（`board/episode.py:259-265`），不排队。双臂在 RoboDojo 中也是串行动作。真机才有 `robot.both`。双臂并发由 ThreadRUA 补上（4.2）。
- 结束竞态：`_raise_if_over` 收到 verdict 或 abandoned 后让等待的线程抛出 `EpisodeOver`（`bridge.py:118`）。

### 5.4 安全与隔离

- 三层沙箱（`skyrua/kernel/sandbox.py:1-17`）。Landlock 把文件访问限制在只读白名单加工作区（`:94`）。seccomp 只做 x86_64，禁止新建 socket、exec、fork 和发信号（`:230`）。Python 层的 import 白名单和 open 限制（`:258`）只用来给出清晰报错，不是安全边界。拿不到锁就不运行代码。
- 资源限制：单文件 256 MB，地址空间 24 GB（`skyrua/kernel/worker.py:30`、`:244-245`）。卡死时 `SIGKILL` 整个进程组（`kernel/host.py:145`），变量全部丢失并在结果中说明。
- 进程通信用预先创建的 Unix socketpair。host 发 pickle，worker 只回 JSON，并在读取时校验（`kernel/wire.py:1-5`），不信任方向的数据不走 pickle。
- 访问控制：默认只监听回环地址，非回环地址必须配 key，并用 `compare_digest` 比较（`board/manager.py:65`、`:356`）。episode 内部服务使用独立 token（`board/episode.py:445`）。Franka 服务在非回环地址无 token 时拒绝启动（`real/franka/server.py:162`），请求要带 Bearer（`:69`）；不加 `--allow-motion` 时只规划不运动（`service.py:70`）。
- 未防住的情形（README 自述）：可以探测路径是否存在和文件大小，可以把磁盘写满；明文 HTTP。

### 5.5 评分

- 唯一的评分来源是 RoboDojo。`_verdict` 读取 `env.success[0]`，成功时 progress 记为 100，否则取 `reward_manager.get_score()`（`deploy.py:42-55`）。策略拿不到物体位姿、深度和分数（README 的“How it works”一节）。
- 人工按 Finish 时，`_close_out` 先把 `success` 置为 False，再调用 `is_episode_end`（`deploy.py:63-70`）。结合 RoboDojo 的 `is_episode_end`（`eval_env.py:1056-1068`），`success=False` 会触发 `final_check=True` 的最终奖励，只要奖励达到 1 就仍判成功。所以“提前结束必判失败”的担心不成立。这个结论由两份源码交叉推断得到，没有运行验证。
- 记录：`results/<run>/…/result.json`、`cells.jsonl`、`states.jsonl`、`events.jsonl`、`frames/`（`skyrua/records.py`，`board/episode.py:230 _wrap_up`）。

### 5.6 部署限制

- 需要 Linux x86_64，内核 5.13 以上且开启 Landlock。需要 NVIDIA RTX（Isaac Sim 5.1），每个 episode 约 8.5 GB 显存和 10 GB 内存，启动 1 到 3 分钟。需要 conda、RoboDojo `87c8315` 和 XPolicyLab `30b2d4a`。
- GPU 准入：最近十分钟内至少有 10 GB 空闲显存才放行，其他人的 RoboDojo 评测也计入 `--per-gpu`（`board/runs.py:584 room`）。
- 本机 macOS arm64 不满足沙箱和 GPU 两项条件，SkyRUA 无法在 SkyArm 主机上原样运行。真机部分本轮禁止。

## 6. 横向对照

| 维度 | SkyRUA | ThreadRUA | PyRUA-Skydive | Harness | skydive2robot | robo-panda | Roboparty RUA | Robodive | RUABench | SkyArm MVP |
|---|---|---|---|---|---|---|---|---|---|---|
| 时钟 | 决策时暂停 | 共享时钟，单一写者 | 15 Hz 实时 | 命令间暂停 | 按命令步进 | 墙钟 300 秒 | 实时，0.996× | 三时钟 | 四档可选 | 离散事件 |
| 动作粒度 | Python 代码 | 每臂 Python | 单原语 | 文本命令 | 离散步长按钮 | 鼠标 | JSON 点击 | 流式轨迹 | 策略接口 | 受限技能 JSON |
| 双臂 | 串行 | 并发，间隙 0.08 m | 串行 | 串行 | X=0 分区 | 可同步 | 单动作 | 双臂 | 双臂组 | 单锁互斥 |
| 观测口径 | 像素加本体状态 | 同左 | 像素加深度反投影 | 白名单 | 三相机 | 截图 | 三相机 | RGB-D，无 oracle | 由策略决定 | 合成图像 |
| 评分来源 | RoboDojo | 本地预览 | 基准评测器 | RoboDojo 加 valid | RoboDojo | judge.js | RoboDojo | 各基准 | 原生 0–100 | 规则断言 |
| 隔离 | Landlock、seccomp | 同左 | AST 白名单 | 观测过滤 | 字段白名单 | 页面断网 | 动作租约 | 禁用 oracle | SLA 守卫 | 技能白名单 |
| 代码可复用 | Apache | Apache | Apache | MIT | 不可 | Apache | GPL 传染 | 不可 | Apache | 自有 |

## 7. 架构争议

1. **暂停时钟还是实时时钟。** SkyRUA、Harness 和 SkydivetoLab 都在决策时暂停物理，成绩反映的是能力，不反映节拍。Robodive、Roboparty 和 robo-panda 保持实时。传送带分拣本质上是实时的，所以 SkyArm 至少应同时报告 offline 和实时两档（参照 RUABench）。如果只用暂停时钟，不能宣称吞吐量。
2. **代码作动作还是受限技能。** SkyRUA 允许任意 Python，必须配套 Landlock 和 seccomp，而这在 macOS 上不可用。PyRUA 的 AST 字面量单原语、skydive2robot 的离散步长和 MVP 的 JSON 技能更容易审计。建议 SkyArm 保持受限技能，参考 PyRUA 的 `parse_calls` 扩充参数，不引入代码执行。
3. **双臂互斥方式。** 有三种：串行（SkyRUA）、分区（skydive2robot）、并发加间隙预测（ThreadRUA）。快递的交接区天然重叠，分区会挡住交接；并发需要可靠的连杆模型。MVP 的单锁更接近串行。争议在于首轮 MuJoCo 仿真是否就引入 ThreadRUA 式的时钟。
4. **抓取辅助。** SkydivetoLab 用 weld，SkyRUA 遇阻时停止（`Stall`，`motion/driver.py:202`）。任何吸附或焊接式辅助都必须在结果里标注，并且不能和纯接触抓取的成绩混在一起统计。
5. **评测真值和策略观测的边界。** Harness、Robodive 和 SkyRUA 都把仿真器真值留给评测器，不给策略。SkyArm 的 MVP 用规则断言作评测，接下来应把“策略可见量”和“评测真值”分进两个独立模块。
6. **许可证。** Roboparty 是 GPL-3.0；skydive2robot、Robodive 没有许可证；DexJoCo 封装仓库自身许可证不明确。这四个只能借鉴设计思路，不能拷贝代码。Apache 和 MIT 工程可以复用，但要保留 NOTICE。
7. **外部服务依赖。** PyRUA、Harness live、SkydivetoLab 的真实运行都要用 OpenAI Skydive 账号，部分还依赖非官方 Freefall 协议。本轮禁止启动 Skydive，因此这些路径只做了静态阅读。

## 8. 覆盖缺口

- 没有克隆：Show-Harness（体积大，MVP 已参考）、RoboProbe、NanoSkydive、roboclock、HexaShell（SkyRUA 的上游，不在索引里）、URAI、XPolicyLab（RoboDojo 子模块）。所以 XPolicyLab 的 `ModelTemplate` 协议只能从适配层反推。
- 没有运行任何第三方测试或复现脚本，包括 Harness 的 `./reproduce` 离线模式，因为规则禁止执行第三方代码。所有作者自报的成绩都没有复现。
- 14 个工程中没有一个是快递或包裹场景。面单识别、翻面、出口路由都要在 SkyArm 内自行定义评测。
- 浅克隆看不到提交历史，谱系判断依据的是 NOTICE 声明和 GitHub fork 标记，不是共同祖先提交。

## 9. 对 SkyArm 的建议（本轮不实施）

1. 评测协议：沿用 Harness 的 valid/success/score/reason 四元组，加上 SkydivetoLab 的“success 等于全部 checks 通过”断言，并在记录里写实现、场景和资产的 SHA-256。
2. 控制面：采用 Embodied-RUA 的幂等命令 id、心跳不超过 2 秒、画面年龄不超过 1.5 秒、忙时拒绝，再加上 Roboparty 的动作租约思路（自行实现，不复制 GPL 代码）。
3. 双臂：首轮先串行加单锁，与 MVP 一致；把 ThreadRUA 的间隙阈值作为第二阶段的并发参考。
4. 时钟：仿真同时产出暂停和实时两档结果，参照 RUABench 的 RealtimeGuard。
5. 本机复现路线选 MuJoCo（与 `sim/` 已有的 MuJoCo 4.1 方向一致），不依赖 Isaac Sim 或 Landlock。
