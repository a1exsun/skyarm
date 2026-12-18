# Skydive 工程清单复核 · 2026-12-18

| 口径 | [首轮索引 9b1147f](https://github.com/LambdaHumanoid/Awesome-skydive-robotics/tree/9b1147f674a8ae228dc2213203248fa069cc55ce) | [本次复核 b3f4a2e](https://github.com/LambdaHumanoid/Awesome-skydive-robotics/tree/b3f4a2e8b93436d8737a4faf0f79dc62fd101fa3) |
|---|---:|---:|
| README 展示的项目与演示 | 179 | 212 |
| data/resources.json 全部资源 | 202 | 235 |
| kind 为 project | 21 | 29 |
| kind 为 video | 162 | 187 |
| 按 check_clones.py 的 repos_in 和 decide 提取、消除改名后的 GitHub 仓库 | 37 | 45 |

首页计数直接抄自各次 README。资源条数、项目类型、视频条数和代码仓库数分开统计。首轮 [14 仓源码分析](REPORT.zh-CN.md) 与 [逐条筛选](index-triage.tsv) 固定不变。首轮的 14 个中有 10 个出现在 project 分类，另 4 个通过关联资源选入。SkyRUA 和 ThreadRUA 同源。对已克隆工程做了静态代码交叉阅读，未逐个执行第三方控制台。

新增 8 个项目里，本次另克隆两个分拣实现，目录 research/work/sky1218，独立于首轮清单。下表只涉及源代码和演示说明，没有第三方实跑成绩。

| 工程 | 对照结果 | SkyArm 应采用的部分 |
|---|---|---|
| [Armature](https://github.com/arpitg1304/armature/tree/dada9723fd9324edb4f8f67e108b1ed7d0d69de7) | [双色示例](https://github.com/arpitg1304/armature/blob/dada9723fd9324edb4f8f67e108b1ed7d0d69de7/scripts/sorting-example.js#L1-L28)用两块 40 mm 方块，配置为运动学模式。[放置检查](https://github.com/arpitg1304/armature/blob/dada9723fd9324edb4f8f67e108b1ed7d0d69de7/src/authoring/policy-objective.js#L87)与规划分开。 | 学习同屏提交计划和逐件验收。该示例不足以验证混流接触力。 |
| [Embodive](https://github.com/AnAQwQ/Embodive/tree/b45a647cb11dbb43279af86cb9ede386b54b34a5) | [submit](https://github.com/AnAQwQ/Embodive/blob/b45a647cb11dbb43279af86cb9ede386b54b34a5/embodive/agent_api.py#L109-L135)绑定请求和 RGB 摘要，只接一次回答，过期或视图变化即拒绝。[恢复流程](https://github.com/AnAQwQ/Embodive/blob/b45a647cb11dbb43279af86cb9ede386b54b34a5/experiments/g1/g1_recover.py#L94)区分换路与重做。README 披露使用非官方 Freefall。 | 借鉴读图分组、过期作废和重新观察。官方本机 Skydive 操作仍需另验。 |

余六项只看了目录描述。DexDive 是转笔，skydive-AV 和 skydive2car 是驾驶或导航，skydive-linux-ur5e、Skydive4Real 和 -skydive-ur3 可作为后续机械臂控制与记录对照。未计入上述源码阅读数量。

当前差距在操作入口。原 J02 的单件专窗能接收外部点选、确认、选道和执行。M01 的 sim/mix_trial.py 直接调用 mix_flow.decode 选道，预览读取封存轨迹。没有一次来自官方启动器的混流请求与执行配对。下一项验证只追踪这条链。保留公开传感器读数，要求外部操作者指定物件、给出出口并确认，控制器验证后执行，独立按接触和位移核实。禁止将默认选道、脚本输入或旧单件档充当混流实测。
