# NERO 双臂台架独立重积分

2026-12-17，本机 Mac、MuJoCo 4.1.0、单进程串行。五个原包的 59,500 行及
380,629 条有序接触均逐位一致。前四包只覆盖最后一步的积分前状态及其同步的力、
位姿和接触，末次积分后的状态缺失，未补写。仅补测包还核对了末次积分后的
`final_t`、`final_qpos` 和 `final_qvel`。

| sim/out/nero 下的包 | 步数 | 接触数 | 终态 |
| --- | ---: | ---: | --- |
| base | 8,500 | 33,988 | 未记录 |
| left | 12,750 | 87,003 | 未记录 |
| right | 12,750 | 87,003 | 未记录 |
| left_mu03 | 12,750 | 87,302 | 未记录 |
| left_parcel | 12,750 | 85,333 | 一致 |

## 输入和复核

`telemetry/nero_replay.py` 在包外固定各 `report.json` 的 SHA-256，连带固定
`scene.xml`、`model.npz`、`trace.npz`、装配参数及两份生成源码摘要。
源码对应 `4f19cc7:sim/nero.py` 和 `23cc5b2:sim/nero_trial.py`，补测的后者为
`9024d76:sim/nero_trial.py`。可用 `git show 提交:路径 | shasum -a 256` 复核。
重放不导入这些源码。原厂 agx_arm_sim 快照为
`10eb262ca3456da124c9eac08410277eece9b319`。先验证 `research/nero.sha256`
及其列出的 XML 和 12 个网格，再独立编译原臂及左右两臂，与归档模型数组、
名称和碰撞几何归属逐项比较。外部摘要用于锁定本次所见的文件，不能证明采集前的历史。

在仓库根目录运行。物理重放需单独预约串行时段。

```sh
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 VECLIB_MAXIMUM_THREADS=1
nice -n 19 sim/.venv/bin/python -m unittest discover -s telemetry -p test_nero_replay.py
for case in base left right left_mu03 left_parcel; do
  nice -n 19 sim/.venv/bin/python telemetry/nero_replay.py "$case" || break
done
```

每包只创建一次默认 MjData，首步前无额外前向计算。只写入每行 16 维实际
`ctrl`，不运行控制器。检查指令范围、手指目标限幅和全量输入摘要。臂的目标值
含有与实际控制不同的语义，未重新推导重力补偿。每步核对时钟、广义位置与速度、
执行器力、七体位姿、求解迭代数、警告，以及原次序的接触步号、几何对、距离、
位置、坐标系、五维摩擦和六维力。平带静止，前四包只有模型及冻结源码依据，
补测另有逐步六维零带速记录。

在内存中分别复制 left_parcel，改动单个字段，重打 NPZ 并更新报告内的 SHA-256。
三份报告均与包外固定摘要不符。另单独将这些数组交给积分核验层，按零起始下标，
`xpos[23,0,0]` 加 1 微米在第 23 步被拒，
`contact_friction[0,0]` 加 0.1 在第 3 步被拒，
`ctrl[13,7]` 加 0.00001 在手指目标检查被拒。原文件均未改动。

## 离线画面映射

以 `sim/out/nero/left_parcel/` 为例。使用 `scene.xml` 的整面平带、自由物件与
`feed_top` 相机，按 `report.json` 的 mounts 和左右前缀装配
`research/work/grip8e1/a/mujoco/agilex_arm/agilex_nero/nero_arm.xml`。
`trace.npz` 的 `t[k]` 从零按 0.002 秒累加，和 `qpos[k]`、`xpos[k]`、
`xquat[k]`（wxyz）、`contact_step=k` 同步。七体顺序见 report.bodies。
其余连杆需要由完整关节位置离线求运动学。按编译模型的 geom_bodyid、geom_dataid
及网格顶点和面索引关联几何，应用世界 geom_xpos、geom_xmat，避免重复应用
原始 OBJ 与编译网格之间的中心和轴向变换。碰撞归属表未列全视觉几何。

结合冻结资产可重建几何运动。包内没有独立网格副本、全体逐帧世界矩阵、相机像素、
曝光时间或成像分辨率。五包均为固定尺寸刚性方块静带试验，无法据此验收多尺寸、
软袋、随机来料、视觉闭环、载荷安全性或真实硬件。
