# 从一件方盒到混合包裹流

2026-12-18 ｜ SkyArm 公开资料与源码复核 ｜ 本地对照版本 `72f5200`

**优先消除“先知道它是 60 mm 方盒”的假设。** 先让相同工位接收大小、形状、难度不同的包裹，观察它怎样选择操作、何时失败、失败后对下一件有什么影响。七个视角有助于看清失败，无法扩大抓手开度，也不能替代混合来料实验。

本轮做了网络调研、源码比对和两个纯函数的合成输入检查。没有复跑外部系统、接真机、改控制器或计入盲测。下文提出的开发用例不改变[机械夹爪方案和原有专项](../docs/architecture/0002-mechanical-grippers.md)。

## 1　哪些东西已经做过，为什么首页看不到

| 现有证据 | 说明的问题 |
| --- | --- |
| [首页对应的单件记录](../telemetry/PANEL_EB078361.md)和[场景构造](../sim/nero_printed_trial.py#L21-L33) | 这次只创建一件 probe。边长 60 mm，右臂抓放到 B 道并随带前进 300 mm。只证明这一件的去向。 |
| [混合来料](../sim/MIXED_FEED.md) | 已有三款澳邮外形、薄封、裸筒和含内件软袋。该试验不加载双臂，品类顺序固定，两个种子均有失败。可复用尺寸和失败样本。 |
| [双臂提箱](../sim/NERO_PRESS.md) | 1.10 kg 大箱与 2.50 kg 专项箱都曾抬起，四次正常提箱均未通过 1 mm 滑移线。不能把原厂机械手的能力表述成完全提不起大箱。 |
| [裸筒平行送出](../sim/NERO_ROUND_R02_RESULTS.md) | 行进 300.012 mm，但退爪后再触 25 步，仍有滚动和滑移。裸筒没有可读标签。 |
| [整袋试提](../sim/NERO_SOFT_GRIP_TRIAL.md)和[局部胶囊对照](../sim/NERO_SOFT_GRIP_CAPSULE.md) | 保持时袋皮与内件共同离带 0 步。局部接触验证没有解决整袋承载及接缝。 |

### 用理想输入隔离两层限制

[交互工位](../sim/nero_operator.py#L111-L166)使用[进料断面判断](../sim/feed_transfer.py#L10-L51)，经[两拍确认](../sim/nero_printed.py#L139)调用[规划器](../sim/nero_integrated.py#L20-L65)。进料只认两段尺寸，规划要求平面有 90° 对称性、三边各在 60±5 mm 内、横纵中心各偏移不超过 25 mm，还采用固定 0.18 kg 载荷前馈。[旧单件评分](../sim/nero_printed_score.py#L122)也使用 30 mm 半边长。感知、运动和评分三处要同时检查。

下表是两个函数**分开调用**的结果。合成平放长方体，长度沿带，单位 mm。光幕横坐标中心 −600，各高度横截面相同。规划另给无噪声的两次一致观测，停后纵向中心为零。规划列不表示实物已通过上游。

| 长×宽×高 | 横向偏置 | 进料 profile | 规划 confirm |
| --- | ---: | --- | --- |
| 60×60×60 | 0 | 停到 0 | 通过几何检查 |
| 60×60×60 | 100 | 停到 0 | 中心超界 |
| 70×70×70 | 0 | 尺寸拒绝 | 三边超界 |
| 90×60×60 | 0 | 尺寸拒绝 | 非方件 |
| 230×170×70 | 0 | 尺寸拒绝 | 非方件 |
| 250×200×120 | 0 | 尺寸拒绝 | 非方件 |
| 400×290×140 | 0 | 停到 −300 | 非方件 |
| 230×155×12 | 0 | 高度拒绝 | 非方件 |

另一个混流障碍在[原工位复拍检查](../sim/nero_operator.py#L24-L56)。它要求两次广角和窄场的 RGB 与深度数组逐值一致，且停带后核对整排光幕。即使目标没动，邻件进入画面也可能使确认失效。新场景应单列“邻件动、目标静”和“邻件静、目标被替换”两个反例，先证明目标身份可跟踪，再评估运动许可。原单件保护保持不变。

复核方法见文末。不能将八个特意挑选的边界案例换算成分拣成功率。

## 2　可复用的设计和复现边界

### 连续来料、形状和抓取顺序

- **RUABench** 的 [Sort Parcels](https://ruabench.github.io/docs/sort-parcels.html) 在移动外箱里放两纸盒、两邮筒，机器人要避开箱沿和邻件，释放后检查归位与稳定。核过[配置](https://github.com/RLinf/RUABench/blob/007c4732d463ffd6eabc39f72570becb9d0af2cb/ruabench/task/config/target_selection/sort_parcels_single/task.yaml#L131-L156)及[圆筒计算](https://github.com/RLinf/RUABench/blob/007c4732d463ffd6eabc39f72570becb9d0af2cb/ruabench/task/shared/parcel_geometry.py#L30-L40)。筒按轴向投影和径向投影计算边界，避免旋转长方体虚角误报。该方法适合检查筒体是否越界，接触和止滚仍要另验。原任务形状和颜色绑定，SkyArm 应把外观、品类和目的地打散。
- **同一平台的 [Flip Parcel](https://ruabench.github.io/docs/flip-parcel.html)** 则让两臂在不停带的混流中跳过正面件、翻正倒置件、拣走异物。[源配置](https://github.com/RLinf/RUABench/blob/007c4732d463ffd6eabc39f72570becb9d0af2cb/ruabench/task/config/target_selection/flip_parcel_dual/task.yaml#L66-L106)独立设置速度、首件位置、横向扰动和物品池。借鉴“该动哪件、哪些不该碰”的决策。配置里的 mailer 名称不能证明柔性接触。这里有[公开代码及独立资产入口](https://github.com/RLinf/RUABench)，未在本机运行。
- **[VGN 生成器](https://github.com/ethz-asl/vgn/blob/master/src/vgn/simulation.py#L81-L122)** 将自由落堆与紧密摆放分成两个生成过程。前者逐件落下并等待稳定，后者随机位置、旋转和比例，发生碰撞就恢复。SkyArm 也应分开做“净间距受控”和“后件自然追碰”。冻结前保存生成失败、实际落稳姿态与间隙，不能只留下好抓的局面。
- **[EGAD](https://dougsm.github.io/egad/)** 将几何复杂度与抓取难度分开覆盖，公开 2,282 个训练模型和 49 个评估模型。邮筒外形简单却会滚，带凸耳的异形件也可能有可靠夹持面。可借用这种分层方式。通用抓取网格不能代表快递分布。
- **[UnloadBench 预印本](https://arxiv.org/html/2612.02100v1)** 把整车或整托当成一个连续任务，隔离传感器观察与物理评分，记录扰动、损坏和交付。借鉴冻结场景和整批计分。其主任务是卸车、拆垛，工具和阈值不直接搬到本工位。

### 原厂夹爪与双臂

- **[OpenArm 包裹交接源码](https://github.com/orhanucok/openarm-parcel-orientation-simulation/blob/main/simulation/run_simulation.py#L713-L734)** 可以参考交接台和错抓恢复。源码第 86 行给出固定半尺寸，第 713–734 行在抓住后启用软焊接约束，第 838 行起从仿真旋转矩阵判断标签朝上。该实现不能作为自由摩擦持物或图像扫码的证据。不要引入这些捷径。
- **[Wong 等，双臂箱体搬运预印本](https://arxiv.org/abs/2605.22021)** 用接触力与力矩估计未知质量和重心，在摩擦约束下分配双侧载荷。可先对相同外箱做居中和偏心对照，验证现有力传感器能辨别什么。研究平台的接触面和测力条件不能默认移植到 NERO。
- **[Sun 等，抓前操作研究](https://arxiv.org/abs/2002.06344)** 探索先推靠支撑面、绕支点抬边，再获得夹持空间。这里的整面平带没有预设支点，不能凭空加挡块或预摆悬边。如需改变姿态，必须由允许的机械手接触产生并保留全程轨迹。

### 软袋和真实业务

- **[格拉茨工业大学](https://www.tugraz.at/en/news/article/tu-graz-entwickelt-digitalen-zwilling-fuer-flexible-postsendungen)** 在分拣中心测量、分组，再制作代表件上试验台标定。其[学位资料表 3](https://repository.tugraz.at/publications/marc21/kerbz-7ef85/files/86271.pdf?download=1#page=46)汇总的袋件高度跨度为 5–200 mm，没有给出联合分布。范围可用于设计压力测试，不能独立均匀抽长宽高和质量后宣称代表真实业务。
- **[南加州大学与 Amazon Robotics](https://www.amazon.science/publications/real-to-sim-parameter-learning-for-deformable-packages-using-high-fidelity-simulators-for-robotic-manipulation)** 同时模拟外包装和内部物品。[实现](https://github.com/RROS-Lab/deformable-sim/blob/main/src/envs/package_parameter_optim.py#L141-L205)将内件运动误差和包装表面误差分别计算再加权。其[仓库说明](https://github.com/RROS-Lab/deformable-sim)限定复现用途，使用 Ubuntu 环境，操作包含吸盘。适合借用指标。先测滑动、受压回弹、内件迁移，再试夹。没有实测标定时只报仿真灵敏度。
- **[Amazon Robin 生产研究](https://www.amazon.science/publications/large-scale-package-manipulation-via-learned-metrics-of-pick-success)** 用混堆刚柔件的历史抓取数据对候选点排序，再做碰撞检查。它提供真实业务证据，没有提供能直接替换 SkyArm 的整套双指仿真。可比较“最近一件”和“可夹、可达、低干扰的一件”，同时追踪一直被跳过的难件。

## 3　建议先交付一条能暴露问题的混合流水线

以现有整面平带、原厂 NERO 双臂与机械夹爪为准。保留原 J02 作为已知回归。另建开发场景，把物件、来料、任务和判定分开。先允许停带，连续多件保持同一个世界状态，完成一件不重置其余件。先验证混流，再提高带速。

| 开发件，尺寸单位 mm | 需要保持或改变的物理量 | 重点看什么 |
| --- | --- | --- |
| 60 方盒、70 方盒、90×60×60 长盒 | 先只换一个变量。长盒分别放长边沿带和横带 | 长盒能否绕短边规划，偏置能否换臂 |
| 澳邮[小箱](https://auspost.com.au/shop/product/parcel-box-small-220-x-160-x-70mm-single-44862-s)、[中箱](https://auspost.com.au/shop/product/parcel-box-medium-240-x-190-x-120mm-single-44863-s)、[大箱](https://auspost.com.au/shop/product/parcel-box-large-390-x-280-x-140mm-single-44864-s) | 取 External 外尺寸，见上表。每种另设装载、重心与朝上面 | 满开 100 mm 时小箱平放不能直接横夹，绕高度也受底面阻挡。中大箱最短边已超开口。验证双臂对压、滑移和放回 |
| 薄封 230×155×12、同外形有填充信封 | 厚度、边缘翘曲和下方间隙分开 | 低位光幕看见后，能否建立不刮带的接触 |
| 裸筒 420×直径 60、同尺寸带标签邮筒 | 筒轴方向、绕轴角、质量偏心、标签绕曲面位置 | 抓中后是否滚回触指，送出是否横漂，曲面读码是否成立 |
| 阶梯形连体硬包、偏心凸起包 | 多个凸碰撞体与同一刚体绑定，按体积分配惯量，另设偏载 | 能否找到真实对向面，凹口和邻件是否被误当成夹持区 |
| 同一袋皮内放一件居中硬物、偏置硬物、可变形衣物 | 皮与内容物独立传力，固定外观改装载。衣物模型未验证前单列为缺项 | 是否只夹起空皮，内件是否穿出，标签随皮变形后能否读出 |

**首个公开对照**建议固定四件为长盒、邮筒、薄封、大箱。先逐件，同一组再按近距队列投入，最后交换顺序并使一对相邻。薄封分别位于大箱之前、之后和侧边，检查漏检、误抓及传感器归属。每组使用同一物件参数，分别改变位置、方向与间隙。间隙按物体实际投影的边到边距离计算。软袋接触试验单独保留，在整袋验证后再并入同场比较。所有组合属于开发建议，未实跑。

**决策与评分**由相机、光幕和允许的力信号估计物件轮廓及候选动作。先检查对向接触、开口、进指净空、承重和两臂避碰，再选单爪、双臂、翻面或停止。形状和颜色均不决定出口。同一外形分别放不同目的码，同一码跨不同外形，并放入侧标、底标、折皱和邻件有效码。真实标签像素与出口规则决定目标，物体身份和隐藏参数只给评分端。

**按每个进入场景的包裹建账**，记录可见、定位、选点、离带、读码归属、释放、目标带独撑和下游到达。分别报各族总数、正确交付、正确隔离、误分、未处理、带起邻件、掉件和恢复耗时。正常件因夹不住被停机或拒绝，继续计入未交付。正确隔离必须核实到达隔离区。动作完成、带动 300 mm 和下游交付分列。开发与盲测按物件原型、装载组合及来料序列分开，不能仅换随机种子。保留原专项分母、阈值和失败。

## 附　复核两个纯函数

在仓库根目录使用 `sim/.venv/bin/python -B` 执行下列片段。仅构造数组，不调用仿真积分或运动规划。光幕用固定矩形的两侧理想测距，观测用独立构造的完美尺寸，故表中拒绝可定位到代码条件。该对照不预测真实传感器的噪声和误差。

```python
import numpy as np
from sim import feed_transfer as f, nero_integrated as g

cases = [
    (60, 60, 60, 0),
    (60, 60, 60, 100),
    (70, 70, 70, 0),
    (90, 60, 60, 0),
    (230, 170, 70, 0),
    (250, 200, 120, 0),
    (400, 290, 140, 0),
    (230, 155, 12, 0),
]
for length, width, height, offset in cases:
    d = np.full((len(f.Z), 2, len(f.X)), -1.0)
    for i, z in enumerate(f.Z):
        if z * 1000 < height:
            at = np.abs(1000 * f.X + 600) <= length / 2 + 1e-8
            d[i, 0, at] = f.Y + (offset - width / 2) * 0.001
            d[i, 1, at] = f.Y - (offset + width / 2) * 0.001
    try:
        gate = f.profile(d)[0]
    except ValueError as error:
        gate = str(error)
    pose = dict(
        x=0.0,
        y=offset / 1000,
        height=height / 1000,
        width=width / 1000,
        length=length / 1000,
        yaw=0.0,
        period=90 if width == length else 180,
    )
    v = dict(click=[0, 0], geometry_step=0, matched=True, reasons=[], pose=pose)
    try:
        g.confirm(v, dict(v, geometry_step=3000))
        result = "eligible"
    except ValueError as error:
        result = str(error)
    print(length, width, height, offset, gate, result)
```
