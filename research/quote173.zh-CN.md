# 双臂套装与单臂配爪核验 · 2026-12-17

**本机能直接运行两套原厂模型。** Enactic OpenArm V2 有独立双臂，ROBOTIS OMY-F3M 有单臂。两者都能靠接触短时留住特定自由块并松开，OMY 满关试验还出现提前脱落。两种试件不同，不能用漂移大小给产品排名。智元 G2 的爪代际、宇树 Z1 的 Pro 版本均未核实。本轮不定型，不接入工位。

以[澳邮外宽](grippers.zh-CN.md)最小的 170 mm 平放小箱为例，OpenArm 测得指尖间距约 138.44 mm，差 31.56 mm，OMY 初始指间距约 106.93 mm，差 63.07 mm。在售 OmniPicker 3 标称 110 mm，差 60 mm。都没有单爪直接跨外宽的余量。双臂分别托夹箱体的可行性需另测，不能把两个开口相加。

## 同口径核价

按任务 173 最新对照复核，均为美元，未计澳洲落地总价。没有询价、下单或联系商家。

|商品及来源|两臂对应的公开价|含件与缺口|
|---|---:|---|
|[WowRobo OpenArm 2.0](https://shop.wowrobo.com/products/openarm-2)|无顶摄邮件价 6,000、在线 6,500。加顶摄分别 6,800、7,300|双臂、两只二指爪及各自 RGB。可选顶部 ZED-121210。DAP 不含进口税费、清关费，运费待核。未拆列转接法兰。|
|[AGIBOT G2 经销商](https://robostore.com/products/agibot-g2-wheeled-humanoid-robot)|轮式整机选配一对 OmniPicker 3 为 159,999|双爪替换标准件，[官方单只 900](https://store.agibot.com/products/op3) 不再叠加。税运结算时计算，法兰、转接件和固件版需核对。没有据此拆算裸臂价格。|
|[ROBOTIS 美国 OMY-F3M](https://robotis.us/products/omy-f3m)|14,373.85 × 2 = 28,747.70|每套含 RH-P12-RN 和 D405。两套单臂尚缺双臂安装和集成报价。未证实含澳洲税运或独立法兰备件。|
|[Unitree Z1 Pro](https://shop.unitree.com/products/unitree-z1)|15,999 × 2 = 31,998|Pro 选项显示待补货，关税另计。未确认单价含爪、转接法兰或运费，不能作双爪齐套价。|

## 版本和入口

下列为公开 GitHub 仓库的检出提交，许可依据为对应根 LICENSE。下载只在 research/work/quote173 内，目录名同仓库名。未执行上游脚本、安装依赖或复制资产入提交。

|厂商仓库|引用和提交|许可|核验层次|
|---|---|---|---|
|[enactic/openarm_mujoco](https://github.com/enactic/openarm_mujoco/tree/e7deadedb4efab16f7ae9dae0261bcefc726ae6e/v2)|master e7deadedb4efab16f7ae9dae0261bcefc726ae6e|Apache-2.0|V2 bimanual 直接编译和动态短测|
|[AgibotTech/genie_sim_robot_model](https://github.com/AgibotTech/genie_sim_robot_model/tree/fb6de335f6a293605204a17608cf0b22b1fef6de/robots/genie/g2)|main fb6de335f6a293605204a17608cf0b22b1fef6de|Apache-2.0|G2 两种臂静态追踪|
|[ROBOTIS-GIT/open_manipulator](https://github.com/ROBOTIS-GIT/open_manipulator/tree/1938884c7697fb3e9e5aefaea307f5b570dd6fa0/open_manipulator_description/mujoco/omy)|main 1938884c7697fb3e9e5aefaea307f5b570dd6fa0|Apache-2.0|原厂 OMY MJCF 动态短测，Gazebo 静态追踪|
|[unitreerobotics/unitree_ros](https://github.com/unitreerobotics/unitree_ros/tree/42af0795621533717003885bdcbe1c88266a1ce4/robots/z1_description)|master 42af0795621533717003885bdcbe1c88266a1ce4|BSD-3-Clause|Gazebo 静态追踪|
|[unitreerobotics/z1_ros](https://github.com/unitreerobotics/z1_ros/tree/d3bafd38fb48e805096da7abb0c19a15b636975d)|noetic d3bafd38fb48e805096da7abb0c19a15b636975d|BSD-3-Clause|README 对照，硬件驱动路径排除|

### OpenArm 2.0

[设计方版本说明](https://docs.openarm.dev/overview/whats-new-in-2.0/)列 7 轴、每臂额定 4.1 kg 和峰值 6 kg，均含末端。制造商标注夹力 30 N。v2/bimanual/bimanual.xml 包含 assembly.xml 和 components/actuators/position.xml，左右经 nominal 与 shared 组件装配，各有腕相机和两个带惯量的手指，每指五块碰撞网格。与实售架构相符，未核对 WowRobo 出货指垫、标定与批次 BOM。只测独立双臂，未用默认 Cell、pedestal 或 V1。

18 个位置量、16 个位置执行器、2 条指间等式，步长 1 ms。左右主指转角范围分别为 [0,0.7854]、[−0.7854,0] rad，从指 1 比 1 软约束。左目标下限 −0.4、右上限 0.4 允许闭合预压。kp 10、kv 0.2、扭矩限制 ±7 N·m，不能直接等同 30 N。指端 condim=4，摩擦参数 1、0.01、0.01，椭圆锥、impratio=10、noslip_iterations=3。求解器会抑制滑移，未见物体焊接或吸附。

- [原始数据](openarm-v2.txt) 的 gap 每行依次列秒、侧别、左右目标、主从角、两侧碰撞块 00 的最短距离、00–01 之间四对最短值、00–04 全部 25 对最短值，长度为米。用 mj_geomDistance 直接测距。初始 10 ms 后依次左开、左闭、右开、右闭，各 1 s，仅向对应执行器发目标。两侧分别开启时指尖均约 138.44 mm，计入邻段降至 132.58 mm，全指最近处仅 5.01 mm。非动作侧指尖仍约为零。闭回后约 0.014 mm。开口随插入深度变化，不能把尖端值当作全深可用宽度。
- 独立场景以原版 MjSpec 仅添加两块 18 × 28 × 16 mm、各 20 g 的自由长方体，位于各爪内腔，中心 (8, ±152.5, −559) mm。各与机器人最小初始净距 2.188 mm。初态两对指尖自身有不足 0.00025 mm 数值重叠，自由块均无初穿透。前 65 ms 左右目标 +0.125、−0.125，随后 −0.15、+0.15，500 ms 起全开。
- 自由块先落约 23.26 mm。100–499 ms 双方各 400/400 步接触内外两指的 01 块，块中心在爪座坐标系的首末位移左 0.0259、右 0.0259 mm。全程峰值穿透左 0.574、右 0.576 mm。550 ms 均已无接触，799 ms 高度约 −1.022 m。指形可能托住试件，不能分离形状支承和摩擦贡献。未验证从外部拾取、抬升、交接或运输。

### 智元 G2

[原厂整机资料](https://www.agibot.com/file/ueditor/php/upload/file/20260918/1789725798615894.pdf#page=5)列轮式底盘、全身 26 自由度和单臂额定 5 kg。robots/genie/g2 下 g2_crs_omnipicker.urdf.xacro 与 g2_crsB_omnipicker.urdf.xacro 均明确选左右 omnipicker。crsB 可切换 default 和 sysid 惯量。两入口整机传 coarse，但 xacro/G2.gripper.urdf.xacro 在两侧均覆盖成 fine，装配偏移 5.1 mm，触发 gripper.omnipicker.urdf.xacro 的凸 STL 碰撞。每侧 inner_joint1 驱动范围 −45° 至 0°、effort 10、速度 2、刚度 1000、阻尼 10，另有七个 mimic 和两个球形闭环声明。有惯量和相机链接。未核验后端对闭环、限力和接触的处理。

**不能认证为 OmniPicker 3。** 分派文件注释称六指软爪，实际宏是内外连杆，未见 OP3 版本号、料号或代际对应表。商品写二指、主动与被动各一自由度、110 mm、最大 140 N、额定 3 kg。注释冲突不足以判定一定不同，也不能把商品参数移植到宏。G2.arm.crs 和 crsB 是需要父链接等参数的装配宏，no_gripper 仍为整机。未查到匹配的独立标准臂 SKU、公开价格或独立入口。仓库 README 要求另经 Genie Sim 转 USD/MJCF，无可直接加载的原厂 MJCF，未转换。

### ROBOTIS OMY-F3M

[官方 Gazebo 入口](https://ai.robotis.com/omy/gazebo_omy) 对应 open_manipulator_bringup/launch/omy_f3m_gazebo.launch.py，指定 use_sim=true 和 omy_f3m，依次调度臂与夹爪控制器。URDF 引用 rh_p12_rn_a 和 D405 描述。另有 open_manipulator_description/mujoco/omy/scene.xml 包含的 omy.xml，模型名 omy_f3m，本次直载后者。网格含 flange 和 rh_p12_rn_a，执行器类 RH-P12-RN。模型有相机刚体，未见 D405 图像传感器定义。几何文件名后缀 A 与实售版次对应仍需核实。

10 个位置量、7 个位置执行器，步长 2 ms。rh_r1_joint 范围 0–1.13515 rad，三条等式跟随，有惯量、碰撞网格和内部碰撞排除，含两指末节互碰排除。关节限值 ±1000，实际位置执行器 kp 50、阻尼比 1.5、限 ±3 N·m。原注释明确为近似参数。未见焊物或吸附。原版仅单臂，未拼第二臂。

- [原始数据](omy-f3m.txt) 分空载、满关带载、部分闭合带载三段。空载末节网格初距 106.927 mm，满关约 3 s 后 −0.183 mm，回开约 3 s 后 106.718 mm。负距体现内部碰撞排除与约束误差。
- 首个预检位置与机器人重叠约 3 mm，在步进前拒绝。正式两次均用同一自由块 106.5 × 16 × 48 mm、20 g，中心 (0,−343,769) mm，初始无接触，最小净距仅 0.114 mm。试件接近全宽，是特意选择的狭窄条件。每次全新数据，1500 步后发零目标卸载。
- 满关 1.13515 rad 时峰值穿透 4.120 mm，第 100–1499 步仅 46/1400 步双侧接触，第 500 步已掉落。无地板，36.08 m 首末位移含自由落体，不能作为夹持滑移。目标降至 0.05 rad 时先落约 21.31 mm，同一观察窗 1400/1400 步双侧接触，爪座相对位移 0.658 mm，峰值穿透 1.077 mm。松开后第 1600 步仍有接触，第 1800 步已脱离。只改变位置目标，未调整力上限。结果对闭合命令和初始间隙敏感。

### 宇树 Z1

unitree_ros 的 unitree_gazebo/launch/z1.launch 将默认 true 的 UnitreeGripperYN 映射到 robots/z1_description/xacro/robot.xacro 的 UnitreeGripper，单读 xacro 默认却为 false。带爪时启动 gripper_controller，config/robot_control.yaml 指向 UnitreeJointController，PID 为 300、0、5。固定座与单转动件各有惯量和 STL 碰撞，质量约 0.526、0.276 kg。jointGripper 行程 −90° 至 0°、effort 30。未见 Pro 专属选择或对应标定，未找到 Z1 直载 MJCF。z1_ros 硬件接口不作仿真验证。当前 Mac 的 PATH 无 ros2、gz、xacro，未启动任何 ROS 或 Gazebo 栈。

## 复现口径

在对应检出目录按上述提交取 OpenArm 的 v2/assets、v2/components、v2/bimanual 及 OMY 清单中的文件。两份 SHA-256 清单分别以各自仓库根为基准，[OpenArm 228 项](openarm.sha256)与 [OMY 14 项](omy.sha256) 均已核对。项目根使用现有 Mac arm64 sim/.venv、MuJoCo 4.1.0。仅在串行空档逐条执行，无渲染或外部服务。

```sh
python3 -I scripts/check_stock.py --assets
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 nice -n 19 sim/.venv/bin/python -I research/openarm_probe.py
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 nice -n 19 sim/.venv/bin/python -I research/omy_probe.py
```

[双臂探针](openarm_probe.py)和[单臂探针](omy_probe.py)均先用 from_xml_path 加载原件。带载只加 freejoint 试件，无状态重写、重置、外力或机械臂改造。记录长度单位米，时间步从零计，执行器输出为 N·m。block 和 sample 记录位置及该步接触，drift 为爪座相对首末位移范数与双侧接触步数，peak 为物体接触的最大负距离绝对值。OMY 的 gap 同时列求解阶段间距、驱动力矩与积分后关节角，相差一个积分阶段。两套均为单次条件试验，未用真实货物或验证重复性。
