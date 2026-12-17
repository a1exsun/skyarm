# 三套原厂电爪的仿真证据与跨夹边界

2026-12-17，独立资料核查。没有确定型号、接入工位、连接硬件或启动 ROS、Gazebo、控制器和图形界面。Darwin arm64 上 PATH 未找到 ros2、colcon、xacro、gz，也没有 /opt/ros。前两套沿源码追踪到参数和模型声明，未展开 URDF、未验证插件加载。只有 NERO 做了离屏物理短测。

|组合|官方入口所能证明的事|不能据此认定的事|
|---|---|---|
|850 + G2|显式开启机械爪并指定 G2 才走 G2 网格分支|默认加载 G2、独立标定的 G2 动力学|
|FR3 Duo + 视觉套件|with_sensors=true 插入两套 2F-85 和腕相机|双爪控制器已启动、摩擦和夹力可信|
|NERO 电爪|原 XML 编译、空载开合、附加自由球出现双侧接触|刚性无穿透持物、提举或搬运通过|

## 外尺寸先筛

只讨论箱体平放、单爪从两侧跨外宽，至少需要开口大于外宽并留定位与指垫余量。协调方提供的澳邮商品外宽如下，网址中的尺寸不能代替外宽。表内为零余量尚缺的毫米数，G2 按最有利的 85 mm 算。

|澳邮纸箱|外宽 mm|G2|单个 2F-85|NERO 模型|
|---|---:|---:|---:|---:|
|[小](https://auspost.com.au/shop/product/parcel-box-small-220-x-160-x-70mm-single-44862-s)|170|85|85|70|
|[中](https://auspost.com.au/shop/product/parcel-box-medium-240-x-190-x-120mm-single-44863-s)|200|115|115|100|
|[大](https://auspost.com.au/shop/product/parcel-box-large-390-x-280-x-140mm-single-44864-s)|290|205|205|190|

即使小箱也无法这样夹。双臂相向托夹另需两臂协同验证，两个 85 mm 开口不能相加。按协调方反查，[WEISS INTRAPAL 1200-280](https://weiss-robotics.com/en/servo-electric/intrapal-series/) 自重 5.7 kg，未计安装板，即使按 280 mm 也差大箱 10 mm。[SCHUNK ELG 10](https://schunk.com/us/en/gripping-systems/parallel-gripper/elg/elg-10-xxx-1-asy/p/EPIM_ID-179017) 最小行程型自重 8.03 kg。两者空工具已超过 [850 的 5 kg](https://www.ufactory.cc/upfiles/download/202611/9SGBN34X4DUB.pdf#page=53)、[FR3 Duo 每臂 3 kg](https://franka.de/hubfs/Prototype%20Manual%20and%20Datasheets%20_Mobile%20FR3%20Duo_R04245_EN.pdf?hsLang=en#page=25) 和 [OPEN NERO 每臂 3 kg](https://global.agilex.ai/products/open-nero-bimanual-teleoperation-platform)。未取得两者官方物理仿真证据，均不列为合格备选。

## 固定来源

公开 GitHub 稀疏检出位于 research/work/grip8e1 下，仅查代码和所需网格，没有运行厂商脚本。复查时按表中仓库和提交取文件，用 git rev-parse HEAD 比对。许可记录限对应版本声明，未分发第三方资产。

|目录及仓库|引用|提交|许可依据|
|---|---|---|---|
|h [xArm-Developer/xarm_ros2](https://github.com/xArm-Developer/xarm_ros2)|humble|34f6b7667a47d8b2b934411701e85e76b6dab239|根 LICENSE，BSD 三条款|
|g 同上|humble_gz|91339ba7a879501da2021c54e865af467cb64e3d|同上|
|j 同上|jazzy|1d4e87aa3c6a8ad4294d6ef63f24a18ad7dab517|同上|
|r 同上|rolling|fa4c6e09dd1201a4809fae35de4a1382c8ddcdaa|同上|
|f [frankarobotics/franka_ros2](https://github.com/frankarobotics/franka_ros2)|jazzy|e3dc9aca67ec0a8e0150bebe20ad6cbcf98fe50c|Apache-2.0，内含视觉套件|
|tag [frankarobotics/franka_description](https://github.com/frankarobotics/franka_description)|2.9.0，亦为当时 main|7aeeddc449edf8d62b594f9e36a81da53e7796f9|Apache-2.0|
|d 同上|jazzy|72baf5bf4e88eaec27f0eb61be1b20a001abf2ab|Apache-2.0|
|p [PickNikRobotics/ros2_robotiq_gripper](https://github.com/PickNikRobotics/ros2_robotiq_gripper)|main，Franka 指定的模型依赖|5cede13bf15d66c016931e9b1da559599c982f9e|BSD-3-Clause|
|a [agilexrobotics/agx_arm_sim](https://github.com/agilexrobotics/agx_arm_sim)|master|10eb262ca3456da124c9eac08410277eece9b319|README.md 声明 MIT，未找到独立 LICENSE，网格再分发权限待核|

## 850 的两个入口

- xarm_gazebo/launch/uf850_beside_table_gazebo.launch.py 固定六轴和 uf850，显传 add_gripper，未显传 gripper_version。子入口 _robot_beside_table_gazebo.launch.py 第 32–39、83–134 行从共享 LaunchConfiguration 读值，再由 uf_ros_lib/uf_ros_lib/uf_robot_utils.py 的 get_xacro_content 展开所有关键字。默认无爪，只开 add_gripper=true 默认 G1。要同时在启动上下文给 gripper_version=G2。直接入口 load_controller 默认 false，321 行另有启动条件。
- xarm_moveit_config/launch/uf850_moveit_gazebo.launch.py 同样依赖上下文。_robot_moveit_gazebo.launch.py 第 76–115 行把两值交给 MoveItConfigsBuilder，moveit_configs_builder.py 第 260、308 行写入映射。生成的 robot_description 经 moveit_config_dump 传给 Gazebo，子入口复用该描述，且此路径显式 load_controller=true。不能仅凭外层没列版本判定丢参，仍需检查运行时描述里是否出现七个 _g2.dae。
- xarm_description/urdf/xarm_device.urdf.xacro → xarm_device_macro.xacro 第 246–260 行，非 lite 在 link_eef 挂 xarm_gripper_macro。gripper/xarm_gripper.urdf.xacro 第 9 行 G2/g2 只切换文件名、后缀，视觉与碰撞都用 G2 DAE。四支 gripper 宏目录与网格目录各自树哈希一致。七个刚体有惯量，质量合计约 0.75143 kg，沿用 G1 参数。[850 手册 G2 AG1200](https://www.ufactory.cc/upfiles/download/202611/9SGBN34X4DUB.pdf#page=55) 为 800 g、84±1 mm、10–50 N。仿真质量与实物标称有差异。
- xarm_controller/config/uf850_gripper_controllers.yaml 标注 fake control，轨迹控制器 uf850_gripper_traj_controller 只发 drive_joint 位置。主关节 0–0.85 rad、2 rad/s、effort 50，五个 +1 mimic 靠轴向实现联动。xarm_gripper_macro.xacro 给五个跟随插件传 max_effort 10，ROS2 启用 hasPID。xarm_gripper.gazebo.xacro 关闭自碰撞，抓取固定插件 gazebo_grasp_fix 仅在非 ROS2 调用，当前路径未见物体粘连。
- 两类 uf850 外壳在 jazzy 指定 gz，humble_gz 通用默认 ign，humble 和 rolling 默认 Classic。对照 xarm_gazebo/src/mimic_joint_plugin.cpp，humble 和 rolling 同一文件，PID 限幅后 SetForce。其余两支 hasPID 分支实际按 80 倍位置误差限幅写 JointForceCmd。关节扭矩上限不能换算成固定指端力。待查插件构建、原生 mimic 与插件是否重复施力、控制器激活和负载下指距。

## FR3 Duo 的视觉套件

f/dependency.repos 指向 description 2.9.0、libfranka 0.20.5、gz_ros2_control jazzy 和 PickNik main。另取的 description jazzy 与指定标签不同。tag/robots/fr3_duo/fr3_duo.urdf.xacro 默认 hand=true，单独加载不会得到这对 Robotiq。

1. f/franka_gazebo/franka_gazebo_bringup/launch/gazebo_fr3_duo_example.launch.py 第 37–66、209 行，with_sensors 默认 false。开启时强制 hand=false 取消原手，双 fr3v2、gazebo_effort=true。urdf/fr3_duo_with_sensors.gazebo.urdf.xacro 第 67 行通过 fr3_duo.ros2_control.xacro 插入视觉层。
2. f/franka_description_extensions/franka_vision_and_manipulation_kit/robots/vision_kit_components.xacro 第 21–26 行分别挂到左右 link8。accessories/robotiq_gripper_with_realsense_camera.xacro 引用适配件、2F-85 宏和腕部 D405。左右独立前缀。sim_gazebo、robotiq_use_fake_hardware、robotiq_include_ros2_control 三项均为 true。p/robotiq_description/urdf/2f_85.ros2_control.xacro 第 33–40 行用两个独立条件，会同时声明 GazeboSimSystem 与 GenericSystem。解析器选择或拒绝须实测。
3. 示例启动的是 fr3_duo_joint_impedance_example_controller，未见左右独立爪控制器启动。视觉套件 launch/subsystems/robotiq_controller.launch.py 另有夹爪与激活控制器。p/robotiq_description/config/robotiq_controllers.yaml 默认关节无左右前缀，要求速度和力接口，宏主关节只声明位置命令。需逐侧核对接口、命名及实际加载结果。
4. p/robotiq_description/urdf/robotiq_2f_85_macro.urdf.xacro 每爪九个主体链接有惯量和 STL 碰撞，底座约 0.6632 kg，单指尖约 0.04269 kg。左外关节 0–0.8 rad，速度 0.5 rad/s，effort 50，五个 ±1 mimic。两指尖 ODE 摩擦字段 mu1、mu2 均写 100000，minDepth 0.002。未见固定物体插件，但若高摩擦生效可能造成异常难滑，URDF 转 SDF 后是否保留须核查。[2F-85 目录](https://distributors.robotiq.com/hubfs/Robotiq%20Kits%20for%20Partners/UR%20Robotiq%20Kit%20for%20Partners/Robotiq%20Essentials/Catalogue/Robotiq%20Product%20Catalogue_2021_10.pdf#page=12) 给出 85 mm、20–235 N。宏中 235 和倍率 0.5 只送真实驱动分支，无法据此认定仿真限力。

## NERO 原模型与离屏复现

a/mujoco/agilex_arm/agilex_nero/scene_nero_arm.xml 包含 nero_arm.xml。另一个 scene.xml 引用 nero.xml，后者缺少同样的 0.5 关节阻尼，joint2 等限位不同。只测前者所引用的原始 nero_arm.xml，未使用转换版或场景地面。稀疏检出最初漏掉 OBJ，直读曾报 Error opening file 'assets/link2.obj'，补齐同提交 assets 目录后直接通过 from_xml_path 编译。未改文件、搜索路径或物理参数。缺件时无数值结果可比。

复现时在上述 a 目录检出表列提交及完整 agilex_nero 子树。从项目根运行下面的校验，确认 13 项全通过后，在协调的独占空档用现有 sim/.venv 运行。仅运行本仓探针。

```sh
(cd research/work/grip8e1/a/mujoco/agilex_arm/agilex_nero && shasum -a 256 -c ../../../../../../nero.sha256)
nice -n 19 sim/.venv/bin/python -I research/nero_probe.py
```

[输入清单](nero.sha256) 固定 XML、8 个 OBJ 和 4 个 STL。[探针](nero_probe.py) 与 [原始输出](nero-probe.txt) 头两行给出 MuJoCo 4.1.0、9 个位置量、8 个执行器、2 ms 步长、1 条等式及爪控制和力范围。7 轴与爪均为位置伺服。link7 显式质量 0.497712 kg，法兰和爪座几何并入该体，无法单独核出爪座惯量。两指各 25 g，主惯量分别为 7.74531e-5、7.36783e-5、5.0886e-6 kg·m²。视觉网格禁碰，另有碰撞网格。排除 base_link/link1、link5/link7、两指互碰。

- 静态正解独立创建数据，设对称初值后只做 mj_forward。各行记录单指位移、碰撞几何编号、最短有符号距离、两最近点、接触数及编号。21 与 23 在 0、10、25、50 mm 下相距约 0、20、50、100 mm，闭合残差 −3.74e-10 m，接触数均为零。直接测距不依赖指间碰撞是否启用。
- 空载另建全新数据，只发 gripper 目标 0.05 m 和 0 m，各 500 步。记录时间、两指位置、驱动力、接触数、七轴位置。原型初测曾在静态后重置至 home，已在第二次独占空档用无重置、无状态写入的独立动态段重测，输出逐字节相同，保留第二次数据。1 s 两指约 +49.99954、−50.00071 mm，2 s 约 0、−0.00249 mm。50 ms 主指曾达 51.66 mm，回闭 50 ms 时达 −1.66 mm。限位和 q2 = −q1 都有软约束误差。
- 只有第一指受驱，kp 1000、kv 10，控制量 0–50 mm。执行器和关节声明 ±10 N，实测首步分别触及正负上限。第二指经等式跟随，无独立电机。这些值不能当成每指实际夹力，未核实实物力曲线。未见粘连、焊接物体或吸附执行器。

### 附加自由球历史观察

[球试验采样](nero-sphere.txt) 独立于原 XML 直读，未纳入上述空载探针。第一次独占空档另用内存 MJCF 包含原 XML，worldbody 仅加自由球，质量 20 g、半径 14 mm，中心 (0,0,0.886) m。直接 include 曾报 Error opening file '…/agilex_nero/base_link.obj'。在 from_xml_string 的 assets 字典中，以原 XML 同目录加网格文件名为键，映射 assets 下同名文件原字节，解决相对路径解析。未改网格或数值，未验证组合模型与单独加载时所有编译字段完全一致。

初始两指手动置于 ±15 mm，随后只步进，闭合目标为零，第 500 步起目标 50 mm，共 750 步。该预置仅用于历史接触观察，不能算自主抓取。每条记录依次为从零计步号、接触距离数组、两指位置与球心 xyz、执行器力、几何对。步进后位置与该步求解时的接触量相差一个积分阶段。第 499 步球与双指均有接触，球心高度 885.28 mm，驱动力 −7.11 N，两侧穿透约 4.42、4.42 mm。第 549 步已脱离，球心降至 835.21 mm，第 749 步接触爪座 19。球落在爪座上，不能据此推断完全释放。还缺侧向重力、提举、滑移、材料参数、负载扫描及刚性接触误差验证。
