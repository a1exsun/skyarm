# 国内成品双指爪 · 原厂模型和成交口径

2026-12-17。**PiPER、PiPER-X 原版能直接编译。B601-RS 两个入口均能空载开闭，只有抓取场景排除了底座异常，两个入口都有软限位越界。** 全部保持待讨论。整面平带不留缝、不预置悬边。70 或 100 mm 行程均不足以单爪横跨 [B7](b7.zh-CN.md) 的 250 mm 外宽。没有验证这些单臂的双侧指背接触、持续夹力或整箱提举。

## 松灵

[agx_arm_sim](https://github.com/agilexrobotics/agx_arm_sim/tree/10eb262ca3456da124c9eac08410277eece9b319/mujoco/agilex_arm) 的 README 声明 MIT。按[输入一](piper.sha256)、[输入二](piper_x.sha256)分别直读 agilex_piper/piper.xml 和 agilex_piper_x/piper_x.xml。两者都是 6 臂轴、2 滑指、7 个位置伺服。第一指驱动，第二指以负一倍等式跟随，未见物体绑定。未执行开闭。

|原版|单指目标|最大总行程|静止最大位置项|碰撞与惯量|
|---|---:|---:|---:|---|
|PiPER|0–35 mm|70 mm|40 × 0.035 = 1.4 N|每指两个薄盒，滑动摩擦 1，各约 26.48 g，三主惯量均为 0.001 kg·m²，默认指间接触约零距离|
|PiPER-X|0–50 mm|100 mm|40 × 0.050 = 2.0 N|每指一个网格，滑动摩擦 1.5，各 25 g，显式全惯量，编译器开启 balanceinertia，指间排碰，带 D435 模型|

两者 kp=40 N/m、kv=5 N·s/m、传动比 1、执行器限幅 ±10 N。在目标和实际位置都在行程内且静止时，最大误差只能是单指全行程。60 mm 对称间隙、关爪目标零时，位置项都只有 1.2 N。此为单个广义驱动力，不能按两指翻倍，也不能代替商品夹力。另一个 piper_body.xml 有两个 kp=200 的指执行器，未混用。[NERO](grippers.zh-CN.md) 同为约 100 mm，kp=1000，限幅 ±10 N，不能套用其响应。

[默认位记录](mainland173.jsonl)含归档哈希，普通型号另含两个未引用文件，复核以 XML 及引用清单为准。用 MjModel.from_xml_path、全新 MjData 和一次 mj_forward，取关节序号 6、7 的体上启用碰撞的几何。将盒八角或编译网格顶点按 geom_xmat 和 geom_xpos 变换，减 xanchor[6] 后投影到 xaxis[6]。geom_mm_mu 依次为几何编号、投影最小和最大毫米值、滑动摩擦。两轴同向，零位两内边约重合，按相反行程外推总开口。未计掌部干涉和有效接触深度。

## 矽递 B601-RS

[厂商 RS 原版](https://github.com/Seeed-Projects/reBot-DevArm/tree/2ee1ab7526ef9ca1efc143666f9bc5298108d0e0/Rebot_Arm_description/RS/mjcf) 根许可 CERN-OHL-W-2.0，腕部第三方资产另见 THIRD_PARTY_MODELS.md。只用 RS 默认配置。每指 55.9 g，前、中、后、滑座、止挡五段碰撞，滑动摩擦 1.5，六维接触。joint7 是 0–50 mm 滑动驱动，两条等式一比一联动左右滑指。两指互相排碰，未见焊件、吸附或物体等式。

**独立臂默认位不能当无碰撞基线。** [初态正解](rs173-base.jsonl)中 base_link 与 link1 四点各重合约 10.4 mm，exclude=0，efc_address 为 6、10、14、18。mj_contactForce 各报约 1.129 MN 法向数值反力。将每点的四行锥约束力单独保留，其余置零于临时向量，用 mj_mulJacTVec 投影，J1 分别约 +0.02019、+0.02346、+0.02276、+0.02113 N·m，合计 +0.08753 N·m。巨大局部反力并未等量转成驱动轴力矩，不能解释为实物承载。另有 link2 与 link5 重合约 0.013 mm。

原厂 rs_grasp_scene.xml 包含原臂，新增排碰 world/link1、base_link/link1、link1/link2、link2/link3、link2/link5、link3/link4、link3/link5、link4/link5、link5/link6，另重复两指排碰。底座接触不再进入求解，几何未修正。三件原有自由物红方块、蓝块、黄筒均保留，初态仅红蓝接触桌面，后续每段仅三物与桌面接触。ik_target 是无碰撞动捕标记，无等式绑定。未回写状态。

|入口与步长|开末|卸力后|关末|卸力后|全程投影极值|驱动滑轴极值|
|---|---:|---:|---:|---:|---:|---:|
|[独立臂](rs173.jsonl) 2 ms|101.120|100.112|−1.231|−0.223|−1.723 至 101.517|−1.065 至 51.006|
|[抓取场景](rs173_scene.jsonl) 1 ms|101.123|100.115|−1.234|−0.226|−1.668 至 101.546|−0.851 至 50.844|

单位 mm。按两前段碰撞网格在右滑轴上的内边测有符号间距，初始 −0.055。负号表示投影重合。两次均从原始初态开始，夹爪依次 +2、0、−2、0 N，各 0.85、0.15、0.85、0.15 秒仿真时间。仅写 ctrl，前六轴补偿 qfrc_bias，包含重力和速度相关项。两次均无求解器警告，不能抵消软越限，超过 100 mm 的部分不计有效开口。场景还改变了步长、求解设置和环境，不能把差值单独归因于排碰。

[原厂力矩说明](https://wiki.seeedstudio.com/cn/rebot_arm_b601_rs_mit_control/)列 J1–3 额定 11、峰值 36 N·m，J4–6 额定 5、峰值 14 N·m，建议约 70% 工作空间。模型 ±36 和 ±14 对应峰值。J7 模型 ±500 为直线驱动输入界限，实物电机转矩还需传动和效率换算，两者均不能直接用作持续夹力。

[官网教程](https://wiki.seeedstudio.com/rebot_arm_b601_rs_web_simulator_developer_guide/)指向的[控制包](https://github.com/Yang-Ci/ReBot_Arm_DigitalTwin_RS/tree/b54d529c30118d602fcb8c200bfacad21724565a/rebotarm_ros2_RS/src/rebotarm_mujoco_rs)声明 Apache-2.0，仅静读。mujoco_rs.launch.py 和 mujoco_sync.py 默认 kinematic，后者 433–450 行直接写臂、驱动和双指位置并清速度。physics 分支 505–520 行才写控制并步进。本次没有调用网页、上游脚本或硬件接口。

## 其他原厂证据

- [睿尔曼 rm_models](https://github.com/RealManRobot/rm_models/tree/cff49bb40f5ed0728505c03bff0e521a0dc21acd) 为 Apache-2.0。GEN62-B-C4、ECO65 三版及 RM65 五版未见连爪。RM65 的 V 版额外关节为相机。thirdparty 下 EG2-4C2 有七个碰撞、六转轴、五从动、一位置传动及单独转接板资料。[ROS 2 humble](https://github.com/RealManRobot/ros2_rm_robot/tree/5f6c295d4f181c8428302e211e9cb53a4c3983bf) 的夹爪消息也不足以确认配套，暂不计入。
- [大象机器人 Pro 630](https://github.com/elephantrobotics/mycobot_ros2/tree/cb735443133a15eb0efadf206b95ad14225aede6/mycobot_pro/mycobotpro630_gazeboros2/config) 包声明 BSD。Pro630gazebo 分支拉取失败，改查原厂 gazebo 分支。firefighter.urdf.xacro 默认带力控爪，含双侧碰撞、五从动和 ros2_controllers.yaml 中的爪控制器。仅确认仿真入口，未构建 ROS 或验证接触，不作低价承诺。

## 采购口径

国内四条为协调方提供的采购公告转载，本次未独立核到完整明细。单位人民币，双份推算不含新增集成。爪版本、税费、运费及法兰适配未明确处均待核，不代表当前零售承诺。

|来源|单套或整包|两臂口径|
|---|---|---:|
|[中南大学](https://www.yfbzb.com/winbid/detail/20260920_632933187.html)|PiPER 含爪、固定器 9,999，爪版本未写|19,998|
|[南开](https://www.yfbzb.com/winbid/detail/20261116_647973808.html)|NERO 配爪、相机及支架固定器 17,276|推算 34,552|
|[PiPER-X 双臂](https://www.bidcenter.com.cn/news-458051488-4.html)|含爪、示教器、三台 D435i 和支架，与 XML 的 D435 配置有别|整包 37,200|
|[分项公告](https://www.qianlima.com/bid-629863263.html)|NERO 14,100 加 100 mm 松灵爪 1,200，待确认配套|推算 30,600|

[矽递 SKU 100019336](https://www.seeedstudio.com/reBot-Arm-B601-RS-Bundle-p-6898.html) 规格表额定 2.5 kg。按协调方采价，含爪已装机 US$1,799 加电源 79 和台夹 14.70，单套 US$1,892.70，双份 US$3,785.40。未折算汇率和落地税运，额定负载未验证为夹爪可持续持重。

## 本机复核

按上述固定提交将松灵和矽递分别放在 research/work/grip8e1/a 和 research/work/b7/rs，保留原相对路径。Mac 本机沿用 Python 3.12.11、MuJoCo 4.1.0、NumPy 2.5.5。独立臂定稿两次输出一致。以下两次空载须串行。

```sh
(cd research/work && shasum -a 256 -c ../piper.sha256 ../piper_x.sha256 ../rs173.sha256 ../rs173_scene.sha256)
nice -n 19 sim/.venv/bin/python -I research/rs173.py
nice -n 19 sim/.venv/bin/python -I research/rs173_scene.py
```
