# NERO 整带小件开发试验 · 离线静帧预登记

只读五包重放中的 left_parcel 补测。仅此包带终态。
单件 60 mm、180 g，左臂夹持，右臂待机。整带静止，无随机来料或软袋。
保留约 0.83 mm 持重滑移，非三次预登记抓取的通过证据。无假面单、支承或补动作。

- 锁定重放所用报告与原厂清单，逐文件 SHA-256。步前 k×2 ms，误差 <1 ns；
  末步后 25.500 s 单独验证，不当作有接触记录的采样。
- 以 model 的双臂基座和关节树从 qpos 前推，核对两座外参与全程七体位姿，
  位置与旋转矩阵元素最大偏差 <1e-8。自由体不从手指推算。
- 直接用原厂 XML group 1 和未中心化 OBJ/STL，按局部外参转至连杆系。
  每件反变换进编译 geom 坐标，核对 AABB 中心和半长，误差 <1 µm。
  不二次施加编译网格的质心旋转。Blender 复查世界坐标，误差 <2 µm。
- 正交全景第 4000 步（8 s，提起前），低角度第 5500 步（11 s，离带），
  指尖第 9750 步（19.5 s，稳持末段）。全景斜看两座，近景从斜侧看两指，
  可调整取景避免遮挡，不改帧时与物体。固定外参安装处未录制支架，不虚构机构。

## 数据核对与复现

[五包重放记录](../telemetry/NERO_REPLAY.md)与[工位说明](../sim/NERO.md)。
只读 sim/out/nero/left_parcel 下 report.json、scene.xml、model.npz、trace.npz
及 research/nero.sha256 中的 13 份原厂文件。无 MuJoCo、控制器或重放进程依赖。
台架开发试验未覆盖大箱，单件静止摆在整面带上。纸质外观与机械喷涂仅是着色。

本机全 12,750 步七体最大分量误差 2.22×10⁻¹⁵；24 个 visual 的 AABB
最大误差 3.68 nm。时钟、四元数、中心偏移、损坏 STL 的合成负例均拒绝。
第 4000 步有带面和两指接触，方件最低角相对带面 −0.0116 mm。
第 5500 和 9750 步均仅有 1–23、1–25 两指接触，最低角分别高 73.006 和
72.654 mm。高度差包含手臂运动及倾斜，不等同于全程指面相对滑移。

仓库根目录轻测。最后一行按 README 设置 skyarm_blender 后仅在独占时段执行。
目录必须未使用。原图和索引保留在 render/out，索引包含各帧世界姿态与接触点。

```sh
nice -n 18 sim/.venv/bin/python -IB render/nero_raw.py
nice -n 18 sim/.venv/bin/python -IB -m unittest discover -s render -t render -p test_nero_raw.py
skyarm_blender render/nero_scene.py -- nero_parcel_v2 wide lift tips
```

## 静帧复核

[双臂全景](out/nero_parcel_v2/wide.jpg) · [低角度离带](out/nero_parcel_v2/lift.jpg) ·
[指尖](out/nero_parcel_v2/tips.jpg) · [索引](out/nero_parcel_v2/index.json)

原厂 link2 和 link4 分别有 13、512 个重复三角形（按无序顶点编号计）。
首次试跑时通用网格清理改变了面数，自检中断。改为直接导入并逐项核对面顶点顺序。
三图全部世界顶点最大分量误差 0.110 µm 以内。Blender 5.3.1、Metal、24 采样，
1920×1080、两线程串行约 12 s，原画、标注及索引合计约 6.2 MiB。
两座下方无支架，视觉上悬空。低角度可见带面阴影，两指与方件相对位姿来自实录。
静态图不能量出全程滑移，画内滑移提示依据工位记录。
