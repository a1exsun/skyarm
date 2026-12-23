# k03 静态对照与 k02 原因核验

[登记 842f7c1](FEED_STRIP.md) 的两种装配共 24 个模型已在本机 MuJoCo 4.1.0 逐个编译比对，没有创建运行数据、调用动力学或打开相机。五固定面、反射板及各自触区均按名核查。两种方案的同名承载几何、材质、接触设置、触区、初始关节量、原驱动与参与运动的质量一致。分体方案没有给固定带增加自由度、驱动器或约束。

|固定端|A|B|C|D|Q|
|---|---:|---:|---:|---:|---:|
|共体版承载板和三触区的 bodyid|0|0|0|0|0|
|分体版承载板和三触区的 bodyid|22|23|24|25|26|
|分体版静态组 body_weldid|0|0|0|0|0|

**尚不能断言分体消除了串扰。** 若测量按独立 bodyid 归属，预期 C 单件只在 C 的相应触区产生信号。若按静态组归属，则五层仍可能共读。只改子体归属，不改接触、不裁掉读数。任一未加载区超过 0.01 N 即拒绝。若仍串扰，下一步应另行评估各固定段独立的支承反力测量，不能放宽占用规则。

## 已存接触的几何对照

只读 [k02](FEED_PAIR_RESULTS.md) 的 model.npz、steps_036881.npz。后 25 个传感器的 sensor_objid 按 5×5 排列，取各路后三列 15 个触区。用每个 fixed_C 接触的 contact_pos 作起点，contact_frame 前三列作方向，fixed_C 在第二侧时反向。将每个 contact_force 首列分别加到所有同体且沿正半射线相交的触区，按 contact_step 减 36000 汇总。另用仅包含起点的触区作对照。原包没有改动，复算不向工位提供读数。

末块 881 帧共 40 条 fixed_C 接触。半射线求交重建的 15 路载荷与实录最大差为 0 N，单看接触点归属最大差为 0.596136618 N。末帧起点只在 C，半射线穿过 C、D、Q，三层各自的入口、首区和全长均为 0.59446299 N。由此可复现上层误报。尚未检验分体信号，k02 保持失败。

静态重现命令如下，均不含仿真步进。

```sh
nice -n 19 sim/.venv/bin/python -B -m unittest sim.test_feed_strip
nice -n 19 sim/.venv/bin/python -B -c 'from sim.feed_strip import CASES; from sim.feed_strip_trial import compare; print([compare(case) for case in CASES])'
```
