# P03 三批采集与独立核验入口

[预登记](PAPER_OUTLINE.md) 71963d1 和[静态装配](PAPER_OUTLINE_STATIC.md)不变。采集与预测 f2f9f0e，评分与合成反例 33f9fa1，定向门禁 ea7d686。12 件按原顺序只编译，均有九镜、30 个传感器，前十件各 65 个几何体，末两件各 67 个。固定遮片和立柱保留碰撞，固定体质量设为零，原工位物理字段、纸面纹理与传感器逐项对照。11 项纯测通过。未执行动态或曝光，无动态净空、命中率或成功率结论。

## 执行边界

仅在取得独占交还后，主目录下单线程顺序执行下列三条，每批核退出码和首错，失败即停，禁止重试或覆盖。原 p01、p02 分母保持。总计最多 43212 步、36 帧、144 MiB。

```sh
export VECLIB_MAXIMUM_THREADS=1 OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
nice -n 19 sim/.venv/bin/python -B -c 'from perception.outline_capture import batch; batch(0)'
nice -n 19 sim/.venv/bin/python -B -c 'from perception.outline_capture import batch; batch(1)'
nice -n 19 sim/.venv/bin/python -B -c 'from perception.outline_capture import batch; batch(2)'
```

第三批打印 seal.json 原字节 SHA-256。先向独立核验方发送摘要，另进程使用当时记录的摘要调用 `perception.outline_score.main(seal_digest)`，禁止从待验目录自取摘要充当承诺。输出位于 `perception/out/paper_pair/p03`。各件 public 只含原始 RGB、轴深和焦距的 NPZ，先落盘再识别。识别函数只收内存公开观测和同步回执，不能接收目录、序号、纸源或私有姿态。每件 sealed.json 绑定预测、净空、轨迹和独立复核几何，预测绑定原帧。核验端另用原 p01 评分文件的固定摘要比对前八件逐步状态、接触和光幕。

## 读表

- audit.json 每件分 800 与 1000 两档。上游拒绝保留原因，tested 为假且 passed 为假。correct 判断码集和状态，local 另核四角原纸来源，full 另核实测轮廓、未知边缘与内区。误归单列。双码漏一不计通过。所有结果只作诊断。
- 末两件对每个已曝光视角，将真实有效码方形的原生像素中心射线投到遮片顶面。projected 是与遮片相交且遮片在前的像素数，confirmed 另要求轴深在 1.279 m 上下 2 mm 内。只有确认像素存在才算命中，不代表整码被挡。窄场反例还须拒绝前景、无唯一归属并核定位与已读来源。未触发窄场只记录广角证据。
- clearance.npy 每行对应一次 advance 后同一几何步。前两列为全部几何体世界包围盒最高点至机身最低面和支架最低面的竖向净空下界，单位米。末两件另列遮片、立柱对其余工位和包裹的包围盒最小距离，排除两者相互安装接触。非正或非有限即停。评分核行数和摘要，输出各列最小毫米数及首次最差步。仅覆盖离散采样和设计包络，未证明步间连续净空或实物装配误差。
