# P04 近镜支架静态核查与入口

[预登记 f7fbb9b](PAPER_FLAG.md) 后对全部十二件固定公开装配逐件编译。九镜、30 传感器，无遮挡组 65 个几何体，左右遮挡组各 67 个。仅新建固定体及两件不透明碰撞几何，原物理数组、原纸纹理、原网格和传感器对照通过。三批模型 extent 均为 22.3323973 m。原广角近裁距 223.324 mm，窄场拟设 66.997 mm。视场检查以整个遮片和支柱的包络计算，未借助广角近裁隐藏遮片。

|净空下界或视场余量，mm|左遮|右遮|
|---|---:|---:|
|广角右边界至组件|21.894|24.044|
|中心窄场左边界至片顶左边|6.580|8.730|
|支柱至中心镜头机身|17.000|17.000|
|支柱截面至轨道左边|8.500|10.650|
|窄场近裁至片顶|32.502|32.502|
|片底至最高光幕|1074.500|1074.500|

以 P03 机身最小净空 354.815 mm 推算，原几何体最高点约 1045.185 mm，片底、支柱底对其竖向下界预计分别 254.315、255.315 mm。轨道和机身沿用设计包络，支柱上端与轨道接触。未验证实际承载和装配偏差。上述估计不代替动态结果，未来 clearance.npy 逐几何步列出机身、支架、片底、支柱底对原工位的竖向下界，无遮挡组只列前两项。

纯测为 `nice -n 19 sim/.venv/bin/python -B -m unittest perception.test_flag_trial perception.test_outline_trial perception.test_paper_outline`。五项新增及十一项既有纯测通过。覆盖近裁失败、前景深度缺证、相邻纸位误遮、局部码误归、空白和净空不足。仅验证合成阵列和静态模型。

## 后续独占入口

只有独立确认、定向锁定且正式交还后才可执行。每批一次，退出码非零即停，不覆盖。沿用同一 `outline_read`，首拍后才统一切换窄场近裁面。先保存匿名原始 NPZ，再封存预测与参考，禁止私有信息参与触发和解码。

```sh
export VECLIB_MAXIMUM_THREADS=1 OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
nice -n 19 sim/.venv/bin/python -B -c 'from perception.flag_capture import batch; batch(0)'
nice -n 19 sim/.venv/bin/python -B -c 'from perception.flag_capture import batch; batch(1)'
nice -n 19 sim/.venv/bin/python -B -c 'from perception.flag_capture import batch; batch(2)'
```

第三批打印 perception/out/paper_pair/p04/seal.json 的原字节 SHA-256。先交独立方保留，再在单独进程用此前传出的摘要调用 `perception.flag_score.main(seal_digest)`。逐件看 audit.json 中 p03_match、same_depth、same_rgb、upstream、tested、slots、visible、local、full、misassigned 与 passed。遮挡组的 local 只核未遮位，不能据此声明全件唯一。无传感器证据不得宣称遮挡命中。

## 固定件停位灵敏度

对名义纸面 z=60.1 mm、偏航为零的有效区做像素中心纯几何对照。下表按两档两侧合计四种投影，取目标有效区落入片顶的比例范围。只用标称几何和合成深度，不用运行后姿态调片。

|停位 x 偏差 mm|−20|−6|−2|0|+2|+6|+20|
|---|---:|---:|---:|---:|---:|---:|---:|
|投影比例 %|9.3–11.8|85.5–87.0|100|100|100|85.5–88.2|9.3–11.8|

因此即使停位仍在原光幕 ±20 mm 范围内，也不能保证命中。实际按预登记的 95% 门限和逐像素深度判定，未命中保留失败。
