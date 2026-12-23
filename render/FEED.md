# 混合进料离线关键图与失败记录

本机 Blender 5.3.1，12 采样，1440×810，Metal、两线程、nice 18 串行静帧。
独立数值试验，材料未经实物标定。没有机械臂、执行器补动作、姿态修正、补地面或成片。
以下目录相对 render/out。本地每组有 index.json、无字幕 PNG 和带中文说明的 JPG。
已核对全部 13 张 JPG 及对应 XML、NPZ 和节点摘要。保留旧片和首版失败帧。

| 来源与帧号（零基） | 图片 |
|---|---|
| v2/dev/47_soft_1000us，20，负 Y 射线被小箱挡住 | [队列](out/feed47/00_queue.jpg) · [侧视](out/feed47/01_side.jpg) |
| v2/dev/102_soft_1000us，20，负 Y 射线未被小箱挡住 | [队列](out/feed102/00_queue.jpg) · [侧视](out/feed102/01_side.jpg) |
| 47，631，筒端外伸 14.278 mm | [裸筒](out/feed47/02_drum.jpg) |
| 47，20 与 631，节点去刚体运动后 RMS 从 0.173 到 11.791 mm | [入带](out/feed47/03_bag.jpg) · [内盒穿出](out/feed47/04_bag.jpg) |
| v2/flat/press_soft_250us，1596、4200、7400 | [加载前](out/feed_soft/00_press.jpg) · [持压](out/feed_soft/01_press.jpg) · [卸载后](out/feed_soft/02_press.jpg) |
| v2/flat/press_rigid_250us，同上 | [加载前](out/feed_rigid/00_press.jpg) · [持压](out/feed_rigid/01_press.jpg) · [卸载后](out/feed_rigid/02_press.jpg) |

## 47 号穿出反例

0.631 s，皮面是 XML 的 104 个定向三角形和 NPZ 的 54 个世界坐标节点。
内盒局部 y=+36 mm、z=+20 mm 的棱，从 x=−51 到 +51 mm，
沿正方向与下列两面相交。棱端编号按三个坐标依次取负、正号的笛卡尔积排列。

|方向|面|节点|棱参数|世界坐标 m|
|---|---:|---|---:|---|
|出|88|16、26、28|0.248709216|−0.494672、−0.087623、0.045925|
|入|95|26、38、28|0.581958631|−0.497820、−0.121469、0.045935|

棱段长度 33.991 mm，不能当作法向穿透深度。八角对闭合皮面的立体角绕数均约为 1。
该帧两面对应的接触表负距离绝对值均小于 0.015 mm，整包峰值 0.727 mm。
仅核对求解器接触或仅核对角点均会漏报。这里检查的是节点中面，未将 3 mm 接触半径
烘成额外几何。算法只报棱穿过面内部的交点，不能排除面内共面、端点接触、整盒在外、
反向穿刺等情况。其余抽查时刻未发现此类交点，不能推及未抽查帧。

原始证据 SHA-256

```text
b75779445374d5bc37a202b2660570678fd34aee618af628329b694404caff7e  47_soft_1000us.xml
c0be868c1b11595fe5eaab00f142ed26825210aa12a27959a8afcbfec6231625  47_soft_1000us.npz
e6dd4045988b6c564a2e0ed164e2e9b098c8913e42129c85f7512ee26d61c473  feed47/04_bag.jpg
50231fca0e0e76eb5b397262574da72b18f1d586db5dd2060b7532fd5532252e  feed47/04_bag.png
bac8409d57ca4c9ad991ba5064012652cc997ef0abe00f4688e3cc2b7a791144  feed47/index.json
```

## 复核和重建

从仓库根运行。只读 sim/out/mixed_feed 下成对的 XML、NPZ。v1 以 v2/frozen.sha256
核对，v2 检查 ledger.jsonl 中的计划、启动和完成记录与两项摘要。pilot 无登记，只供探索。
渲染帧按 t 就近取原步。索引含时刻、姿态、接触行区间和原值、节点摘要、相机与标注。

```sh
nice -n 18 sim/.venv/bin/python -IB render/feed.py v2/dev/47_soft_1000us --crossings 0.631
nice -n 18 sim/.venv/bin/python -IB -m unittest discover -s render -t render -p test_feed.py -v
```

仅在取得串行窗口时按 README 设置 skyarm_blender。下列新目录各自独占，已存在则拒绝。

```sh
skyarm_blender render/feed_scene.py -- repeat47 v2/dev/47_soft_1000us \
  queue:0.02 side:0.02 drum:0.631 bag:0.02 bag:0.631
skyarm_blender render/feed_scene.py -- repeat102 v2/dev/102_soft_1000us queue:0.02 side:0.02
skyarm_blender render/feed_scene.py -- repeat_soft v2/flat/press_soft_250us press:0.399 press:1.05 press:1.85
skyarm_blender render/feed_scene.py -- repeat_rigid v2/flat/press_rigid_250us press:0.399 press:1.05 press:1.85
```

## 解释范围

- 遮挡只查从薄封中心沿 −Y 到 y=−1 m 是否穿过小箱。全景用斜俯机位，侧视用正交负 Y 机位。
  101 号已知跌落失败，未用作正常进料。滚转用相邻局部轴投影累加，47 全程 8.25407 rad，
  对照 spin 积分 8.25436 rad。圆筒外伸按轴线端点与半径投影之和计算。
- 软皮逐帧直接用节点世界坐标和原始三角连通性，UV 固定在初始主轴坐标系；
  刚体用 xpos 和 wxyz 姿态，皮带按 speed 对相邻记录时差积分。纸箱胶带、印刷线、
  颜色及灯光是展示材质。首版外皮偏方，圆筒印记在外伸帧不可辨，带面条纹密，
  字幕信息多。后续应使用更新的物理包，再评估筒身多方位轴向印记、低频带纹与简化标注。
- 0.399、1.050、1.850 s 分别是加载前、持压和卸载。以 [1,1.1) s 每步压板法向力之和
  取均值，含无接触零帧。flat 两组初态、行程与外形核对后为 5.97819、6.00000 N，
  两者及 6 N 目标相互差均不超过 0.1 N。图内分别列即时力与均值。dev 的 250 µs 软组
  为 6.39296 N，不能混作同载。v1 同指令也不等载。数值接近不表示材料已经标定。

## v2/cells 复核与选帧

对照 [47](../validation/enclosure/cells_47_soft_1000us.json) 和
[101](../validation/enclosure/cells_101_soft_1000us.json) 的 SHA-256、步数、步长、
内盒尺寸和零异常记录。两组分别为 3686、5605 帧，间隔 1 ms。逐帧核对了 54 个节点
与世界位姿、104 个三角面面积非零、网格闭合和时间序列。全程零交面结论来自上述独立
报告。渲染侧另查 0.020、0.631 s 和各自首次触栏帧的内盒外棱，均无穿出。
旧 dev 47 的 0.631 s 仍检出 88 和 95 两面。旧 dev 101 的跌落记录不适用于 cells。

- 每个 cargo 的 24 个碰撞盒原样重建。先核查共用刚体和 6×4 无缝排列，
  仅在外棱检测时用合并尺寸。护栏内缘 y=±352 mm，带宽 720 mm，均取自 XML。
- 两组 0.020 s 薄封中心负 Y 射线均受挡，不能作为无遮挡对照。47 的圆筒在
  0.510 s 首触 rail_r，101 在 1.701 s 首触 rail_l，按接触对与正法向力筛选。
  0.450 s 到 0.510 s 可查看筒身轴向宽窄印记和端面偏心印记的转动。
- compare 固定旧图世界坐标、灯光、诊断材质和 610 mm 正交画宽，不跟随新袋中心。
  studio 单独输出，皮面只改 UV 着色，未平滑或增厚。印刷、胶带、薄封封边与薄膜
  高光均为示意，不代表材料标定。渲染索引另记几何局部尺寸、偏移、逐帧姿态和抽查交点。

仅在收到串行窗口通知后按 README 设置函数，按顺序执行，先审第一张。以下为预定路径。

```sh
skyarm_blender render/feed_scene.py -- cells47_check v2/cells/47_soft_1000us compare:0.631
skyarm_blender render/feed_scene.py -- cells47_studio v2/cells/47_soft_1000us \
  queue:0.020 drum:0.450 drum:0.510 bag:0.631 --studio --samples 20
skyarm_blender render/feed_scene.py -- cells101_studio v2/cells/101_soft_1000us \
  queue:0.020 drum:1.701 --studio --samples 20
```

### 本机关键图审阅

已执行上述三组命令（2bdf4e0）。首版展示袋近景被真实护栏遮住下缘，
另用较高的展示机位拍摄同一步。诊断机位未改，眼点、目标、正交画宽与旧索引相同。
复现原版展示袋近景需用 2bdf4e0 的机位参数。原画和索引全部保留。

- [同机位复核](out/cells47_check/00_compare.jpg) · [原始失败](out/feed47/04_bag.jpg) ·
  [高角度袋皮](out/cells47_detail/00_bag.jpg)。棕色三角已不可见，皮面仍有明显分片。
- [47 全景](out/cells47_studio/00_queue.jpg) · [靠近](out/cells47_studio/01_drum.jpg) ·
  [右侧接触](out/cells47_studio/02_drum.jpg)。端面短线和沿轴印记均随筒转动。
- [101 全景](out/cells101_studio/00_queue.jpg) · [左侧接触](out/cells101_studio/01_drum.jpg)。

```sh
skyarm_blender render/feed_scene.py -- cells47_detail v2/cells/47_soft_1000us bag:0.631 --studio --samples 20
```

## 进料开发短片 mix24

两组独立记录，切到 101 组时仿真时钟归零。24 fps，按记录原步取样，
不插值、不倒放、不补动作。带面按累计位移着色，袋面按逐步节点和初态 UV 重建。
全景提高俯角以减轻近侧护栏遮挡。分镜跟随物体，不能用屏幕平移量代替实际速度。

| 成片帧（含两端） | 组 | 实录毫秒 | 倍率 | 取景 |
|---|---|---|---|---|
| 0–29 | 47 | 0–290 | 0.240 | 随机排布与起步 |
| 30–59 | 47 | 318–782 | 0.384 | 筒身滚转，510 ms 首触右栏 |
| 60–83 | 101 | 0–184 | 0.192 | 软皮落带形变 |
| 84–107 | 101 | 200–752 | 0.576 | 第二种排布与邻件 |
| 108–137 | 101 | 821–1981 | 0.960 | 1701 ms 首触左栏 |
| 138–161 | 101 | 2021–2941 | 0.960 | 队列随带行进 |

按 README 设置函数后在独占窗口串行运行。每镜独占新目录，保留无字 PNG、
带字 JPG 及 index.json。重跑需改用新前缀。编码仅用两位帧号的 JPG。

```sh
for j in 0 1 2 3 4 5; do
  seed=101
  if (( j < 2 )); then seed=47; fi
  skyarm_blender render/feed_scene.py -- "mix24_$j" "v2/cells/${seed}_soft_1000us" \
    --cut "$j" --samples 12 || break
done
nice -n 18 ffmpeg -v error -n -threads 1 -filter_threads 1 -framerate 24 -pattern_type glob \
  -i 'render/out/mix24_[0-5]/[0-9][0-9]_*[emg].jpg' -an -c:v libx264 -preset slow -threads 2 \
  -crf 15 -pix_fmt yuv420p -movflags +faststart render/out/mix24_verified.mp4
```

### 成片核验

[唯一验收版](out/mix24_verified.mp4) · [解码拼图](out/mix24_review.jpg)。
SHA-256 为 `dabafad339f48f1a78ea7997c63606fc25e437eecd406a0f5b647b7a2fb08e8f`。
两次时长检查失败的试编码保留为 mix24_rejected_*，分别混入缩略图和漏选 bag。
上方命令限定 queue、drum、bag 的末字母，排除临时缩略图。使用干净的独占目录。

- 本机 Blender 5.3.1，Metal，双线程，12 采样，nice 18 串行。每帧保留原画。
  逐镜索引在 render/out/mix24_0 至 mix24_5。以独立 enclosure 摘要复读 XML 和 NPZ，
  逐帧比对组别、时间、帧号、倍率文案、姿态、节点哈希、接触行和带位移。
  162 帧棱面抽查均无交点。袋特写 24 帧所有节点投影距离画边至少为对应尺寸的 13%。
- H.264，1920×1080，24 fps，6.75 s。verify_film.media 全量解码和逐帧 PTS 校验通过。
  162 个无字 PNG 的 SHA-256 各异，解码后 162 个帧摘要也各异。JPG 与视频逐帧缩至
  320×180 灰度，平均绝对误差均值 0.142，最高 0.204（8 位）。去掉顶部 22 行后，
  相邻帧亮度差最大的五处为 30、60、84、108、138，最小帧间平均差 0.0129。
  末镜跟拍随带稳定段，画面变化很小。
- 拼图每行一镜，含首尾帧和中间抽帧。触栏帧和袋体接触阴影可辨。
  第二镜以圆筒为主体，邻袋局部入画。末镜真实近栏部分遮筒。
  本片不包含扫码、机械臂或感知结果，不能证明实物材料响应或生产表现。
