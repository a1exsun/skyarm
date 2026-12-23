# J02 第一轮盲集离线回放预览

这是按真实 Skydive 试次封存轨迹的离线回放，不是 Skydive 屏幕录像。第一轮 28 件（结果见
[runner/BLIND_J02.md](../runner/BLIND_J02.md)，81c720f）没有录屏。画面由
runner/out/j02-panel-interact-*/ 中封存的 trace 分块逐步取 xpos、xquat，用原厂网格在 Blender 摆位渲染，
不步进物理，不改结果。面单按快照里的 FIXTURES 和 labels.FACES 贴回箱面，纸心与 model.npz 的 geom_pos 对齐核过，
印图按登记哈希读取。

- 本机成片 render/out/j02_blind_r1_preview.mp4：H.264，1920×1080，24 fps，4596 帧，191.5 秒，约 6.3 MiB。
  SHA-256 `223c5df60b22e33b9c7e4c38e9fb34e743930840fdf1608d4548438d3307ef2f`。片头 4 秒，27 件各 6.5 秒（52 张渲染帧，每张停 3 帧），件 20 为 8 秒（64 张），片尾 4 秒。
- 本机总览 render/out/j02_blind_r1_overview.png：28 格，每格为该件末帧。SHA-256 `7f7f2f270a99f10892908582cc2f5d19083399fb8ec6a7c88e42e9ccc02c6fc0`。
- 两者均在被忽略的 render/out，不入库。重做：`zsh render/blind_j02.zsh`（已渲染的件目录会跳过）。
  Cycles 6 采样，1280×720，四路并行，首次约 25 分钟。

## 叠加来源

件号、工装、期望道（面单解码后查 nero_routes.txt）、选点与选道（report 与 command 事件）、窄镜读数（publish
事件）、实到道（evaluation/j02_landing.py，末 500 步唯一承载）、判分、未受理点击（native.json 中未对上命令的点击）
都取自档案。只有 Skydive 用时取自 runner/BLIND_J02.md，档案里没有指令下达时刻。件 20 没有 select 回执，
选点为原生点击按其余 27 件的页面偏移换算出的约值 (643, 401)，标“被拒”。

## 核对

- 数据层：28 件的工装、期望、读数、请求、实到、结果和“重点一次”都与 runner/BLIND_J02.md 一致，0 处不一致。
  左右臂接触与臂–结构件接触均为 0。
- 画面层：verify 模式把解码后的 4596 帧逐帧与重新合成的画面比较，384×216 灰度平均绝对差最大 0.27（阈值 3）。
  另从解码视频取每件末帧，逐件人工核读侧栏与时间轴，与上表一致。
- 措辞差异：runner/BLIND_J02.md 写件 20“未动”。档案显示包裹按进料走了 568 mm 到扫描位后停住，从未分流，
  画面写作“包裹未分流”。
- 时间轴末事件（工位终态）落在最后记录步之后一步，只在每件末帧显示。
