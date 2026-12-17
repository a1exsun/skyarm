# 开发短片交接

两片独立，均为开发仿真离线重渲染。以下是选镜与实测记录，未出正片。
首审图为 out/key_f.jpg 和 out/key_w2.jpg，单帧在同名目录的 stills。
首审后已把包名移出画面，末两镜改为时间右上、动作右下，拉远机位、
缩小主光源并降低补光以呈现真实投影。未改位姿、材质、几何。修订四帧已复审通过，画面锁定。
两片只在协调者开放渲染时段后运行。

## 两份来源

- flip.json 只用 sim/out/telemetry/flip_300_rest_931761b，程序控制，
  dirty 931761b，82.188 s。前版 dff96d5 在终点仍滑行，未拼用。
  原包 41095 行、773984 接触，峰值 0.612792 mm（第 3458 行，belt_z3 与 p）。
  底板峰值 0.087851 mm，最后 501 行箱心位置不变，末步四个 bin_A_floor 接触。
  14.960 s 底扫 SA51902866，28.584 s 交接，72.962 s 放置指令 A。
  计划 366 帧，15.25 秒。
- window.json 只用 cockpit/out/batches/20261217-170216/telemetry，单件窗口开发实测，
  dirty 8abf74f，141.746 s。原包 70874 行、493607 接触，峰值 0.578220 mm
  （第 58341 行，belt_z3 与 d0_769624）。底板峰值 0.059060 mm。
  evaluation/out/window-170216.json 的 source 为 unverified，register 为空，
  ops_bound、manifest_bound 和 asset_hash_ok 为真，终态 A、支持归因 supported，
  bin_A_floor 四点支撑共 9.81 N。底扫采集于步 63398，字幕按稍后 127.366 s
  的 decode 事件显示 SA85768162，136.282 s 才显示出口 A。末 0.4 s 箱心位置不变。
  计划 181 帧，约 7.542 秒。不据此认证操作者或推算产能。

接触按零基 contact_n_pre 对齐，全段最小 contact_dist 取反，均小于 1 mm。
这只检验记录深度。两个 JSON 分别锁定清单和 bundle.json 的 SHA-256。
按 README 的相对路径构包，分别命名 flip_300_rest_931761b、window170216。
镜头元组依次为机位、标题、起始仿真秒、帧数、倍速、零基审图帧和参数覆盖。
固定 24 fps，单镜头内第 k 帧取 t0 + k × speed / 24。切镜省略部分仿真时间。
片内角标保留仿真秒和倍率，沿片生成的 render.json 记录源包、模型清单摘要和每帧时刻。

## 出口复审

[两片四帧](out/outlets_v2.jpg) 上排双臂，下排单件，均为 1280×720、12 采样静帧。
原图在 out/outlet_flip_v2/stills 和 out/outlet_window_v2/stills。
四帧均可见完整 A 牌，右下动作栏避开支架，时间栏无临时目录名。
双臂顶标朝上，单件没有翻面，面单仍在底面。
按末两镜全部采样时刻对比箱体最低角和接收台顶面高度，差值介于 −0.054 与 0 mm，
仅为高度方向对照，支撑证据另见上文。未移动物体或添加假阴影。

## 编码与核验

在仓库根目录用本机 zsh 依次运行。脚本在 Blender 工厂设置下用 Metal 和两线程，
禁读 sim、cockpit，输出 1920×1080、24 fps、12 采样 H.264。每条结束会自动核验，
前条失败即停止。已完成的同配置 PNG 可续用。不同配置请保留旧目录并另选输出位置。

```sh
zsh render/film.zsh flip && zsh render/film.zsh window
```

双臂输出 render/out/dual_1080/film.mp4，窗口输出 render/out/window_1080/film.mp4。
各目录保留 blender.log、无字幕 frames、随片清单 render.json 和通过后写出的 verified.json。
仅复查已生成文件时执行以下命令。

```sh
nice -n 18 sim/.venv/bin/python -I render/verify_film.py render/flip.json render/out/dual_1080
nice -n 18 sim/.venv/bin/python -I render/verify_film.py render/window.json render/out/window_1080
```

核验覆盖来源摘要、时刻、步索引、帧数、PTS、编码规格、原 PNG 文件重复和解码帧重复。
摘要不能发现近似重复、字幕遮挡或光照闪烁，另需抽看每镜首中末帧与扫码切换。
开发自检复用了 960×540 的 48 帧旧样片，错报 47 帧和模拟时刻偏移 1 ms 均被拒绝。
