# 开发短片交接

两片独立，均为开发仿真离线重渲染。以下是选镜与实测记录，未出正片。
首审图为 out/key_f.jpg 和 out/key_w2.jpg，单帧在同名目录的 stills。
首审后已把包名移出画面，末两镜改为时间右上、动作右下，拉远机位、
缩小主光源并降低补光以呈现真实投影。未改位姿、材质、几何。修订尚待复看。
当前批次仿真独占期间不启动 Blender。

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

## 恢复调度后

先按 README 设置环境及 skyarm_blender 函数。以下逐条串行执行，使用新输出目录。
审图先运行带 --proof 的命令，等批准后再做对应成片。不得与实时测评争用。

```sh
function skyarm_edit() {
  skyarm_blender render/scene.py -- --bundle "render/out/bundle/$1" --edit "render/$2.json" \
    --out "render/out/$3" --fps 24 --device METAL --threads 2 --res "$4" --samples "$5" "${@:6}"
}
skyarm_edit flip_300_rest_931761b flip proof_flip_v2 960x540 6 --proof
skyarm_edit window170216 window proof_window_v2 960x540 6 --proof
# 审核通过后
skyarm_edit flip_300_rest_931761b flip dual_1080 1920x1080 12
skyarm_edit window170216 window window_1080 1920x1080 12
```

最终检查 film.mp4 的 H.264、分辨率、帧率、总帧数、连续 PTS、帧摘要和无字幕
PNG 重复情况，对照 render.json 与镜头表逐帧核算时刻，抽看各镜头首中末帧和扫码切换。
