# 双臂工位离线重渲染

开发轨迹 flip_300（0012087）由程序控制。视频仅检查视觉复现，不能证明 Skydive 操作、
吞吐、无碰撞或分拣判定。最终正片待验收轨迹。详见 [校准和预算](REPORT.md)。

## 本机复现

从仓库根目录在 zsh 运行。只需本机 Blender 5.3.1，自带 Python 和 NumPy。
不启动物理，不保存偏好。一次运行一条命令，生产仿真或 UE 忙时避开 Metal 渲染。

```sh
mkdir -p render/out
export TMPDIR="$PWD/render/out" PYTHONDONTWRITEBYTECODE=1
export BLENDER_USER_CONFIG="$TMPDIR/config" BLENDER_USER_SCRIPTS="$TMPDIR/scripts"
export BLENDER_USER_EXTENSIONS="$TMPDIR/extensions" VECLIB_MAXIMUM_THREADS=1
function skyarm_blender() {
  nice -n 18 /Applications/Blender.app/Contents/MacOS/Blender -b --factory-startup \
    -noaudio -t 2 --python-exit-code 1 --python "$@"
}
pkg=sim/out/telemetry/flip_300
bundle=render/out/bundle/flip_300
skyarm_blender render/test_render.py
skyarm_blender render/bundle.py -- verify "$pkg"
# 仅首次生成，目标须为空。已有包直接 check。
skyarm_blender render/bundle.py -- build "$pkg" "$bundle"
skyarm_blender render/bundle.py -- check "$bundle"
```

之后可只复制 bundle 目录与 render 下的 Python 文件。保留包目录名用于右下角来源。
清单及文件哈希能检查传输损坏，不能证明发送者身份。请仅使用可信来源。

```sh
function skyarm_render() {
  skyarm_blender render/scene.py -- --bundle "$bundle" --threads 2 --device METAL "$@"
}
skyarm_render --shot handover --still 24 --look grey --samples 8 --out render/out/clay
skyarm_render --shot handover --still 24.15 --samples 12 --out render/out/grip
skyarm_render --shot scan --speed 1.25 --limit 48 --fps 24 --samples 6 \
  --res 960x540 --out render/out/scan_motion
# 选段及整段示例，按预算单独调度
skyarm_render --shot custom --camera overview --t0 23.9 --t1 24.3 \
  --speed 0.5 --fps 30 --samples 16 --out render/out/segment
skyarm_render --shot full --fps 30 --samples 64 --out render/out/continuous
```

每次用独立输出目录。frames 是不带字幕的中间 PNG，交付用 stills 下的 JPG 或根下 MP4。
render.json 记录来源、参数、帧时刻、接触深度及耗时。相同参数与源码可续渲，
同配置加 --force 重算。--every N 抽帧会同步将显示倍速乘 N。静帧按 1× 标记。
full 按记录起止时间等间隔取样；镜头预设 establish、pick、scan、scan_pov、handover、
flip、place 及 reel 的动作窗口只适合旧 flip_300。新包请按事件重新定时，使用 custom。
记录相机保留垂直视场，16:9 比原 4:3 多横向内容。精确对照用原分辨率。

## 校准

纯数值检查可独立跑，输出目录放在包外。

```sh
skyarm_blender render/calib.py -- --bundle "$bundle" --out render/out/numeric_run --skip-label
```

旧包完整复验如下。mjref 用现有 sim 虚拟环境读已存检查点并做正运动学，不推进物理。
只有该参考生成步骤需要原始轨迹包。Blender 不读原包。新包必须重新选实际存在的检查点，
禁止复用其他包的分割图。面单对照适用于底扫读到 p_label0 的轨迹。

```sh
function skyarm_reference() {
  nice -n 18 sim/.venv/bin/python render/mjref.py seg "$pkg" --out render/out/ref_run \
    --cam "$1" --steps "$2" --scale "$3"
}
skyarm_reference scan_bottom 7250 0.25
skyarm_reference overview 12000,16500 0.5
skyarm_reference right_wrist 12000 1
skyarm_reference closeup 27000 0.5
skyarm_blender render/calib.py -- --bundle "$bundle" --out render/out/calib_run \
  --mjref render/out/ref_run --device METAL --threads 2
sim/.venv/bin/python render/mjref.py decode render/out/calib_run/label_crop.png --expect SA51902866
```

本地门禁用 `uvx ruff@0.17.7 check render`、`uvx ruff@0.17.7 format --check render`
和 `sim/.venv/bin/python -I scripts/policy_lint.py render/*.py`。可指定
`RUFF_CACHE_DIR="$TMPDIR/ruff"`。16 个测试覆盖包缺损、重算哈希后的坏数据、接触、
插值和坐标系、事件时序、件号隔离及双轨净空。
