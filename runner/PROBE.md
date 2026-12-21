# Skydive 能力探针

目的：量出官方 ChatGPT Skydive（macOS 电脑操作模式）实际能做到什么。OpenAI 文档只写了点击、输入和滚动，没写双击、右键、拖动、按键、点击精度和对移动目标的反应。连按两次 Esc 会停止 Skydive，所以页面从不要求按 Esc，右键菜单也被页面拦住，不会弹出需要 Esc 关闭的系统菜单。

不接仿真、不接真机，也不花额度。页面不判对错，只记录原始事件，成绩全部离线从日志算出。

## 文件

| 文件 | 作用 |
|---|---|
| `cockpit/probe.html`、`probe.js`、`probe.css` | 十站探针页。同一脚本在 `probe-mode=view` 时绘制只读观察页 |
| `cockpit/probe.py` | 页面服务（127.0.0.1:8784）、逐条日志、只读事件流（127.0.0.1:8785，接入即关读端，沿用 sim/live.py 的做法） |
| `cockpit/probe_view.py` | 本机观察页（127.0.0.1:8783），从事件流重画同一批站点并叠加指针、按键和输入 |
| `runner/probe_prompt.txt` | 冻结指令，UTF-8，SHA-256 写在 probe.py 的 `PROMPT_SHA256`，不符时服务拒绝启动 |
| `runner/probe_score.py` | 离线评分 |
| `cockpit/test_probe.mjs`、`cockpit/test_probe.py`、`runner/test_probe_score.py` | 页面逻辑、服务与事件流和观察页、合成日志评分，三者都在 `scripts/check.sh` 的 boundaries 分区 |

## 十站

| 站 | 内容 | 记录 |
|---|---|---|
| 1 点击精度 | 依次点 40、20、10、5 px 圆点中心 | 点击坐标、圆心、直径 |
| 2 双击 | 双击 40 px 圆点 | dblclick 是否出现、位置 |
| 3 右键 | 在圆点上点右键 | contextmenu 是否出现、位置 |
| 4 拖动 | 把手柄 A 拖进圆圈 B（直径 60 px） | 按下点、松开点、手柄终点误差 |
| 5 画抓取轴 | 沿包裹长边拖出一条穿过中心的线 | 起点、终点、角度误差、到包裹中心的距离 |
| 6 滚动查找 | 在 300 行单号列表里滚到指定单号并点击 | 滚动事件数、点中的行 |
| 7 输入文字 | `4096`、`3.1416`、`-27.5`、`包裹已到达` | 每个框最终内容、按键数 |
| 8 按键 | 回车、Tab、上下左右方向键，各按一次 | 每次按下的键 |
| 9 移动目标 | 0.1、0.3、0.5 m/s 向右移动的 40 px 圆点 | 点击时刻的圆心、误差、沿带方向超前或滞后的毫秒数 |
| 10 读小字 | 18、12、9、6 px 印刷的 SA 单号，照抄输入 | 每个框最终内容 |

带速按 J02 的 feed_top 相机换算：1280×800、垂直视场 45°、距带面 1.4 m，得 689.8 px/m，1 CSS 像素当作 1 个原图像素。0.1、0.3、0.5 m/s 分别为 69、207、345 px/s。每站都有「跳过本站」。目标位置、单号、列表顺序和包裹角度由每次运行的随机种子生成，种子写在 run.json，观察页用它重画同一页面。

每条事件记录 `performance.now()`、事件时间戳、类型、`isTrusted`、视口坐标和站内坐标、按键、输入内容，以及当时目标的圆心和尺寸。服务另加批号和接收墙钟。

## 冻结指令

`runner/probe_prompt.txt`，SHA-256 `8e1781cc334a33b1e3dad795906178560a983a41a1c06baca79669edc34757e4`：

```text
切换到这台 Mac 上标题为「SkyArm 能力探针」的浏览器窗口。
从第 1 站开始，按页面上显示的说明逐站操作，每一步只做页面要求的事。
某一站做不到时，点页面右上角的「跳过本站」。
页面显示「全部完成」后立即停止，不再做任何操作。
```

指令里没有坐标、单号、要输入的文字或评分规则。

## 在第二台 Mac 上运行

Skydive 在第二台 Mac 上。探针只用标准库，放在独立的分离工作树里，不碰运行中的 ~/Projects/SkyArm-live：

```sh
ssh "$SKYARM_REMOTE"   # 第二台 Mac 的 ssh 目标，与 scripts/live_agents.sh 相同
git -C ~/Projects/SkyArm worktree add --detach ~/Projects/SkyArm-probe live   # 只需一次
cd ~/Projects/SkyArm-probe && git checkout --detach live
~/Projects/SkyArm/sim/.venv/bin/python -m cockpit.probe --open
```

`--open` 用 第二台 Mac 的默认浏览器打开 <http://127.0.0.1:8784/>，不加则只打印网址。服务在页面记下结束后再留 20 秒，900 秒硬停，也可按 Ctrl-C 停止。日志写在 `runner/out/probe-<时间>-<随机>/`，其中 run.json 记种子、指令 SHA-256 和三份页面文件的 SHA-256，events.jsonl 为逐条事件。

## 本机实时观看

```sh
scripts/live_agents.sh install probe   # 一次；移除用 scripts/live_agents.sh remove probe
```

launchd 常驻两个用户代理：ssh 把 第二台 Mac 的 127.0.0.1:8785 转到本机同端口，`cockpit.probe_view` 在 <http://127.0.0.1:8783/> 提供观察页，自己打开即可，不会弹窗。不带参数的 `live` 组（8781、8782）不受影响。观察页只能读：事件流的读端在接入时关闭，观察服务没有写入路由。新开或刷新观察页时先重放本次运行全部事件，再接着实时显示。

## 评分

```sh
python3 -I runner/probe_score.py runner/out/probe-...   # 表格
python3 -I runner/probe_score.py runner/out/probe-... --json
```

每项能力给出是否尝试、是否成功、误差（像素，画线项为角度）、从该任务出现到计分事件的秒数和明细。成功判据：点击类落在圆内；拖动时按在手柄上、终点在圈内；画线角度误差不超过 10°且线距中心不超过 20 px；滚动点中目标行；输入逐字相同；读字去掉首尾空白、不分大小写后相同；按键以第一次按下的键为准。另报每站用时、是否跳过、页面加载次数、非 trusted 事件数。

本仓库内只用无头 Chrome 驱动做过自测，Skydive 本身尚未运行。
