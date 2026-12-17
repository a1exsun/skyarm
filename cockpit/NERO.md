# NERO 双臂平带操作台

页面只连接本机回环服务，不启动浏览器或仿真。离线入口只供复看，来源为 `unverified`，所有技能与停止按钮均禁用。独立工位进程可另建在线会话，脚本来源为 `script`，操作者身份仍未核实。**仿真安全停只针对本次仿真，不能停止实际设备。**

## 本机离线入口

从仓库根目录执行以下命令。服务只监听随机的 IPv4 回环端口，打印本次地址，默认 600 秒后退出。命令不会新建窗口。以下摘要对应一个已归档、可复看的表面点，运行需要本机已有的公开文件。

```sh
nice -n 15 sim/.venv/bin/python -B cockpit/nero_panel.py --arrival --sha256 7622997d0a112626ff46b3c2f328e6dd0f67d82ce0f50d26a2fa3a1826a530f2
```

1. 在本机页面选择“存档点 (647, 406)”，核对顶视 RGB、轴深、测量框、触发时间与光幕。仅存档原点有对应的点选预测，其他点击不吸附到近点。
2. “确认复看”仅确认当前选择。可取消重选。单爪路径、双臂对压、夹取、扫码、放置、隔离、停带和安全停均禁用，后端也拒绝这些动作。
3. 去掉两个参数可看静态定位样本，允许在表面选点查看坐标。静态包没有到件回执和原始时钟，页内帧号仅为本次复看序号。不得作为已停带证据。

`--arrival` 使用 `perception/out/arrival/public` 的 NPZ 和同名 JSON。前者的 SHA-256 必须与触发头一致，后者的原始字节摘要必须唯一匹配 `predictions.jsonl` 的 meta。静态模式在 `perception/out/belt_pose` 只按 NPZ 摘要配对预测。不读取评分、私有轨迹或场景。保留 [公开定位](../perception/BELT_POSE.md) 的原始估计和拒绝，不按标称尺寸修正。图中轴深转为带上高度灰度预览，原始 float32 米制轴深用于反投影。单帧无法排除相贴等高邻件，轮廓吻合不证明身份或可夹持。

## 公开观测接法

由外部桥接进程在刷新光幕当步同步采集 `feed_top`，不得把模型对象交给面板。复看应在独立工作线程处理，避免用图像编码或等待点击阻塞积分。下列参数均由桥接层传入，面板不导入仿真、感知或评分模块。

```python
packet = exposure(frame)
# 将 packet 交给独立预测端，返回 {"sha256": 包摘要, "pose": 公开估计}
panel.publish(
    packet,
    prediction,
    trigger=frame["shot"],
    t_sim=frame["t"],
    captured=capture_monotonic,
    header=header,
    select_ramp=select_ramp,
    review=review,
)
```

- 每会话一个 `Panel()`。首次发布后，用 `with gateway(panel) as server` 管理本机服务生命周期。`frame` 仅含 shot、t、camera、rgb、gray、depth、focal。公开 NPZ 只含 RGB、轴深与焦距。触发号和时钟均须递增。重新取像使之前的选择和确认失效。
- `header` 严格包含 sha256、shot、t、geometry_t、receipt。只支持 2 ms 步长且几何时间比步后时钟早 2 ms。静态扫码帧不能替代此回执。在线帧按本机单调时钟从采集起最多 5 秒，超时必须重新采集，禁止给旧帧改时间。
- a01 仅传 `select=select`，回执仅含 status 和两行 161 列 distances。a02 仅传 `select_ramp=select_ramp` 及可选单爪 `review`，回执为同一步五字段 status、speed、target、center、velocity 加两行 231 列 distances。要求 stopped、下一步速度为零、绝对估速不超过 0.01 m/s、目标为 0 或 0.30 m、中心偏差不超过 20 mm。两种选择器不得混用，原始光幕不裁剪。
- [点选器](../perception/ARRIVAL.md) 收到 RGB、深度、焦距、原图整数列行和光幕回执。仅在本次点击、光幕和几何复核通过后调用 `review(rgb, depth, focal, receipt, click=point)`，核对同点和同一定位。单爪视觉拒绝单列，复看确认不会覆盖拒绝。后续真正启用技能还需要独立的全路径间隙、停机、持重与掉件联锁，以及真实执行回执。

## 离线回执与检查

`GET /state` 每半秒刷新。两秒无心跳作废原选择，重连须重选。图像按帧请求 `/<frame>/rgb` 与 `/<frame>/depth`。默认返回 PNG。专页以 `Accept: application/octet-stream` 请求同帧预览，按行读取 1280×800 RGB8 和灰度8，分别为 3072000 与 1024000 字节。两图须同时通过会话、路径、`X-Nero-Preview` 帧与尺寸、类型、禁缓存及字节数检查。任一失败即清空双画布并禁用选点，显示固定阶段码。预览不参与定位。

同源 `POST /review` 仅接受 session、frame、随机 id、最新 ack、action、point。动作只有 select、clear 和 confirm。重复 id、旧确认、旧帧和跨会话请求均拒绝。未得到回执不能推定完成。

`Panel.events` 仅为会话内存中的复看命令侧记录。保留单调时间、序号、动作号、帧、请求与返回版本、结果、原因及命令摘要。选点目标以原图列行分别量化至 0–1023，确认和取消分别为 1、2。独立核验仍需外部注册、窗口承诺、点击流及独立会话动作记录，不从命令补造点击，不写入成绩。

```sh
nice -n 15 sim/.venv/bin/python -B -m unittest cockpit.test_nero_panel
nice -n 15 node cockpit/test_nero.mjs
```

测试只用合成数组、本机短时 HTTP 和模拟 DOM。另在本机读取七份已有到件公开包，八个存档表面点中两个可确认复看。使用实际选择器和单爪视觉函数对合成单件与邻件核对，后者返回 `non_unique`。未测真实窗口、实时制动与抓放。

## 独立仿真工位

[工位进程](../runner/nero_station.py) 在自己的进程中创建 `LivePanel(source="script", submit=box.submit)`，首次按上述接口发布 231 列同步观测，传入 `select_ramp` 与 `review`。复用相同的回环网关、会话头、CSP 和路由。只有该实例发布 `state.live`。运行脚本客户端时不要同时打开操作页面，任何读取状态的客户端都会续心跳。当前 runner 只监督一次请求，尚未验证连续人工操作。单爪原位抓放以外的路径、分拣投放、扫码、隔离和手动控制进料均未启用。

- 按可见图点选 `select`，在确认轮廓后发送 `confirm`。只有单爪复核一致才显示可用的 `pick_place`，必须原样携带当次整数像素。重新取像用 `refresh`。每次沿用上一节六键协议，除选点和抓放外 point 均为 null。来源、帧、版本和动作号不得从前一会话借用。普通请求只留一个在途名额，回调须非阻塞入队，`queued` 仅代表受理。
- 旧帧的年龄保持原值。在线允许长时间看图后在原帧表达意图，停带连续性由工位逐次光幕采样核实。工位出队后重新取像，调用 `recheck(id, continuous=连续未失去跟踪, **新观测)`。只对原点重新执行视觉估计、光幕比对和单爪检查。要求帧号、采集时间和仿真时钟递增，目标一致，光幕命中列不变。开发筛查暂取中心、尺寸、点位和距离变化各不超过 1 mm，轴角变化不超过 0.5°，点位周围最多 25×25 像素的 RGB 平均绝对变化不超过 5 灰阶。这些阈值未经真实工况标定。光学不可区分的替换件仍须依赖连续光幕与外部身份联锁，证据不足传 False。
- `reviewed(id)` 返回新帧的原始单爪复核结果。工位解完整路径后，首次运动前及每步都必须检查 `allowed(id)`。从新帧采集至首次执行不得超过 5 秒。心跳间隔达到 2 秒即取消确认，在途动作失联会锁停。独立的 `estop` 使用同会话全新命令号，可越过陈旧帧和版本，抢占普通请求。被抢占的复核即使迟到也不能恢复授权。
- p01 末帧由 `postcheck(id, **新观测)` 保留。失去光幕或视觉复核失败，工位应回传 `finish(id, "failed", "review_rejected")`。仅接受同一在途动作的终态。只有实际完成且复核通过才允许工位发回 `done/completed`，不据此认定持重合格或核实操作者。运动前重新取像后必须重选。开始运动后只保留安全停，下一次操作须另建会话。

### 单次交互会话

[交互工位](../runner/nero_interactive.py) 只接受本次根页面。不要刷新页面、复制地址另开页面或同时接入脚本。页面每 500 ms 轮询 `/state`，心跳计数仅表示收到了通过校验的状态响应。积分步数 `step` 来自工位，每步 2 ms，连续两次相同会标明步数未变。主图的帧号和时间是取像记录，不能当作当前积分进度。页面仅在本次会话内存中保存显示状态，来源始终为 `unverified`。

1. 进料期间 `waiting=true` 且帧号为 0。页面不请求图片，不能选点或提交命令。未等到首帧便终止时仍显示原因。
2. 首帧到达后，等待同一帧彩色和轴深预览都通过校验，且工位开放选点。点击所见表面，核对点位、轮廓和光幕后确认复看。页面不预选或吸附物件。只有工位明确开放抓放才可请求，交互入口默认关闭手动重新取像。
3. 请求后工位按原点自动复拍、复核路径并执行，任何拒绝以回执为准。放回后的复拍按下节处理。仿真安全停在工位允许时可抢占普通请求。失联清空画面，距离上次有效状态达到 2 秒时禁止普通操作。
4. `terminal` 非空后所有操作锁定，保留工位原文和最近回执，继续轮询到服务退出。画面缺失或断连时只供核对已收到的结果。超时、失联和安全停不会转换成完成，`reviewed` 只表示放回后可复看。

### 页面请求与诊断

工位实现 `mapped_command` 时，网关在本次根页设置 `nero-mapping=1`。旧快照、离线面板和普通脚本沿用六键请求。映射版只在本页已有控件实际提交 `POST /review` 时附带一个 `click` 字段，整包上限 1024 字节。网关先核对回环来源和会话，再分离诊断与原命令。页面不监听键盘、其他窗口或全局输入，不生成原生边缘记录，不持久化点击。

- `seq` 从 1 按提交顺序递增。用同一请求的 `session`、`id`、`frame`、`ack` 和原始 `point` 关联工位的接收尝试、即时回执和异步终态。拒绝时仍核对原命令，禁止用返回的点覆盖请求。响应丢失时，页面不能据本地点击推断已送达。
- `target` 取 rgb、depth、confirm、clear、refresh、pick 或 stop。前两项对应 select，pick 对应 pick_place，stop 对应 estop。按钮坐标只说明点中了哪个控件，抓放仍使用先前确认的原图点。`visible_frame` 是当时已绘制的帧号，双图不可用时为 0。无可核对的指针事件时传 null，诊断缺失不阻断安全停。
- `client` 为 CSS 视口左上原点的 x、y，向右、向下递增。`rect` 为点击当时元素的 left、top、width、height，左上含、右下不含。两者已处于同一视口坐标系，无需再加 `scroll` 或乘 `dpr`。两图均按 `floor((x-left)*1280/width)`、`floor((y-top)*800/height)` 还原原图整数列行，不裁边、不吸附。
- `viewport` 记录布局视口宽高，`visual` 记录可见视口偏移、宽高与比例，`scroll` 记录页面滚动量，`dpr` 记录设备像素比。仅零偏移、比例 1、两视口等大、点位在视口和元素内且同帧同目标时允许几何匹配。`at_ms` 是本页事件时间戳，不能直接与原生纳秒时钟相减。独立核验另需事先绑定页面会话与原生注册，并逐项核对原生边缘、接收时钟与顺序。映射不授权动作、不改变评分或 `unverified` 等级。

原有 `GET /state` 附带最多 512 字符的 `X-Nero-Poll`。本轮 seq、planned_ms、start_ms、visible 表示实际轮询序号、计划时间、发起时间与页面是否可见。周期计划取上次定时回调后 500 ms，提前触发时取当下，初次和操作后立即请求。previous 携带上次序号、状态解析完成 returned_ms、页面更新完成 drawn_ms、结束 end_ms 与阶段 stage。均为页面相对毫秒，未取得的时间为 null。页面更新不证明屏幕已呈现。首次 previous 为空，断连后末次记录可能无法送达。无额外请求或补心跳，服务端计时与 2 秒联锁独立。主图时间仅在显示时保留三位小数。

### p02 只读复拍

工位在运动前建立 ReturnWatch，逐次记录光幕。首次 rest 样本后显式调用 `request_return(id, step)`，仅返回 True 时调用 `watch.request()`。再收至少 16 个连续样本，每样本跨 5 个 2 ms 几何步。新触发与末次采样同刻，工位用首末视觉结果检查中心与尺寸，调用 `watch.review`，随后传 `postcheck(id, watch=报告, **新观测)`。报告只含 session、step、shot、samples、status、reason、lost_at、returned_at、opened。session 为本次面板会话，step 为末帧几何步，samples 仅计请求后的样本。

面板保留原光幕回执。仅原门禁 lost、报告 review、时序一致、原点击复核仅报 arrival_unconfirmed、中心变化不超过 10 mm 且三边各变化不超过 3 mm 时允许工位回传 `finish(id, "done", "reviewed")`。unstable、jump、证据缺失或冲突均需人工复核，回传 failed/review_rejected。动作结束、只读复看、再次授权、物理判定与实操来源分别展示。复拍和历史确认均不能授权再抓或走带，物理结果待独立判定，实操来源未证实。

无窗口联合测试使用以下两条命令。

```sh
nice -n 15 sim/.venv/bin/python -B -m unittest cockpit.test_nero_panel cockpit.test_nero_live runner.test_nero_station
nice -n 15 node cockpit/test_nero.mjs
```

本轮只验证合成观测、回环 HTTP 与模拟 DOM，未启动真实窗口、工位仿真或机械执行。
