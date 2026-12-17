# NERO 双臂平带复看

独立的本机入口，来源始终为 `unverified`。只复看公开观测，页面不会启动浏览器或仿真。没有机械指令出口。**安全停按钮也未接线**，不能依赖本页停止任何设备。

## 本机离线入口

从仓库根目录执行以下命令。服务只监听随机的 IPv4 回环端口，打印本次地址，默认 600 秒后退出。命令不会新建窗口。以下摘要对应一个已归档、可复看的表面点，运行需要本机已有的公开文件。

```sh
nice -n 15 sim/.venv/bin/python -B cockpit/nero_panel.py --arrival --sha256 7622997d0a112626ff46b3c2f328e6dd0f67d82ce0f50d26a2fa3a1826a530f2
```

1. 在本机页面选择“存档点 (647, 406)”，核对顶视 RGB、轴深、测量框、触发时间与光幕。仅存档原点有对应的点选预测，其他点击不吸附到近点。
2. “确认复看”仅确认当前选择。可取消重选。单爪路径、双臂对压、夹取、扫码、放置、隔离、停带和安全停均禁用，后端也拒绝这些动作。
3. 去掉两个参数可看静态定位样本，允许在表面选点查看坐标。静态包没有到件回执和原始时钟，页内帧号仅为本次复看序号。不得作为已停带证据。

`--arrival` 使用 `perception/out/arrival/public` 的 NPZ 和同名 JSON。前者的 SHA-256 必须与触发头一致，后者的原始字节摘要必须唯一匹配 `predictions.jsonl` 的 meta。静态模式在 `perception/out/belt_pose` 只按 NPZ 摘要配对预测。不读取评分、私有轨迹或场景。保留 [公开定位](../perception/BELT_POSE.md) 的原始估计和拒绝，不按标称尺寸修正。图中轴深转为带上高度灰度预览，原始 float32 米制轴深用于反投影。单帧无法排除相贴等高邻件，轮廓吻合不证明身份或可夹持。

## 在线模拟的最短接法

由外部桥接进程在刷新光幕当步同步采集 `feed_top`，不得把模型对象交给面板。复看应在独立工作线程处理，避免用图像编码或等待点击阻塞积分。下列参数均由桥接层传入，面板不导入仿真、感知或评分模块。

```python
packet = exposure(frame)
# 将 packet 交给独立预测端，返回 {"sha256": 包摘要, "pose": 公开估计}
panel.publish(packet, prediction, trigger=frame["shot"], t_sim=frame["t"],
              captured=capture_monotonic, header=header,
              select_ramp=select_ramp, review=review)
```

- 每会话一个 `Panel()`。首次发布后，用 `with gateway(panel) as server` 管理本机服务生命周期。`frame` 仅含 shot、t、camera、rgb、gray、depth、focal。公开 NPZ 只含 RGB、轴深与焦距。触发号和时钟均须递增。重新取像使之前的选择和确认失效。
- `header` 严格包含 sha256、shot、t、geometry_t、receipt。只支持 2 ms 步长且几何时间比步后时钟早 2 ms。静态扫码帧不能替代此回执。在线帧按本机单调时钟从采集起最多 5 秒，超时必须重新采集，禁止给旧帧改时间。
- a01 仅传 `select=select`，回执仅含 status 和两行 161 列 distances。a02 仅传 `select_ramp=select_ramp` 及可选单爪 `review`，回执为同一步五字段 status、speed、target、center、velocity 加两行 231 列 distances。要求 stopped、下一步速度为零、绝对估速不超过 0.01 m/s、目标为 0 或 0.30 m、中心偏差不超过 20 mm。两种选择器不得混用，原始光幕不裁剪。
- [点选器](../perception/ARRIVAL.md) 收到 RGB、深度、焦距、原图整数列行和光幕回执。仅在本次点击、光幕和几何复核通过后调用 `review(rgb, depth, focal, receipt, click=point)`，核对同点和同一定位。单爪视觉拒绝单列，复看确认不会覆盖拒绝。后续真正启用技能还需要独立的全路径间隙、停机、持重与掉件联锁，以及真实执行回执。

## 回执与检查

`GET /state` 每半秒刷新。两秒无心跳作废原选择，重连须重选。图像按帧请求 `/<frame>/rgb` 与 `/<frame>/depth`。同源 `POST /review` 仅接受 session、frame、随机 id、最新 ack、action、point。动作只有 select、clear 和 confirm。重复 id、旧确认、旧帧和跨会话请求均拒绝。未得到回执不能推定完成。

`Panel.events` 仅为会话内存中的复看命令侧记录。保留单调时间、序号、动作号、帧、请求与返回版本、结果、原因及命令摘要。选点目标以原图列行分别量化至 0–1023，确认和取消分别为 1、2。独立核验仍需外部注册、窗口承诺、点击流及独立会话动作记录，不从命令补造点击，不写入成绩。

```sh
nice -n 15 sim/.venv/bin/python -B -m unittest cockpit.test_nero_panel
nice -n 15 node cockpit/test_nero.mjs
```

测试只用合成数组、本机短时 HTTP 和模拟 DOM。另在本机读取七份已有到件公开包，八个存档表面点中两个可确认复看。使用实际选择器和单爪视觉函数对合成单件与邻件核对，后者返回 `non_unique`。未测真实窗口、实时制动与抓放。
