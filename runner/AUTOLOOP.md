# 无人值守 Skydive 测试循环（第二台 Mac）

`runner/autoloop.py` 在 第二台 Mac 上一次启动后自己跑：开一批操作台，用语音给 Skydive 下固定指令，Skydive 停下就说固定的“继续”，一批结束后汇总判分，再开下一批。

## 启动

只在 Orca 在 第二台 Mac 上开的终端里运行，因为 Orca 有辅助功能权限，`runner/skyctl.swift` 要靠它读写 Skydive 自己的菜单。不改任何系统权限。从本机执行：

```sh
orca terminal create --environment "$SKYARM_ORCA_ENV" --worktree path:"$REMOTE_CHECKOUT" --title skyarm-autoloop --keep-open \
  --command 'cd ~/Projects/SkyArm && mkdir -p runner/out/autoloop && sim/.venv/bin/python -m runner.autoloop --items 6 2>&1 | tee -a runner/out/autoloop/console.log'
```

ssh 断开后它照样运行。启动时如果 8790 上已有操作台在跑，它先接管看护，等那一批结束后再开自己的批次。

## 怎么给 Skydive 输入

| 试过的路 | 结果 |
|---|---|
| 合成按键（HID、会话层、注解层、直接投给 Skydive 进程、IOHIDPostEvent） | 全部无效。Skydive 自己在注解会话层装了键盘事件 tap，启动器窗口从不成为键窗口，键盘输入只经它的 tap 进入，合成键被丢掉 |
| Edit ▸ Paste 菜单（辅助功能） | 能把指令原文贴进启动器，但没有回车就提交不了，文末换行只会变成换行 |
| 合成鼠标点击 | 有效（例如能点关闭按钮），但启动器没有发送按钮 |
| Session ▸ Start Voice，然后 `say -v Tingting` 从扬声器播放指令 | 有效，2026-12-19 02:14:58 起第一次无人启动成功，Skydive 随即在操作台上下指令 |

所以输入走语音。指令文件仍是 `runner/skydive_mixed_prompt.txt`（SHA-256 7d6bb0dbd57a239bba6e2c81553ecc509e583be7736df753043cd59d6f755b4c，2026-12-19 起说“静止 60 秒后”，与 runner/desk.py 的 IDLE 一致；2026-12-19 06:10 起 Q 的一句由“读不出、看不清或拿不准的放进 Q”改为“读不出或看不清的放进 Q”。标签印大以后，A/B 码的件（5021、5026）仍被直接推进 Q、没有先凑近看，所以按协调者定下的措辞改动，只删“拿不准”，没有加任何别的指令，SHA-256 当时为 55994def…；06:30 起在腕部相机一句后加了“俯视图下方是带上快递的俯视特写”：指令原先描述了页面上每一路画面，唯独漏了这一路，而它是唯一看得清单号的画面（协调者同意，只是描述输入，不是指令）；最早是 5f338e4d…），但 Skydive 收到的是语音识别后的文字，可能和原文有出入。播放前把音量调到 60 并取消静音，播完恢复原状。夜里 第二台 Mac 会出声。

## 看护规则

- 每批先 `git merge --ff-only live`。如果 `runner/autoloop.py` 自己变了，就用新版本重启自己。操作台每批重新启动，所以 sim 的修复会在下一批生效，不会打断正在跑的一批。
- 每批用新种子（从 5000 起，每批加件数），启动 `runner.desk`，停掉旧的 Skydive 会话，开语音，播放完整指令。
- 有件在带上、操作台没有新指令时：如果相隔 10 秒的两次状态读数都显示 Skydive 的麦克风按钮（它结束了这一轮、在等输入），20 秒没有新指令就说“继续”（原为 45 秒；Skydive 多数轮次只下几条指令就停下等输入，45 秒让每件约一半时间空等）；否则 90 秒没有新指令才说“继续”。连续两次“继续”都没有带来指令，就停掉 Skydive，重新播放完整指令。没有提示，没有其他内容，每次都记日志。
- Skydive 会在用量检查点暂停，显示“Paused · 50% of weekly limit left”和 Continue 按钮。只有显示还剩额度、且没有任何关于 credits 的字样时，才按 Continue，这用的是套餐自带的额度。只要出现任何含 credit 的字样（包括“Using credits”），循环就停掉 Skydive 和操作台并彻底退出，不再等待、不再重启，因为那可能是在用套餐以外的付费额度（2026-12-19 07:28 协调者决定：05:17 出现过一次“Using credits”）。出现其他关于限额或用量的字样时，等 30 分钟，什么都不按，绝不购买额度。只报告额度的提示条（如“Weekly limit · 40% left”，带“Dismiss usage notice”按钮）在剩余额度大于 0、且没有 Paused、reached、credit、purchase、upgrade、buy 字样时不算限额：照常用语音说“继续”，什么都不按（2026-12-19 协调者同意）。剩 0% 时仍等 30 分钟。
- 操作台退出后停掉 Skydive，读每件的 grade.json 和 history.json，写汇总。

## 阶段性简化（2026-12-19）

桌面上的每路相机都朝下看，标签若在底面或侧面就读不到，而判分仍按单号查表。所以快递标签暂时一律贴在顶面（`sim/nero_mixed.py:draw` 默认只用顶面）。标签在面上的位置、大小、偏转、胶带，快递的尺寸、形状、绕竖直轴的朝向，以及空白和未列单号，仍然都随机。这是第一阶段的简化，不是需求：在任意面上找到标签仍是项目目标。`seeded(seed, all_faces=True)` 可以回到六面随机，同一种子的其余字段不变。判分不变。

同号重复不再送 Q（2026-12-19 协调者决定，第一阶段）：页面规则和判分只把空白、读不清、多个不同单号和未列单号送 Q，重复出现的单号仍按表进 A 或 B。这条“本轮此前已出现过的同号”原是我们自己加的（不是需求），第 6 批里它让 6 件中 2 件判错。指令里从没提过它，所以指令不变。

## 判分（2026-12-19 起）

桌面每件封存时把三条道的范围（世界坐标 x0、x1、y0、y1，米）写进 report.json。`evaluation/j02_landing.py` 见到这一项就按快递最终质心所在的道判分，像一条滑槽那样：末 500 步一直有接收道承载、且没有夹爪接触时，质心落在哪条道的范围里就算哪条道；落在两道之间的 1 cm 缝上或道外算没进道。比道宽的快递可以同时压在两块道板上，仍按质心判。没有这一项的旧档案仍按“末 500 步唯一承载的道”判。

## 输出（runner/out/autoloop/）

- `autoloop.log`：事件，包括 launch、batch、start、nudge、restart、stop、update，以及 Skydive 状态文字的变化。
- `batches.jsonl`：每批一行，包括正确件数，其中 A/B 码的件（`ab_items`、`ab_correct`）和按规则该进 Q 的件（`q_items`、`q_correct`）分开计：Q 码的件进了 Q 说明不了 Skydive 读懂了什么。还有错道、没进任何道、没被碰过的件数、指令数、按原因分的拒绝和接触停、每件峰值夹持力、继续和重启次数、档案目录名。
- `summary.json`：滚动总计。`summary.txt` 和终端每批一行。
- `desk-NNNN.log`：每批操作台的输出。

`runner/test_autoloop.py` 用假数据测试空闲判定和汇总。
