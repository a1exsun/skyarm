# NERO 本机单例开发工位

仅在获得独占时段、已有 a02 登记和厂家模型资产的项目根目录执行。下轮预定先跑一次 `cube`，不自动重试。首例已保留，请勿重复执行来替换失败。

```sh
nice -n 19 env OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 VECLIB_MAXIMUM_THREADS=1 MKL_NUM_THREADS=1 sim/.venv/bin/python -B -m runner.nero_station --case cube
```

无窗口合成检查可单独执行。

```sh
nice -n 19 env OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 VECLIB_MAXIMUM_THREADS=1 sim/.venv/bin/python -B -m unittest -v runner.test_nero_station
```

入口校验 a02 计划、场景 XML 和原厂清单。可选场景为 `cube offset edge pair large`，仅覆盖登记子集，未验证软袋和全部随机来料。每次新建 `runner/out/nero-时间戳`，增量预算 300 MiB。退出码非零时保留现场，不重置光幕或再次发起抓取。

## 控制与证据

工位独占物理，整面带运动进料，每 5 步采集 231 列光幕。停止触发时几何步 k 与积分后触发步 k+1 相差 2 ms。独立脚本只接收本机环回端口，经页面同源接口取公开图、状态和回执，按深度预览定位。点选经 select_ramp 和单爪 review，确认仅表达意向。动作排队后须新拍同点复核、连续静止、求解成功且心跳有效才可开始。脚本身份未证实，未接入人工、Skydive 或评分。进程分离不提供同账户文件隔离。

- `client.jsonl` 记录所见图摘要、点击、命令和回执。按动作 ID 关联受理与终态。
- `shotN.json`、`shotN.npz`、`shotN-*.png` 保留触发、实际图及公开预览。光幕原值在 `trace.npz`，回执在 `receipts.json`。
- `intent.json`、`scene.xml`、`trace.npz`、`report.json` 仅供工位侧核查。轨迹按步保存实际控制、带速、步前状态、力和有序接触，另录积分后终态。回执送达仅说明协议完成。

## 首例失败记录

入口版本 `da81fbe`，原包 `runner/out/nero-1797501394473930000` 共 45,798,186 字节。报告 SHA-256 为 `2a767c2df7490145691c32bfe13c2b96f4a9e15cc6f462b120e065265b616ad4`。依赖当时仍在修改，未冻结。离屏深度精度受 ARB_clip_control 不可用限制。

| 事件 | 相对点击墙钟 | 仿真记录 |
|---|---:|---|
| 制动、带速归零 | 未记录 | 步 780、1030 |
| 首拍 | −243.448 ms | 步 1405/1406，2.812 s |
| 点击 [639,406] | 0 ms | 点击瞬间步号未知 |
| 选择回执、确认回执 | 22.262、23.422 ms | 无运动 |
| pick_place 发送、受理 | 23.931、24.171 ms | 出队步 1441 |
| 复拍 | 26.571 ms | 步 1445/1446，2.892 s |
| 左臂首次施控 | 未记录 | 步 1446 |
| 末拍 | 3026.128 ms | 步 16695/16696，33.392 s |
| failed/review_rejected | 3151.240 ms | 原光幕锁存 lost |

动作 ID 为 `1cecd7eb8035c32f454d46c0334ae87f`，点击基准为单调时钟 463227015739166 ns。首版缺受理瞬间仿真时间、实际首末控墙钟、逐步滞后、心跳序列及独立 final_ctrl。轨迹结束后未通过复核，不据此判定物理成功或实时性能。

## 次版边界

`9adc2c2` 以单调时钟按 2 ms 调度，等候指令也推进，每 5 步检查队列。没有暂停和跳步。排队超过 2 秒拒绝，等待命令限 10 秒，新拍超过 5 秒不得起动，运动中失联 2 秒停止。瞬时滞后超过 500 ms 或持续 250 ms 超过 250 ms 预算触发 clock_lag。同步拍摄、编码与规划计入滞后。

新增 sources.npz 保存清单内源码，导入前后及结束核对，变动不可认证。新增 wall_ns、首末控时间、末步结束时间、心跳和独立 final_ctrl。仅通过八项合成测试，尚未动态验证。

后续 p02 约定在首个 rest 采样后显式请求 ReturnWatch，末拍几何步须等于请求步加五倍后续采样数，绑定会话、原动作、同点与触发号。保留原 lost，仅允许复看，不授权再抓、走带或宣称物理通过。本版仍使用 p01。
