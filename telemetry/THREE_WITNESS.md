# 三拍的本机第二份签收

实现 a572867，门禁 58911e3。仅使用项目内临时合成数据做过纯测。没有建立正式账、生成题目、
连接服务或运行工位。签收方与工位隔离，信任边界仍是本机同一账号，不能证明人员身份。

## 边界和接线

- 事前确定唯一的签收根目录。限真实的 telemetry/out 子目录，当前用户独占，权限 0700。
  与 [Journal](../evaluation/NERO_CUSTODY.md)、工位快照、试卷及私有日志分开。
  根路径、签收对象、文件描述符与回调不交给工位。不要在已加载保管资料的进程中派生工位副本。
- 首次注册前由独立保管人核定提交和完整来源。原账 register 后、抽样前按
  [Batch](THREE_BINDING.md) 固定首项。用 three_witness.digest 计算
  `first = digest(["nero-three-custody-v1", commit, None, "freeze", [plan, pins, j.checkpoint()]])`。
  只把提交号、首项摘要交给第二保管方。签收目录不得根据请求者指定的路径临时切换。
- 在保管侧 `with Witness(root, commit, first) as w` 内，把 `w.append` 交给 Batch。
  调用形状为 `append(commit, previous, phase, pin) -> ns`，前项是前一个业务摘要，首次为 None。
  签收方只见摘要、阶段、顺序和时间。工位在独占交接通道中只接收绑定本次 session 与装配摘要的
  release_sha256，严格一次，收到后才能开放根页。与工位方已核对该约定。
- 每次转换都须另存 `w.checkpoint()`、原账 `j.checkpoint()`，原保管方另存
  `b.chain.private_log` 的新项。三者均不能靠重开时重新计算代替。原保管方调用
  `verify_log(commit, private_log, witness_anchor)` 重算业务摘要和时间链，任何不符均停止。
  外部签收确认前不得将许可转交工位。没有外部收据自动化，也不向外发信。

## 写入和恢复

提交目录排他创建，全程持有非阻塞排他文件锁，同进程调用串行比较前项。每个序号先独占创建
0600 的 .pin，写入请求和前项完整回执摘要，同步文件与目录后取 monotonic_ns，再独占创建
.time，绑定请求摘要并同步。完整重读通过才返回时间。时间表示摘要已落盘后的采时，
不等于根页开放时刻。目录替换、软链接、硬链接、非普通文件、属主权限不符、错序、重放、
无效时间或断写都拒绝。空占位也不允许重开为新批次。

1. 完整流程用 b.close() 封尾。遇未完成件，原账负责把当前件记 failed、其余记 not_started。
   签收侧仅封存 close 承诺，不改原账、不补发许可、不将签收成功记作送达。
2. 中断后仅用原先另存的精确检查点打开
   `Witness(root, commit, first, anchor=witness_anchor)`。缺失、截短、分叉、未完整落盘或
   只有占位时禁止续写。已 close 的链只能核对。不可改目录重抽或删除残片。
3. 在原保管侧调用 `recovery_checkpoint(commit, private_log, witness_anchor, journal_anchor)`，
   核对私有前缀、时间和原账最近一次已签检查点，再按原协议调用 j.recover。
   只有两边一致且尚未封尾时才可追加 close。用上次 pin 为 previous，以
   `[head, j.checkpoint()]` 为 payload，按 freeze 同一格式替换 previous、阶段及载荷重算 pin。
   独立保存该次回执与最终检查点。若原账已前进但未获签收，或无完整私有日志，保留全部失败材料，
   不自动修复或重新签发。跨重启单调时钟不能直接拼接。
4. 这些锁只防止合作进程并发覆盖。相同账号能替换整个目录、进程或未经独立保存的检查点。
   文件同步也不能保证所有断电故障均恢复。无外部独立锚点时只能作为本机诊断。

纯测命令为 `nice -n 19 sim/.venv/bin/python -B -m unittest discover -s telemetry -p 'test_three*.py'`。
12 项签收测试与原 14 项通过。中断用空目录、删除临时回执尾和完整截断模拟，
并发用同一对象两个调用和独立目录锁冲突验证，未进行断电或多进程压力测试。
