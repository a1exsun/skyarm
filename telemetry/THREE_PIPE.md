# 单件 MJB 静态管道复核

**拒绝放行。** 发送与静态子进程 44ca5ab，接收器 91ea784，静态门禁 9888dd3。
公开固定件为 nero_printed_trial.build(0)，对应原纸 perception/prints/1.png。
仅执行一次低优先级静态管道，另在内存中对照同一构型。没有构造 Pending、开放根页、步进、
触发相机、抽题、创建正式账或处理历史档案。未启动服务。

## 传输边界

父进程 three_pipe.packet 只接受原始 initial 字符串和已受信构造的 MjModel。
包头为 ASCII 的 J02MJB01 与 4.1.0，随后是两个大端四字节无符号数，分别给出
UTF-8 initial 与 MJB 字节长度。两段非空，分别上限 1 MiB、192 MiB。双臂网格含加速结构，
本例实测超过初拟 64 MiB，实测前已与接收方统一上限。使用 mj_sizeModel 先限长，
再用 mj_saveModel 写内存缓冲。没有模型临时文件或 pickle。

发送前再次核对整包 SHA256。父进程先向独立只读端对应的匿名管道写入 32 字节承诺并关写端。
固定 sim/.venv/bin/python 以 -IB 启动固定 three_child.py，全新解释器，仅传摘要读端编号。
close_fds 和 pass_fds 限制继承，标准输入仅收单件，标准输出只返三个 32 字节摘要，标准错误丢弃。
环境只传三个单线程设置，独立会话、60 秒超时。子进程不接收保管账、随机量、签收能力或路径。
同一账号仍可能访问本地文件，这种隔离不能充当系统权限隔离或来源认证。

runner.j02_receive.receive 限总长读至 EOF，先校验独立管道承诺，再校验版本、长度并解码。
MJB 只从内存 assets 加载，initial 不作加载指令。承诺只验证传输一致性，不能使任意外来
MJB 变可信。子进程用工位侧算法重算 home、完整 assembly 和一张 512² RGB 原纸像素摘要。
回包固定顺序为装配、home、原纸，错长度、额外字节或任一差异均拒绝。
本探针仅覆盖公开单纸件，禁止直接用于私有双纸批次。

## 观测与诊断

一次管道运行用时 1.74 秒，系统 time -l 报告最大驻留 1313734656 字节，不能当作父子同时驻留总和。
子进程成功返回 96 字节，父进程在比较装配时拒绝。该次实现遇首差即停，没有留存后两项结果。
定稿将缓冲预置为零并汇总三项差异，只做纯测，没有再次运行管道。

以下数据来自获准的同构型内存诊断。初始 XML 787 字节，MJB 117159745 字节，含头共
117160553 字节。保存前后源模型摘要相同。恢复模型的所有纳入 assembly 的数组逐字节相同，
opt 纳入的选项相同。唯一不同的数值字段为 model.signature，原值 1197685726993074796，
恢复为 0。本机 MuJoCo 4.1.0 头文件 mjmodel.h 将其标作与编译它的 mjSpec 共享的编译签名。
内存往返也能复现差异，不依赖跨进程或管道。不能由此推断任意引擎版本的行为。

| 诊断项 | SHA256 |
| --- | --- |
| 整包 | c35ee583b451c4de119b2a09fd294ba0415486e0df1aa23d02443fd754e073ab |
| 原装配 | 175a6708572ad0aeb6cd8c4b60998d9ecd001203b3da680db379e0d97a36165e |
| 恢复装配 | df17fa7bbe4aab48bfa6d4ff96a855b87d6950a5ac1de15ba3b0a617e6bda7c0 |
| 两侧 home 原字节 | 25cd4979093d1e4c4c7d463a67926bebd753d977c51a3b4a5f3b395ddb820a7d |
| 原纸与恢复纹理 RGB | 4c852a86b4641cb9ebc23fa9e9eb4c83a011cfdde8a8539771ba4678bff3a621 |

保持 [Batch.authorize](THREE_BINDING.md) 的完整装配判据。未修改 signature、重算替代签收、
删字段或尝试运行。后续需找到能保留原始编译签名的受信传输方式并独立核验，当前管道不能授权开场。

纯测入口为 `nice -n 19 sim/.venv/bin/python -B -m unittest discover -s telemetry -p test_three_pipe.py`
及 `nice -n 19 sim/.venv/bin/python -B -m unittest runner.test_j02_receive`，分别五项与三项通过。
覆盖错误版本、先验摘要、短读、截断、越长、重复包、错误编码及装配、home、像素回包篡改。
