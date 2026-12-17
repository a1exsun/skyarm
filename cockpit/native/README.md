# NERO 合成复看专窗

仅适用于 macOS 27 及以上（使用定位拒绝回调）。在本目录串行检查，仅执行 Checks，不运行 Host。

```sh
mkdir -p out
export TMPDIR="$PWD/out"
nice -n 15 xcrun swift-format lint --strict Audit.swift Checks.swift Host.swift
nice -n 15 xcrun swiftc -warnings-as-errors -j 1 -module-cache-path out/cache Audit.swift Host.swift -o out/panel
nice -n 15 xcrun swiftc -warnings-as-errors -j 1 -module-cache-path out/cache Audit.swift Checks.swift -o out/checks
nice -n 15 out/checks
```

受信启动方须先绑定本次合成 nero_panel 的随机回环端口并保持独占。Host 只接受该十进制端口，可选第二参数 `--audit`。页面入口固定为 HTTP 127.0.0.1 根路径，限首次 GET。临时网站数据、精确响应 CSP、导航代理及 WebKit 内容规则共同限制资源。页面沿用本地 fetch 和画布交互。端口及 CSP 不能认证服务进程，不可接收任意来源提供的端口。纯测只检查规则文本的匹配和响应策略，未验证 WebKit 运行时拦截效果。

## 可选诊断

默认不采集。启用时仅从专用标准输入管道读取 ASCII 行，必须在页面就绪前提供首行，以单空格分隔并以 LF 结束。

```text
window session registered_ns expires_ns pinned_sha256 commitment1 ... commitmentN
```

按 [离线协议](../../evaluation/README.md) 由独立登记方预先生成、固定并保管登记及摘要。窗口只验证登记与所给摘要一致，不接收挑战、内层摘要、进程标识或网页令牌。1 至 30 件，首件编号 1。独立登记方在两件之间发一行 `next 2`，依次递增。不得据帧号或预测推断件序。接管发 `takeover`。EOF、未知行、失焦、件序异常或事件脱节停止诊断，不阻止页面操作。管道异步处理，跨界竞态须按独立时间窗核查，不能补录。

正常退出时向专用标准输出写一份 JSON。无有效登记时无输出。registration 绑定整批，edges 按 order 记录左键按下与抬起，clicks 仅提取配对抬起，seq 从 1 连续。时间用 CLOCK_UPTIME_RAW 纳秒，坐标取内容视图左上原点，各轴按 floor(1024 × 局部位置 / 尺寸) 量化，限 0–1023。最多 8192 条边沿。保留整份诊断，停止、缺行、未配对或缺失独立流水不得当成完整记录。仅 clicks 可作为离线比较的窗口输入，不生成命令或会话动作。operator 恒为 unverified，不鉴别操作者，不接评分、授权或正式验收。
