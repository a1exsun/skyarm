# SkyArm 本机视觉模型闭环实测

双击 [results/index.html](results/index.html) 或在项目根目录运行 `open results/index.html`。这是单文件中文回放，包含本次模型的动作、延迟、三视图与扫码结果。无需模型或网络。选择「底标遮挡」查看抬件、换抓、翻面及入位。原有 demo.py 和 out/baseline 保持独立。

## 结果

Apple M4 Max，Python 3.12.11，MLX 0.32.5，mlx-vlm 0.8.5。本机加载 mlx-community/Qwen2.5-VL-3B-Instruct-4bit，固定版本 46d4cf06a06ffc1a766c214174f9cbed2f45bcab。权重 SHA-256 随 [完整记录](results/metrics.json) 保存并在加载前校验。每轮每件一次，无重试、无规则回退。13 件使用同一套固定合成场景，提示在这些场景上调整过，不能视为独立泛化测试。

|策略|闭环通过 / 失败|合法动作|单次决策中位数|每件中位数|每件最大值|
|---|---:|---:|---:|---:|---:|
|[首轮模型](results/initial.json)|5 / 8|23/31|503.37 ms|1509.18 ms|3319.38 ms|
|[调整后模型](results/metrics.json)|13 / 0|32/32|495.51 ms|1446.08 ms|1947.77 ms|
|同轮白色面积基线|13 / 0|32/32|0.27 ms|16.09 ms|27.50 ms|

- 首轮 8 件在只允许 lift 时输出非法动作，全部隔离。次轮仅将单选提示改成明确要求原样输出唯一允许动作，仍逐步调用模型并严格校验。5 件正常出库、8 件按预期原因隔离。每件时间从开始生成画面到放置并记录完成，含推理和 PNG 编码，另计模型初始化 2884 ms。无专门预热，缓存和并行负载会影响时间。
- 每次推理只传当前顶、侧、底三张 PIL 图和合法动作列表，无场景名、路由、预期答案或历史。temperature 为 0，最多生成 12 个 token。13 次首步可自由选择顶或侧，19 次只有一个动作。托具遮挡、是否要翻面、互锁、ZXing 解码和路由由工位控制。即便首步选错也会复核另一面，因此闭环通过率不能单独衡量视觉能力。
- [额外图像对照](results/probe.json) 用四个新单号，每组保持提示、码图和底视不变，只交换顶侧图。两种策略各 8/8 选中有面单的视角。此项只测首步，未合并进闭环计数。当前模板上模型没有展示准确率优势。
- 验收要求去向及原因同时相符，所有决策合法。模型超时即使碰巧匹配超时场景也判失败。7 项回归测试通过，基线轨迹 SHA-256 与原版一致，断网 Chrome 核验 13 个场景全部 85 步的三图与末帧去向。没有接入真机或真实面单。

## 复现

本工作区已备好环境和权重，直接执行最后一组命令。全新 Apple Silicon 环境先安装依赖并下载约 3.1 GB 公开模型，下载不需要密钥。

```sh
uv venv --python 3.12
uv pip install -r requirements-mlx.txt
mkdir -p out/qwen
for f in model.safetensors added_tokens.json chat_template.json config.json merges.txt model.safetensors.index.json preprocessor_config.json special_tokens_map.json tokenizer.json tokenizer_config.json vocab.json; do
  curl -fsSL --retry 2 "https://huggingface.co/mlx-community/Qwen2.5-VL-3B-Instruct-4bit/resolve/46d4cf06a06ffc1a766c214174f9cbed2f45bcab/$f" -o "out/qwen/$f" || break
done
```

下列命令可离线运行，输出到 out，不会改动 results 中的实测记录。

```sh
.venv/bin/python -m unittest -v
.venv/bin/python benchmark.py --initial
.venv/bin/python benchmark.py
.venv/bin/python probe.py
open out/benchmark/index.html
```
