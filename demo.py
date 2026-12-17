import argparse
import json
from pathlib import Path

from station import CASES, run
from vision import LocalModel, baseline

if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--model")
    parser.add_argument("--port", type=int, default=8000)
    options = parser.parse_args()
    policy = LocalModel(options.port, options.model) if options.model else baseline
    data = {name: run(p, policy) for name, p in CASES.items()}
    folder = Path("out") / ("model" if options.model else "baseline")
    folder.mkdir(parents=True, exist_ok=True)
    payload = json.dumps(data, ensure_ascii=False)
    (folder / "trace.json").write_text(payload)
    template = Path(__file__).with_name("player.html").read_text()
    mode = "本机模型接口" if options.model else "离线规则 · 未调用大模型"
    (folder / "index.html").write_text(
        template.replace("@MODE@", mode).replace("@DATA@", payload)
    )
    for name, r in data.items():
        print(name, r["result"], r["reason"], len(r["steps"]))
    print((folder / "index.html").resolve())
