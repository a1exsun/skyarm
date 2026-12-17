"""Swap only the top and side images, keeping prompt and payload fixed."""

import json
from pathlib import Path
from time import perf_counter

from benchmark import elapsed
from qwen_policy import Qwen
from vision import baseline, camera


def probe(policy):
    rows = []
    for number in range(10, 14):
        label = camera((f"SA{number:06d}",))
        blank = camera(())
        for face in ("top", "side"):
            images = {"top": blank, "side": blank, "bottom": camera((), "table")}
            images[face] = label
            start = perf_counter()
            skill = policy(images, ("top", "side"))["skill"]
            rows.append(
                {
                    "pair": number,
                    "label": face,
                    "chosen": skill,
                    "ms": elapsed(start),
                    "pass": skill == face,
                }
            )
    return rows


if __name__ == "__main__":
    data = {"baseline": probe(baseline), "qwen": probe(Qwen("out/qwen"))}
    Path("out/probe.json").write_text(json.dumps(data, indent=2))
    print(data)
