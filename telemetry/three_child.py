"""Static receiver: return three binary commitments only and terminate."""

import hashlib
import os
import sys
from pathlib import Path


def main():
    proof = int(sys.argv[1])
    with os.fdopen(proof, "rb") as stream:
        pin = stream.read(33)
    if len(pin) != 32 or not sys.flags.isolated or not sys.flags.dont_write_bytecode:
        raise ValueError("bootstrap")
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    from runner import j02_bound, j02_receive

    initial, model = j02_receive.receive(sys.stdin.buffer, pin.hex())
    planner = j02_bound.plant.planner
    home = planner.home(planner.press.Arm())
    stamp = bytes.fromhex(j02_bound.assembly(initial, model, home))
    tex = model.tex("feed_000_paper_0").id
    if model.ntex != 1 or (model.tex_width[tex], model.tex_height[tex], model.tex_nchannel[tex]) != (512, 512, 3):
        raise ValueError("texture")
    start = model.tex_adr[tex]
    pixels = model.tex_data[start : start + 512 * 512 * 3]
    result = stamp + hashlib.sha256(home.tobytes()).digest() + hashlib.sha256(pixels.tobytes()).digest()
    sys.stdout.buffer.write(result)


if __name__ == "__main__":
    main()
