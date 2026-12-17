"""One bounded static transfer to a fresh interpreter. No station launch or trial data."""

import hashlib
import os
import subprocess
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
PYTHON = ROOT / "sim/.venv/bin/python"
CHILD = ROOT / "telemetry/three_child.py"
VERSION = "4.1.0"
XML_LIMIT = 1 << 20
MODEL_LIMIT = 192 << 20
ENV = {name: "1" for name in ("OMP_NUM_THREADS", "VECLIB_MAXIMUM_THREADS", "OPENBLAS_NUM_THREADS")}


def need(ok, why):
    if not ok:
        raise ValueError(why)


def header(xml, size, version, runtime):
    need(version == runtime == VERSION, "engine version")
    need(type(xml) is bytes and 0 < len(xml) <= XML_LIMIT and b"\0" not in xml, "initial length")
    need(type(size) is int and 0 < size <= MODEL_LIMIT, "binary length")
    return b"J02MJB01" + VERSION.encode("ascii") + len(xml).to_bytes(4, "big") + size.to_bytes(4, "big")


def packet(initial, model):
    import mujoco as m

    need(type(initial) is str and len(initial) <= XML_LIMIT and type(model) is m.MjModel, "assembly")
    xml = initial.encode("utf-8")
    size = m.mj_sizeModel(model)
    prefix = header(xml, size, m.__version__, m.mj_versionString())
    buf = np.zeros(size, np.uint8)
    m.mj_saveModel(model, buffer=buf)
    raw = b"".join((prefix, xml, memoryview(buf)))
    return raw, hashlib.sha256(raw).digest()


def compare(reply, stamp, home, paper):
    need(len(reply) == 96, "reply length")
    wrong = []
    for j, (name, want) in enumerate((("assembly", stamp), ("home", home), ("paper", paper))):
        if reply[j * 32 : j * 32 + 32] != want:
            wrong.append(name)
    need(not wrong, "rejected: " + ", ".join(wrong))


def transfer(raw, pin):
    need(
        type(raw) is bytes
        and type(pin) is bytes
        and len(raw) <= 21 + XML_LIMIT + MODEL_LIMIT
        and hashlib.sha256(raw).digest() == pin,
        "transport commitment",
    )
    need(CHILD.resolve() == CHILD and sys.executable == str(PYTHON), "interpreter")
    reader, writer = os.pipe()
    proof, send = os.pipe()
    try:
        need(os.write(send, pin) == 32, "commitment pipe")
        os.close(send)
        send = None
        with subprocess.Popen(
            [str(PYTHON), "-IB", str(CHILD), str(proof)],
            stdin=subprocess.PIPE,
            stdout=writer,
            stderr=subprocess.DEVNULL,
            pass_fds=(proof,),
            close_fds=True,
            env=ENV,
            cwd=ROOT,
            start_new_session=True,
        ) as child:
            os.close(writer)
            writer = None
            try:
                child.communicate(raw, timeout=60)
            except BaseException:
                child.kill()
                child.wait()
                raise
            need(child.returncode == 0, f"receiver exit {child.returncode}")
        os.set_blocking(reader, False)
        reply = os.read(reader, 97)
        need(len(reply) == 96 and not os.read(reader, 1), "receiver framing")
        return reply
    finally:
        for fd in (reader, writer, proof, send):
            if fd is not None:
                os.close(fd)


def public_check():
    sys.path.insert(0, str(ROOT))
    sys.path.insert(0, str(CHILD.parent))
    from perception import nero_print
    from sim import nero_press, nero_printed_trial

    import three_binding

    initial, model = nero_printed_trial.build(0)
    arm = nero_press.Arm()
    home = np.tile(np.r_[arm.pose(np.zeros(7))[3] / arm.gain, 0.0], 2)
    stamp = bytes.fromhex(three_binding.assembly(initial, model, home))
    paper = hashlib.sha256(nero_print.source(1).tobytes()).digest()
    home_pin = hashlib.sha256(home.tobytes()).digest()
    raw, pin = packet(initial, model)
    del model, arm
    reply = transfer(raw, pin)
    compare(reply, stamp, home_pin, paper)
    print(
        len(initial.encode()),
        len(raw) - 21 - len(initial.encode()),
        pin.hex(),
        stamp.hex(),
        home_pin.hex(),
        paper.hex(),
    )


if __name__ == "__main__":
    public_check()
