"""Receive one precommitted private model from a trusted, dedicated binary reader."""

import hashlib

import mujoco as m

VERSION = "4.1.0"
PREFIX = b"J02MJB01" + VERSION.encode("ascii")
HEADER = len(PREFIX) + 8
MAX_XML = 1 << 20
MAX_MODEL = 192 << 20


def check(valid):
    if not valid:
        raise ValueError("invalid private model delivery")


def unpack(stream, pin):
    """Bound the full read independently of the size words. Require a clean EOF."""
    check(type(pin) is str and len(pin) == 64 and all(c in "0123456789abcdef" for c in pin))
    limit = HEADER + MAX_XML + MAX_MODEL
    raw = bytearray()
    while True:
        count = min(65536, limit + 1 - len(raw))
        chunk = stream.read(count)
        check(type(chunk) is bytes and len(chunk) <= count)
        if not chunk:
            break
        raw.extend(chunk)
        check(len(raw) <= limit)
    check(hashlib.sha256(raw).hexdigest() == pin)
    check(len(raw) >= HEADER and raw.startswith(PREFIX))
    xml = int.from_bytes(raw[HEADER - 8 : HEADER - 4], "big")
    size = int.from_bytes(raw[HEADER - 4 : HEADER], "big")
    check(0 < xml <= MAX_XML and 0 < size <= MAX_MODEL and len(raw) == HEADER + xml + size)
    initial = raw[HEADER : HEADER + xml].decode("utf-8")
    check("\0" not in initial)
    return initial, bytes(memoryview(raw)[HEADER + xml :])


def receive(stream, pin):
    """The authenticated sender must only serialize self-contained models from the frozen builder."""
    check(m.__version__ == VERSION and m.mj_versionString() == VERSION)
    initial, blob = unpack(stream, pin)
    model = m.MjModel.from_binary_path("single.mjb", assets={"single.mjb": blob})
    return initial, model
