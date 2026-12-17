"""Local second custodian. Accept only opaque commitments, never plant handles or trial data."""

import fcntl
import hashlib
import json
import os
import stat
import threading
import time
from pathlib import Path

OUT = Path(__file__).resolve().parent / "out"
DIRECTORY = os.O_RDONLY | os.O_DIRECTORY | os.O_NOFOLLOW
READ = os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK
CREATE = os.O_WRONLY | os.O_CREAT | os.O_EXCL | os.O_NOFOLLOW
NEXT = {
    None: ("freeze",),
    "freeze": ("draw",),
    "draw": ("begin", "close"),
    "begin": ("release", "close"),
    "release": ("archive", "close"),
    "archive": ("proof", "close"),
    "proof": ("record", "close"),
    "record": ("begin", "close"),
    "close": (),
}


def require(ok, reason):
    if not ok:
        raise ValueError(reason)


def token(s, length=64):
    return type(s) is str and len(s) == length and all(c in "0123456789abcdef" for c in s)


def canonical(value):
    return json.dumps(value, sort_keys=True, separators=(",", ":"), allow_nan=False).encode()


def digest(value):
    return hashlib.sha256(canonical(value)).hexdigest()


def private(info, directory):
    require(info.st_uid == os.getuid(), "owner")
    if directory:
        require(stat.S_ISDIR(info.st_mode) and stat.S_IMODE(info.st_mode) == 0o700, "private directory")
    else:
        require(
            stat.S_ISREG(info.st_mode) and info.st_nlink == 1 and stat.S_IMODE(info.st_mode) == 0o600, "private file"
        )


def read_one(fd, name):
    with os.fdopen(os.open(name, READ, dir_fd=fd), "rb") as stream:
        private(os.fstat(stream.fileno()), False)
        data = stream.read(1025)
    require(0 < len(data) <= 1024, "receipt size")
    row = json.loads(data)
    require(canonical(row) == data, "receipt encoding")
    return row


def persist(fd, name, row):
    with os.fdopen(os.open(name, CREATE, 0o600, dir_fd=fd), "wb") as stream:
        private(os.fstat(stream.fileno()), False)
        data = canonical(row)
        require(stream.write(data) == len(data), "short write")
        stream.flush()
        os.fsync(stream.fileno())
    os.fsync(fd)


def request(commit, rows, phase, pin):
    prior = rows[-1] if rows else None
    require(type(phase) is str and phase in NEXT[prior["phase"] if prior else None], "phase order")
    require(token(pin) and all(row["pin"] != pin for row in rows), "duplicate or invalid pin")
    return dict(
        commit=commit,
        index=len(rows),
        phase=phase,
        pin=pin,
        previous=prior["pin"] if prior else None,
        prefix=digest(prior),
    )


def inspect(fd, commit, first):
    names = sorted(os.listdir(fd))
    require(len(names) % 2 == 0, "interrupted receipt")
    rows = []
    for i in range(0, len(names), 2):
        stem = f"{i // 2:08d}"
        require(names[i : i + 2] == [stem + ".pin", stem + ".time"], "receipt gap")
        item = read_one(fd, names[i])
        require(
            isinstance(item, dict)
            and canonical(item) == canonical(request(commit, rows, item.get("phase"), item.get("pin"))),
            "receipt fork",
        )
        require(i or item["pin"] == first, "wrong reservation")
        ack = read_one(fd, names[i + 1])
        require(
            isinstance(ack, dict)
            and set(ack) == {"ns", "request"}
            and ack["request"] == digest(item)
            and type(ack["ns"]) is int
            and ack["ns"] > (rows[-1]["ns"] if rows else 0),
            "bad acknowledgment",
        )
        rows.append(item | dict(ns=ack["ns"]))
    return rows


def checkpoint(rows):
    require(rows, "empty reservation")
    return digest(["three-witness-v1", len(rows), rows[-1]])


def verify_log(commit, private_log, anchor):
    """Run only on the original custodian side, outside the witness."""
    rows = []
    for phase, payload, pin, ns in private_log:
        item = request(commit, rows, phase, pin)
        require(
            pin == digest(["nero-three-custody-v1", commit, item["previous"], phase, payload]), "private commitment"
        )
        require(type(ns) is int and ns > (rows[-1]["ns"] if rows else 0), "private time")
        rows.append(item | dict(ns=ns))
    require(checkpoint(rows) == anchor, "private receipt mismatch")


def recovery_checkpoint(commit, private_log, anchor, journal_pin):
    """Compare both independently retained checkpoints before asking Journal to close."""
    verify_log(commit, private_log, anchor)
    require(token(journal_pin), "journal checkpoint")
    expected = None
    for phase, payload, _, _ in private_log:
        if phase in ("draw", "begin", "record", "close"):
            expected = payload[1]
        elif phase == "release":
            require(expected == payload[0], "release checkpoint")
    require(expected == journal_pin, "journal prefix")
    return expected


def private_root(root):
    require(root != OUT and ".." not in root.relative_to(OUT).parts, "root")
    fd = os.open(OUT, DIRECTORY)
    try:
        for component in root.relative_to(OUT).parts:
            child = os.open(component, DIRECTORY, dir_fd=fd)
            os.close(fd)
            fd = child
        private(os.fstat(fd), True)
        return fd
    except BaseException:
        os.close(fd)
        raise


class Witness:
    """One non-reentrant lease. A reopened prefix can only be inspected or closed."""

    def __init__(self, root, commit, first, *, anchor=None):
        self.root = Path(root)
        require(
            self.root.is_relative_to(OUT) and self.root != OUT and self.root.resolve(strict=True) == self.root, "root"
        )
        require(token(commit, 40) and token(first) and (anchor is None or token(anchor)), "registration")
        self.commit, self.first, self.anchor = commit, first, anchor
        self.fd = None
        self.used = False
        self.lock = threading.RLock()
        self.pid = os.getpid()

    def __enter__(self):
        with self.lock:
            require(not self.used and os.getpid() == self.pid, "reentry")
            self.used = True
            parent = private_root(self.root)
            try:
                if self.anchor is None:
                    os.mkdir(self.commit, 0o700, dir_fd=parent)
                    os.fsync(parent)
                fd = os.open(self.commit, DIRECTORY, dir_fd=parent)
            finally:
                os.close(parent)
            try:
                self.fd = fd
                fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
                self.rows = self._read()
                if self.anchor is None:
                    require(not self.rows, "occupied")
                else:
                    require(checkpoint(self.rows) == self.anchor, "wrong checkpoint")
                return self
            except BaseException:
                self.__exit__()
                raise

    def __exit__(self, *args):
        with self.lock:
            if self.fd is not None:
                os.close(self.fd)
                self.fd = None

    def _read(self):
        require(self.fd is not None and os.getpid() == self.pid, "inactive witness")
        path = self.root / self.commit
        require(
            path.resolve(strict=True) == path and os.path.samestat(path.stat(), os.fstat(self.fd)), "replaced directory"
        )
        private(self.root.stat(), True)
        private(os.fstat(self.fd), True)
        return inspect(self.fd, self.commit, self.first)

    def checkpoint(self):
        with self.lock:
            require(self._read() == self.rows, "changed prefix")
            return checkpoint(self.rows)

    def append(self, commit, previous, phase, pin):
        with self.lock:
            require(commit == self.commit and (self.anchor is None or phase == "close"), "wrong commit or recovery")
            require(self._read() == self.rows, "changed prefix")
            row = request(commit, self.rows, phase, pin)
            require(previous == row["previous"] and (self.rows or pin == self.first), "stale or unregistered")
            stem = f"{len(self.rows):08d}"
            persist(self.fd, stem + ".pin", row)
            ns = time.monotonic_ns()
            require(not self.rows or ns > self.rows[-1]["ns"], "clock reset")
            persist(self.fd, stem + ".time", dict(request=digest(row), ns=ns))
            expected = self.rows + [row | dict(ns=ns)]
            require(self._read() == expected, "write verification")
            self.rows = expected
            return ns
