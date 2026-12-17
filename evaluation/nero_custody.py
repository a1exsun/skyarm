"""Private local J02 custodian. No sampler, operator or network access."""

import fcntl
import json
import os
import stat
from pathlib import Path

if __package__:
    from . import nero_blind as base
    from . import nero_three as three
else:
    import nero_blind as base
    import nero_three as three


def canonical(value):
    return json.dumps(value, sort_keys=True, separators=(",", ":"), allow_nan=False).encode()


def private(fd, directory):
    info = os.fstat(fd)
    base.check(info.st_uid == os.getuid() and not info.st_mode & 0o077)
    base.check(stat.S_ISDIR(info.st_mode) if directory else stat.S_ISREG(info.st_mode) and info.st_nlink == 1)


def load(fd):
    log = []
    names = sorted(os.listdir(fd))
    for i, name in enumerate(names):
        base.check(name == f"{i:08d}.json")
        with os.fdopen(os.open(name, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK, dir_fd=fd), "rb") as stream:
            private(stream.fileno(), False)
            raw = stream.read(4097)
        base.check(len(raw) <= 4096)
        row = json.loads(raw, object_pairs_hook=three.unique)
        event = row["event"]
        base.check(raw == canonical(dict(index=i, previous=base.digest(log), event=event)))
        log.append(event)
    return log


class Journal:
    """Hold a nonblocking exclusive lease until context exit. Never reopen for dispatch."""

    def __init__(self, root, commit):
        base.check(base.token(commit, 40))
        self.root = Path(root)
        self.commit = commit
        self.fd = None
        self.closing = False
        self.used = False
        self.approved = None

    def __enter__(self):
        base.check(
            not self.used
            and self.fd is None
            and self.root.is_absolute()
            and self.root.resolve(strict=True) == self.root
        )
        self.used = True
        parent = os.open(self.root, os.O_RDONLY | os.O_DIRECTORY | os.O_NOFOLLOW)
        try:
            private(parent, True)
            try:
                os.mkdir(self.commit, 0o700, dir_fd=parent)
            except FileExistsError:
                self.new = False
            else:
                self.new = True
                os.fsync(parent)
            fd = os.open(self.commit, os.O_RDONLY | os.O_DIRECTORY | os.O_NOFOLLOW, dir_fd=parent)
        finally:
            os.close(parent)
        try:
            private(fd, True)
            fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
            self.log = load(fd)
            self.fd = fd
            self.book = three.Ledger(self._append)
            self.book.entries[self.commit] = self.log.copy()
            if self.new:
                base.check(not self.log)
                self.book.entries.clear()
            return self
        except BaseException:
            os.close(fd)
            self.fd = None
            raise

    def __exit__(self, *args):
        os.close(self.fd)
        self.fd = None

    def _append(self, key, index, previous, raw):
        base.check(self.new or self.closing)
        base.check(self.fd is not None and key == self.commit and index == len(self.log))
        base.check(previous == base.digest(self.log) == base.digest(load(self.fd)))
        event = json.loads(raw, object_pairs_hook=three.unique)
        if index == 0:
            base.check(self.approved is not None and event == self.approved)
        row = canonical(dict(index=index, previous=previous, event=event))
        base.check(len(row) <= 4096)
        name = f"{index:08d}.json"
        flags = os.O_WRONLY | os.O_EXCL | os.O_CREAT | os.O_NOFOLLOW
        with os.fdopen(os.open(name, flags, 0o600, dir_fd=self.fd), "wb") as stream:
            stream.write(row)
            stream.flush()
            os.fsync(stream.fileno())
        os.fsync(self.fd)
        self.log.append(event)
        return True

    def register(self, candidates, store, rules, quotas, verify_domain):
        """Trusted caller supplies perception.private_fixture.verify_domain from the pinned snapshot."""
        base.check(self.new and not self.log and self.fd is not None)
        base.check(verify_domain(candidates, store) is None)
        plan = three.freeze(self.commit, rules, candidates, quotas)
        self.approved = dict(freeze=base.digest(plan), total=plan["total"])
        self.book.reserve(plan)
        return plan

    def checkpoint(self):
        base.check(self.fd is not None and self.log and base.digest(self.log) == base.digest(load(self.fd)))
        return base.digest([three.VERSION, self.commit, len(self.log), base.digest(self.log)])

    def recover(self, plan, pinned):
        """Only close a live prefix or read an already sealed batch. No start or redispatch."""
        base.check(not self.new and base.token(pinned) and pinned == self.checkpoint())
        base.check(plan["commit"] == self.commit and self.log[0] == dict(freeze=base.digest(plan), total=plan["total"]))
        base.check(len(self.log) >= 3)
        head = base.digest(self.log)
        if self.log[-1].get("sealed") is not True:
            self.closing = True
            try:
                head = self.book.close_batch(self.commit, head)
            finally:
                self.closing = False
        return head
