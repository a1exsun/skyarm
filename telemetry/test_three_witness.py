"""Temporary synthetic commitments only. No journal, station, trial or asset access."""

import os
import tempfile
import threading
import unittest
from pathlib import Path

import three_witness as w

COMMIT = "1" * 40
FIRST = "2" * 64
DRAW = "3" * 64
BEGIN = "4" * 64
CLOSE = "5" * 64


class Receipts(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory(dir=w.OUT)
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.folder = self.root / COMMIT

    def witness(self, anchor=None):
        return w.Witness(self.root, COMMIT, FIRST, anchor=anchor)

    def prefix(self):
        with self.witness() as signer:
            signer.append(COMMIT, None, "freeze", FIRST)
            signer.append(COMMIT, FIRST, "draw", DRAW)
            return signer.checkpoint()

    def test_reservation(self):
        with self.witness() as signer:
            for args in ((COMMIT, None, "freeze", DRAW), ("a" * 40, None, "freeze", FIRST)):
                with self.assertRaises(ValueError):
                    signer.append(*args)
            signer.append(COMMIT, None, "freeze", FIRST)
            with self.assertRaises(FileExistsError), self.witness():
                pass
            with self.assertRaises(BlockingIOError), self.witness(signer.checkpoint()):
                pass
            with self.assertRaises(ValueError), signer:
                pass
        with self.assertRaises(ValueError):
            signer.checkpoint()
        with self.assertRaises(FileExistsError), self.witness():
            pass

    def test_contended_append(self):
        with self.witness() as signer:
            signer.append(COMMIT, None, "freeze", FIRST)
            results = []

            def attempt(pin):
                try:
                    signer.append(COMMIT, FIRST, "draw", pin)
                    results.append(pin)
                except ValueError:
                    results.append(None)

            other = threading.Thread(target=attempt, args=(DRAW,))
            other.start()
            attempt(BEGIN)
            other.join()
            self.assertEqual(results.count(None), 1)
            self.assertEqual(len(list(self.folder.iterdir())), 4)
            with self.assertRaises(ValueError):
                signer.append(COMMIT, FIRST, "begin", CLOSE)

    def test_recovery_closes_only(self):
        with self.witness() as signer:
            signer.append(COMMIT, None, "freeze", FIRST)
            signer.append(COMMIT, FIRST, "draw", DRAW)
            signer.append(COMMIT, DRAW, "begin", BEGIN)
            pinned = signer.checkpoint()
        with self.assertRaises(ValueError), self.witness(FIRST):
            pass
        with self.witness(pinned) as recovered:
            with self.assertRaises(ValueError):
                recovered.append(COMMIT, BEGIN, "release", CLOSE)
            recovered.append(COMMIT, BEGIN, "close", CLOSE)
            sealed = recovered.checkpoint()
        with self.witness(sealed) as done:
            with self.assertRaises(ValueError):
                done.append(COMMIT, CLOSE, "begin", "6" * 64)
        with self.assertRaises(ValueError), self.witness(pinned):
            pass

    def test_partial_write_and_truncation(self):
        anchor = self.prefix()
        (self.folder / "00000001.time").unlink()
        with self.assertRaisesRegex(ValueError, "interrupted"), self.witness(anchor):
            pass
        (self.folder / "00000001.pin").unlink()
        with self.assertRaisesRegex(ValueError, "checkpoint"), self.witness(anchor):
            pass
        with self.assertRaises(FileExistsError), self.witness():
            pass

    def test_empty_crash(self):
        with self.witness():
            pass
        with self.assertRaisesRegex(ValueError, "empty"), self.witness(FIRST):
            pass
        with self.assertRaises(FileExistsError), self.witness():
            pass

    def test_prefix_fork(self):
        anchor = self.prefix()
        file = self.folder / "00000001.pin"
        file.write_bytes(file.read_bytes().replace(FIRST.encode(), BEGIN.encode()))
        with self.assertRaisesRegex(ValueError, "fork"), self.witness(anchor):
            pass

    def test_wrong_ack(self):
        anchor = self.prefix()
        (self.folder / "00000001.time").write_bytes((self.folder / "00000000.time").read_bytes())
        with self.assertRaisesRegex(ValueError, "acknowledgment"), self.witness(anchor):
            pass

    def test_isolation(self):
        anchor = self.prefix()
        alias = self.root / "alias"
        alias.symlink_to(self.folder)
        with self.assertRaises(ValueError):
            w.Witness(alias, COMMIT, FIRST)
        self.folder.chmod(0o755)
        with self.assertRaises(ValueError), self.witness(anchor):
            pass
        self.folder.chmod(0o700)
        file = self.folder / "00000000.pin"
        file.chmod(0o644)
        with self.assertRaises(ValueError), self.witness(anchor):
            pass
        file.chmod(0o600)
        copy = self.root / "copy"
        os.link(file, copy)
        with self.assertRaises(ValueError), self.witness(anchor):
            pass
        file.unlink()
        file.symlink_to(copy)
        with self.assertRaises(OSError), self.witness(anchor):
            pass

    def test_wrong_owner(self):
        owner = type("Info", (), {"st_uid": os.getuid() + 1})
        for directory in (True, False):
            with self.assertRaisesRegex(ValueError, "owner"):
                w.private(owner, directory)

    def test_private_receipt(self):
        payload = ["synthetic"]
        pin = w.digest(["nero-three-custody-v1", COMMIT, None, "freeze", payload])
        with w.Witness(self.root, COMMIT, pin) as signer:
            ns = signer.append(COMMIT, None, "freeze", pin)
            anchor = signer.checkpoint()
            log = [("freeze", payload, pin, ns)]
            w.verify_log(COMMIT, log, anchor)
            for value, stamp in ((payload, True), (payload, ns + 1), ([], ns)):
                with self.assertRaises(ValueError):
                    w.verify_log(COMMIT, [("freeze", value, pin, stamp)], anchor)
            with self.assertRaises(ValueError):
                signer.append(COMMIT, pin, "draw", pin)

    def test_recovery_checkpoint(self):
        log = []
        last = None
        for step, (phase, payload) in enumerate(
            (("freeze", []), ("draw", [DRAW, FIRST]), ("begin", [BEGIN, DRAW]), ("release", [DRAW]), ("archive", [])), 1
        ):
            last = w.digest(["nero-three-custody-v1", COMMIT, last, phase, payload])
            log.append((phase, payload, last, step))
        rows = []
        for phase, _, pin, ns in log:
            rows.append(w.request(COMMIT, rows, phase, pin) | dict(ns=ns))
        anchor = w.checkpoint(rows)
        self.assertEqual(w.recovery_checkpoint(COMMIT, log, anchor, DRAW), DRAW)
        with self.assertRaisesRegex(ValueError, "journal prefix"):
            w.recovery_checkpoint(COMMIT, log, anchor, FIRST)
        with self.assertRaisesRegex(ValueError, "private receipt mismatch"):
            w.recovery_checkpoint(COMMIT, log[:-1], anchor, DRAW)

    def test_redirect_after_registration(self):
        witness = self.witness()
        moved = self.root / "moved"
        moved.mkdir()
        parent = moved / "private"
        parent.mkdir(mode=0o700)
        nested = w.Witness(parent, COMMIT, FIRST)
        renamed = self.root / "renamed"
        moved.rename(renamed)
        moved.symlink_to(renamed)
        with self.assertRaises(OSError), nested:
            pass
        self.assertFalse((parent / COMMIT).exists())
        with witness as active:
            self.folder.rename(self.root / "displaced")
            self.folder.mkdir(mode=0o700)
            with self.assertRaisesRegex(ValueError, "replaced"):
                active.append(COMMIT, None, "freeze", FIRST)
