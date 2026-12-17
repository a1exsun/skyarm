"""Temporary synthetic stores only."""

import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from nero_custody import Journal, three  # noqa: E402

RULES = Path(__file__).with_name("nero_routes.txt").read_bytes()
KEY = "e" * 40
DOMAIN = [dict(kind="repeat", texts=["SA18572643"], fixtures=["1" * 64, "2" * 64])]


def checked(candidates, store):
    if candidates != DOMAIN or store != {}:
        raise ValueError("fixture")


class Custody(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name).resolve()

    def register(self, j):
        return j.register(DOMAIN, {}, RULES, {"repeat": 1}, checked)

    def test_interrupted_slot_never_reissued(self):
        with Journal(self.root, KEY) as j:
            plan = self.register(j)
            head = j.book.start(plan, bytes(32), DOMAIN, RULES)
            stale = j.checkpoint()
            active = j.book.begin(KEY, head)
            pin = j.checkpoint()
            with self.assertRaises(OSError):
                with Journal(self.root, KEY):
                    self.fail("second writer")
        with Journal(self.root, KEY) as j:
            with self.assertRaises(ValueError):
                self.register(j)
            with self.assertRaises(ValueError):
                j.recover(plan, stale)
            with self.assertRaises(ValueError):
                j.book.record(KEY, active, "failed")
            final = j.recover(plan, pin)
            saved = j.checkpoint()
        with Journal(self.root, KEY) as j:
            self.assertEqual(final, j.recover(plan, saved))
            missing = [None, None]
            result = j.book.reveal(plan, bytes(32), DOMAIN, RULES, missing, final, archives=missing, bindings=missing)
            self.assertEqual([x["status"] for x in result["rows"]], ["failed", "not_started"])
            for f in (self.root / KEY).iterdir():
                raw = f.read_bytes()
                for hidden in (b"SA18572643", b"repeat", b"1" * 64, b"2" * 64):
                    self.assertNotIn(hidden, raw)

    def test_no_restart_after_reservation(self):
        with Journal(self.root, KEY) as j:
            plan = self.register(j)
            pin = j.checkpoint()
        with Journal(self.root, KEY) as j:
            with self.assertRaises(ValueError):
                j.book.start(plan, bytes(32), DOMAIN, RULES)
            with self.assertRaises(ValueError):
                j.recover(plan, pin)
            self.assertEqual(j.checkpoint(), pin)

    def test_domain_denied_and_empty_directory_burned(self):
        with Journal(self.root, KEY) as j:
            with self.assertRaises(ValueError):
                j.register(DOMAIN, None, RULES, {"repeat": 1}, checked)
        with Journal(self.root, KEY) as j:
            with self.assertRaises(ValueError):
                self.register(j)

    def test_truncation_and_substitution(self):
        with Journal(self.root, KEY) as j:
            plan = self.register(j)
            head = j.book.start(plan, bytes(32), DOMAIN, RULES)
            j.book.begin(KEY, head)
            pin = j.checkpoint()
        last = self.root / KEY / "00000003.json"
        last.unlink()
        with Journal(self.root, KEY) as j:
            with self.assertRaises(ValueError):
                j.recover(plan, pin)
        last.write_bytes(b"{")
        last.chmod(0o600)
        with self.assertRaises(ValueError):
            with Journal(self.root, KEY):
                self.fail()
        last.unlink()
        last.symlink_to("00000000.json")
        with self.assertRaises((ValueError, OSError)):
            with Journal(self.root, KEY):
                self.fail()

    def test_conflicting_destination(self):
        with Journal(self.root, KEY) as j:
            plan = self.register(j)
            path = self.root / KEY / "00000001.json"
            path.write_bytes(b"occupied")
            path.chmod(0o600)
            with self.assertRaises(ValueError):
                j.book.start(plan, bytes(32), DOMAIN, RULES)
            self.assertEqual(path.read_bytes(), b"occupied")

    def test_direct_reserve_cannot_skip_domain(self):
        with Journal(self.root, KEY) as j:
            plan = three.freeze(KEY, RULES, DOMAIN, {"repeat": 1})
            with self.assertRaises(ValueError):
                j.book.reserve(plan)
            self.assertFalse(j.log)

    def test_failure_while_committing_draw(self):
        with Journal(self.root, KEY) as j:
            plan = self.register(j)
            with self.assertRaises(ValueError):
                j.book.start(plan, b"", DOMAIN, RULES)
            with self.assertRaises(ValueError):
                j.book.start(plan, bytes(32), DOMAIN, RULES)
            pin = j.checkpoint()
        with Journal(self.root, KEY) as j:
            with self.assertRaises(ValueError):
                j.recover(plan, pin)
            self.assertEqual(len(j.log), 2)
