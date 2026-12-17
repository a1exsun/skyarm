"""Small synthetic records only. No service, rendering, real draw or private data."""

import json
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import nero_blind as blind  # noqa: E402

RULES = Path(__file__).with_name("nero_routes.txt").read_bytes()
TABLE = blind.routes(RULES)
ONE, TWO = list(TABLE)[:2]
ABSENT = "SA00000000"


def row(texts, lane, fixture="1", prior=None):
    counts = [500 * int(i == lane) for i in "ABCDQ"]
    seen = dict(
        texts=texts,
        associated=texts if len(texts) == 1 else [],
        reasons=["none"] if not texts else ["conflict"] if len(texts) > 1 else [],
    )
    physical = dict(
        error=None,
        lane=lane,
        seen=[seen, seen],
        warnings=[0] * 8,
        support_steps=counts,
        settle=[n // 2 for n in counts],
        stop=[n // 2 for n in counts],
        travel_mm=300,
        end_m_s=0,
        full_mm=0.8,
        bad_rows=0,
        unexpected=0,
    )
    return dict(
        fixture_sha256=fixture * 64,
        source="script",
        rules_sha256=blind.RULES_SHA256,
        requested=lane,
        prior_reads=prior or [],
        public_reads=texts,
        physical=physical,
    )


class Development(unittest.TestCase):
    def setup_case(self, kind, texts):
        self.domain = [dict(kind=kind, texts=texts, fixtures=["1" * 64] + (["2" * 64] if kind == "repeat" else []))]
        self.key = "f" * 40
        self.plan = blind.freeze(self.key, RULES, self.domain, {kind: 1})
        self.book = blind.Ledger()
        self.book.reserve(self.plan)
        self.head = self.book.start(self.plan, bytes(32), self.domain, RULES)

    def finish(self, records):
        for r in records:
            self.head = self.book.begin(self.key, self.head)
            self.head = self.book.record(self.key, self.head, "completed" if r else "failed", r)
        self.pin = self.book.close_batch(self.key, self.head)
        self.records = records + [None] * (self.plan["total"] - len(records))
        return self.reveal()

    def reveal(self, seed=bytes(32)):
        return self.book.reveal(self.plan, seed, self.domain, RULES, self.records, self.pin)

    def test_public_rules(self):
        self.assertEqual(set(TABLE.values()), set("ABCD"))
        for texts, prior, want in [
            ([ONE, ONE], [], TABLE[ONE]),
            ([ONE], [[ONE]], "Q"),
            ([ONE, TWO], [], "Q"),
            ([], [], "Q"),
            ([ABSENT], [], "Q"),
            (["SA１２３４５６７８"], [], "Q"),
        ]:
            self.assertEqual(blind.route(TABLE, texts, prior), want)
        with self.assertRaises(ValueError):
            blind.routes(RULES + b" ")

    def test_repeat_and_rescan(self):
        self.setup_case("repeat", [ONE])
        report = self.finish([row([ONE], TABLE[ONE]), row([ONE], "Q", "2", [[ONE]])])
        self.assertEqual(report["correct"], 2)
        self.assertFalse(report["formal"])
        self.assertEqual(report["operator"], "unverified")
        self.assertEqual(report["rows"][1]["kind"], "repeat")

    def test_missing_predecessor(self):
        self.setup_case("repeat", [ONE])
        report = self.finish([None, row([ONE], "Q", "2", [[]])])
        self.assertFalse(report["rows"][1]["observable"])
        self.assertEqual(report["correct"], 0)

    def test_quarantine(self):
        for kind, texts in [("blank", []), ("conflict", [ONE, TWO]), ("unlisted", [ABSENT])]:
            self.setup_case(kind, texts)
            self.assertEqual(self.finish([row(texts, "Q")])["correct"], 1)
            self.setup_case(kind, texts)
            r = row(texts, "Q")
            r["physical"]["support_steps"][0] = 1
            self.assertEqual(self.finish([r])["correct"], 0)

    def test_wrong_and_reject(self):
        self.setup_case("wrong", [ONE])
        r = self.finish([row([ONE], TABLE[TWO])])["rows"][0]
        self.assertTrue(r["deliberate_wrong"])
        self.assertFalse(r["correct"])
        self.setup_case("reject", [ONE])
        sample = row([ONE], TABLE[ONE])
        p = sample["physical"]
        sample["physical"] = dict(
            error=[1, "invalid pair or point"], point=[0, 0], tail=250, warnings=[0], seen=p["seen"][:1]
        )
        r = self.finish([sample])["rows"][0]
        self.assertTrue(r["safe_stop"])
        self.assertFalse(r["correct"])

    def test_true_code_and_delivery(self):
        for key, value in [("travel_mm", 289), ("stop", [249, 0, 0, 0, 0]), ("warnings", [1]), ("lane", "C")]:
            self.setup_case("normal", [ONE])
            sample = row([ONE], TABLE[ONE])
            sample["physical"][key] = value
            self.assertEqual(self.finish([sample])["correct"], 0)
        self.setup_case("normal", [ONE])
        self.assertEqual(self.finish([row([TWO], TABLE[ONE])])["correct"], 0)

    def test_seal_and_tamper(self):
        self.setup_case("normal", [ONE])
        with self.assertRaises(ValueError):
            self.book.reveal(self.plan, bytes(32), self.domain, RULES, [], self.head)
        self.finish([row([ONE], TABLE[ONE])])
        with self.assertRaises(ValueError):
            self.reveal(bytes([1]) * 32)
        self.records[0]["requested"] = "Q"
        with self.assertRaises(ValueError):
            self.reveal()
        self.domain[0]["texts"] = [TWO]
        with self.assertRaises(ValueError):
            self.reveal()

    def test_no_redraw_or_leakage(self):
        self.setup_case("repeat", [ONE])
        for func, args in [
            (self.book.reserve, (self.plan,)),
            (self.book.start, (self.plan, bytes(32), self.domain, RULES)),
        ]:
            with self.assertRaises(ValueError):
                func(*args)
        report = self.finish([None])
        self.assertEqual([r["status"] for r in report["rows"]], ["failed", "not_started"])
        public = json.dumps([self.plan, self.book.entries, report])
        for value in (ONE, "1" * 64, bytes(32).hex(), "expected", "fixtures"):
            self.assertNotIn(value, public)
        with self.assertRaises(ValueError):
            self.book.record(self.key, self.pin, "failed")

    def test_interrupted_slot(self):
        self.setup_case("repeat", [ONE])
        slots = {}

        def append(key, index, head, data):
            if (key, index) in slots:
                return False
            slots[key, index] = (head, data)
            return True

        self.book = blind.Ledger(append)
        self.book.reserve(self.plan)
        head = self.book.start(self.plan, bytes(32), self.domain, RULES)
        self.head = self.book.begin(self.key, head)
        with self.assertRaises(ValueError):
            self.book.begin(self.key, self.head)
        with self.assertRaises(ValueError):
            blind.Ledger(append).reserve(self.plan)
        report = self.finish([])
        self.assertEqual([r["status"] for r in report["rows"]], ["failed", "not_started"])

    def test_domain_order_and_quotas(self):
        self.setup_case("normal", [ONE])
        self.domain.append(dict(self.domain[0], fixtures=["2" * 64]))
        with self.assertRaises(ValueError):
            blind.freeze(self.key, RULES, self.domain, {"normal": 3})
        plan = blind.freeze(self.key, RULES, self.domain, {"normal": 1})
        ledger = blind.Ledger()
        ledger.reserve(plan)
        with self.assertRaises(ValueError):
            ledger.start(plan, bytes(32), self.domain[::-1], RULES)
        with self.assertRaises(ValueError):
            ledger.start(plan, bytes(32), self.domain, RULES)

    def test_private_ticket_and_history(self):
        self.setup_case("repeat", [ONE])
        head = self.book.begin(self.key, self.head)
        self.assertEqual(self.book.fixture(self.plan, head, bytes(32), self.domain, RULES), "1" * 64)
        with self.assertRaises(ValueError):
            self.book.fixture(self.plan, head, bytes([1]) * 32, self.domain, RULES)
        self.setup_case("repeat", [ONE])
        with self.assertRaises(ValueError):
            self.finish([row([ONE], TABLE[ONE]), row([ONE], "Q", "2", [])])
        self.setup_case("repeat", [ONE])
        result = self.finish([row([ONE], TABLE[ONE]), row([ONE], TABLE[ONE], "2", [[ONE]])])
        self.assertEqual(result["correct"], 1)
        self.assertTrue(result["rows"][1]["wrong_lane"])
