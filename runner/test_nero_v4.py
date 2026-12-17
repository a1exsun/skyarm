"""Memory-only manifest tests."""

import unittest

from runner import nero_v4 as v4


class Assembly(unittest.TestCase):
    def setUp(self):
        self.old = dict.fromkeys(v4.REMOVE, "old")
        self.old["cockpit/native/Host.swift"] = "shared"
        self.extra = v4.BINARIES | v4.SOURCES | {v4.SELF: "self"}

    def test_keeps_shared_source_and_original(self):
        result = v4.merge(self.old, self.extra)
        self.assertEqual(result["cockpit/native/Host.swift"], "shared")
        self.assertFalse(v4.REMOVE & result.keys())
        self.assertTrue(v4.REMOVE <= self.old.keys())
        self.assertTrue(self.extra.items() <= result.items())

    def test_reject_missing_and_wrong_version(self):
        for name in self.extra:
            part = self.extra.copy()
            del part[name]
            with self.assertRaises(ValueError):
                v4.merge(self.old, part)
        for name in v4.BINARIES | v4.SOURCES:
            with self.assertRaises(ValueError):
                v4.merge(self.old, self.extra | {name: "wrong"})

    def test_reject_mixed_inputs(self):
        with self.assertRaises(ValueError):
            v4.merge(self.old, self.extra | {"another": "extra"})
        with self.assertRaises(ValueError):
            v4.merge({}, self.extra)
        with self.assertRaises(ValueError):
            v4.merge(self.old | self.extra, self.extra)

    def test_only_check(self):
        v4.require_check(["--check"])
        for args in ([], ["--run"], ["--check", "extra"]):
            with self.assertRaises(SystemExit):
                v4.require_check(args)
