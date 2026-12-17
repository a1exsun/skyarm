"""Only synthetic bytes. No launch, network or simulation."""

import unittest

from runner import j02_layout as layout


class Compact(unittest.TestCase):
    def test_pin_is_the_only_change(self):
        prefix = b'PINS = {"/j01.css": '
        suffix = b', "/": "html", "/j02.js": "js"}\n'
        raw = prefix + layout.EXPRESSION + suffix
        self.assertEqual(layout.repin(raw), prefix + b'"' + layout.NEW_CSS.encode() + b'"' + suffix)
        self.assertNotEqual(layout.OLD_CSS, layout.NEW_CSS)
        self.assertNotEqual(layout.OLD_GATE, layout.NEW_GATE)

    def test_refuse_ambiguous_or_already_patched(self):
        for source in (b"", layout.EXPRESSION * 2, layout.repin(layout.EXPRESSION), b"j01_gateway.PINS['/j01.css']"):
            with self.assertRaises(ValueError):
                layout.repin(source)

    def test_wrong_assembly_and_forged_gateway(self):
        for count in (57, 58, 59):
            with self.assertRaises(ValueError):
                layout.validate({str(n): b"changed" for n in range(count)})
        with self.assertRaises(ValueError):
            layout.mapping(b"old", layout.EXPRESSION, b"new")

    def test_preregistrations_are_distinct(self):
        observe = layout.plan("observe", "pin")
        interact = layout.plan("interact", "pin")
        self.assertEqual((observe["think"], interact["think"]), (10, 180))
        self.assertEqual(observe["expected"], "no_selection")
        self.assertEqual(observe["replacements"], interact["replacements"])
        self.assertEqual(set(observe["replacements"]), {layout.CSS, layout.GATEWAY})
        self.assertNotEqual(layout.base.digest(observe), layout.base.digest(interact))
        for obj in (observe, interact):
            self.assertFalse(obj["score"])
            self.assertEqual(obj["source"], "unverified")
            self.assertEqual(obj["parent"], layout.OLD)
            self.assertNotEqual(obj, layout.original.plan(obj["mode"], "pin"))

    def test_explicit_invocation_only(self):
        for mode in ("check", "observe", "interact"):
            self.assertEqual(layout.parse(["--" + mode]), mode)
        for args in ([], ["--run"], ["--observe", "--interact"], ["--observe", "--css", "another.css"]):
            with self.assertRaises(ValueError):
                layout.parse(args)
