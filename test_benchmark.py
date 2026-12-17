import unittest

from benchmark import measure, passed
from station import BIN, CASES


class BenchmarkTests(unittest.TestCase):
    def test_policy_input(self):
        def capture(views, allowed):
            self.assertEqual(set(views), {"top", "side", "bottom"})
            self.assertEqual(allowed, ("top", "side"))
            self.assertTrue(all(not im.info for im in views.values()))
            return {"skill": "side", "code": "SA000001"}

        trace, row = measure(capture, CASES["顶标直送"])
        self.assertEqual(trace["reason"], "非法技能")
        self.assertFalse(passed(row, "非法技能"))
        self.assertEqual(len(row["calls"]), 1)

    def test_timeout_is_not_success(self):
        def fail(*_):
            raise TimeoutError

        trace, row = measure(fail, CASES["超时"])
        self.assertEqual(trace["result"], BIN)
        self.assertEqual(trace["reason"], "超时")
        self.assertFalse(passed(row, "超时"))
        self.assertEqual(row["calls"][0]["error"], "TimeoutError")
