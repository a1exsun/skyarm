"""Pure array fixtures. No model, station, sensors or dynamics."""

import pathlib
import sys
import unittest

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent / "telemetry")]
import support_audit as audit  # noqa: E402


def trace(kind="leak"):
    n = 600
    t = np.arange(n)
    contact = (t >= 25) & (t < 400)
    pull = np.zeros((n, 4))
    pull[:61] = 64.0
    pull[365:470] = 63.0
    fault = {"kind": kind, "rise_m": 0.10}
    if kind == "leak":
        fault["leak_extra"] = 400.0
    else:
        for j in range(61, 81):
            pull[j] = pull[j - 1] * (1 - 0.002 * 0.05)
    return dict(
        dt=0.002,
        weight=10.0,
        load=np.tile((contact * 4.0)[:, None], (1, 2)),
        contact=contact,
        rims=(t < 90) | ((t >= 350) & (t < 470)),
        pull=pull,
        over=t < 450,
        height=np.where(t < 60, 0.095, np.where(t < 410, 0.101, 0.13)),
        relative_z=np.zeros(n),
        fault=fault,
        markers=[(61, kind), (341, "restore")],
        outcome=dict(
            final_outlet="Q",
            stable_s=0.6,
            released_t=0.94,
            entries=[dict(outlet="Q", t0=1.0)],
            brushes=[],
            drops=[],
            straddles=[],
        ),
    )


class Support(unittest.TestCase):
    def test_direct_signed_force(self):
        pairs = np.array([[3, 1], [1, 4], [3, 1], [1, 3], [2, 4], [1, 5]])
        normals = np.zeros((6, 3))
        normals[:, 2] = [1, -1, 0, 1, -1, -1]
        result = audit.loads(np.zeros(6, int), pairs, normals, np.arange(1.0, 7.0), 1, (3, 4), 1)
        np.testing.assert_array_equal(result, [[1.0, 2.0]])

    def test_continuous_support(self):
        for kind in ("leak", "air_cut"):
            result = audit.evaluate(**trace(kind))
            self.assertTrue(result["ok"], result)
            self.assertEqual(result["minimum_mg"], 0.8)

    def test_forged_support(self):
        for case in ("load", "pull", "mask", "rise", "nan", "single", "touch", "late", "dropout", "recontact", "slam"):
            with self.subTest(case=case):
                x = trace()
                match case:
                    case "load" | "pull":
                        x[case] = x[case][:, :1]
                    case "mask":
                        x["contact"][100] = False
                    case "rise":
                        x["fault"]["rise_m"] = 0.09
                    case "nan":
                        x["load"][100, 0] = np.nan
                    case "single":
                        x["load"][100] = [9.0, 0.0]
                    case "touch":
                        x["load"][:] = 0.0
                    case "late":
                        x["load"][:40] = 0.0
                    case "dropout":
                        x["load"][200] = 0.0
                    case "recontact":
                        x["contact"][220] = False
                        x["load"][220] = 0.0
                    case "slam":
                        x["relative_z"][24] = 0.001
                self.assertFalse(audit.evaluate(**x)["ok"])

    def test_missing_injection_or_recovery(self):
        for case in (
            "no_marker",
            "unfired",
            "decay",
            "restore",
            "detach",
            "lift",
            "vent",
            "rejoin",
            "wrong",
            "unstable",
        ):
            with self.subTest(case=case):
                x = trace("air_cut" if case == "decay" else "leak")
                match case:
                    case "no_marker":
                        x["markers"] = []
                    case "unfired" | "decay":
                        x["pull"][61:80] = 64.0
                    case "restore":
                        x["markers"][1] = (310, "restore")
                    case "detach":
                        x["rims"][:] = True
                    case "lift":
                        x["height"][410:470] = 0.101
                    case "vent":
                        x["pull"][82:89] = 60.0
                    case "rejoin":
                        x["pull"][365:] = 0.0
                    case "wrong":
                        x["outcome"]["final_outlet"] = "A"
                    case "unstable":
                        x["outcome"]["stable_s"] = 0.1
                self.assertFalse(audit.evaluate(**x)["ok"])

    def test_no_exceptions_for_quarantine(self):
        for case in ("bad_contact", "penetration", "drops", "straddles", "brushes"):
            x = trace()
            if case in x["outcome"]:
                x["outcome"][case] = [{"outlet": "A"}]
            else:
                x[case] = True
            self.assertFalse(audit.evaluate(**x)["ok"])
