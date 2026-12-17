"""Pure array fixtures. No model, station, sensors or dynamics."""

import json
import pathlib
import sys
import tempfile
import unittest

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent / "telemetry")]
import grade  # noqa: E402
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


def fake_model():
    from types import SimpleNamespace as NS

    def lookup(names):
        return lambda key: NS(name=names[key], id=key) if isinstance(key, int) else NS(name=key, id=names.index(key))

    names = ["support_x", "support_y", "support_z", "support_spread_a", "support_spread_b"]
    blades = ["support_fork_a", "support_fork_b"]
    limits = np.array([[-0.1, 0.06], [-0.005, 0.465], [-0.003, 0.105], [0, 0.051], [0, 0.051]])
    return NS(
        ngeom=3,
        geom=lookup([*blades, "support_bar"]),
        site=lookup(blades),
        body=lookup(["world", "support_stage", "support_slide_a", "support_slide_b"]),
        joint=lookup(names),
        actuator=lookup(names),
        sensor=lookup([n + "_pos" for n in names] + ["support_load_a", "support_load_b"]),
        geom_bodyid=np.array([2, 3, 1]),
        site_bodyid=np.array([2, 3]),
        body_parentid=np.array([0, 0, 1, 1]),
        geom_pos=np.zeros((3, 3)),
        site_pos=np.zeros((2, 3)),
        geom_size=np.ones((3, 3)),
        site_size=np.ones((2, 3)),
        sensor_objid=np.array([0, 1, 2, 3, 4, 0, 1]),
        sensor_type=[audit.mujoco.mjtSensor.mjSENS_JOINTPOS] * 5 + [audit.mujoco.mjtSensor.mjSENS_TOUCH] * 2,
        sensor_objtype=[audit.mujoco.mjtObj.mjOBJ_JOINT] * 5 + [audit.mujoco.mjtObj.mjOBJ_SITE] * 2,
        jnt_type=[audit.mujoco.mjtJoint.mjJNT_SLIDE] * 5,
        jnt_bodyid=np.array([1, 1, 1, 2, 3]),
        jnt_axis=np.array([[1, 0, 0], [0, 1, 0], [0, 0, 1], [-1, 0, 0], [1, 0, 0]]),
        jnt_range=limits,
        jnt_limited=np.ones(5),
        actuator_ctrllimited=np.ones(5),
        actuator_ctrlrange=limits.copy(),
        actuator_trntype=[audit.mujoco.mjtTrn.mjTRN_JOINT] * 5,
        actuator_trnid=np.arange(5)[:, None],
        actuator_forcelimited=np.ones(5),
        actuator_forcerange=np.array([[-f, f] for f in (110, 110, 150, 40, 40)]),
    )


class Support(unittest.TestCase):
    def test_model_bindings(self):
        self.assertFalse(audit.model_errors(fake_model(), True))
        self.assertTrue(audit.model_errors(fake_model(), False))
        for field, index, value in [
            ("body_parentid", 2, 0),
            ("geom_bodyid", 0, 1),
            ("jnt_axis", (3, 0), 1),
            ("jnt_range", (4, 1), 0.05),
            ("site_bodyid", 1, 2),
            ("sensor_objid", 5, 1),
            ("sensor_objid", 3, 2),
            ("site_pos", (1, 0), 0.01),
            ("actuator_trnid", (4, 0), 3),
            ("actuator_forcerange", (3, 1), 100),
            ("actuator_forcelimited", 3, 0),
            ("jnt_bodyid", 4, 2),
            ("actuator_ctrlrange", (4, 1), 0.049),
        ]:
            with self.subTest(field=field, index=index):
                model = fake_model()
                getattr(model, field)[index] = value
                self.assertTrue(audit.model_errors(model, True))

    def test_thin_alignment(self):
        cups = np.array([[0.04, 0.03], [0.04, -0.03], [-0.04, 0.03], [-0.04, -0.03]])
        self.assertTrue(audit.thin_alignment(cups, [0, 0])[2])
        self.assertFalse(audit.thin_alignment(cups, [0.025, 0])[2])
        self.assertFalse(audit.thin_alignment(cups[:, ::-1], [0, 0])[2])

    def test_spread(self):
        narrow = np.zeros((10, 2))
        wide = narrow + 0.051
        for size in ([0.13, 0.10, 0.045], [0.32, 0.17, 0.026]):
            self.assertFalse(audit.spread_errors(size, narrow, narrow))
            self.assertTrue(audit.spread_errors(size, wide, wide))
        thin = [0.32, 0.17, 0.025]
        self.assertFalse(audit.spread_errors(thin, wide, wide + 0.00039))
        self.assertTrue(audit.spread_errors(thin, narrow, narrow))
        self.assertTrue(audit.spread_errors(thin, wide, wide + 0.00041))
        self.assertTrue(audit.spread_errors([0.13, 0.10, 0.025], wide, wide))
        changed = wide.copy()
        changed[2, 0] -= 0.00001
        self.assertTrue(audit.spread_errors(thin, changed, wide))

    def test_configuration(self):
        self.assertTrue(audit.configuration(False, {}, {"support": False}))
        self.assertFalse(audit.configuration(False, {}, explicit=True))
        self.assertTrue(audit.configuration(True, {"support": True}, explicit=True))
        for other in ({}, {"support": 1}, {"support": False}):
            self.assertFalse(audit.configuration(True, {"support": True}, other))

    def test_each_fork_and_exit(self):
        x = trace()
        x["load"][390, 0] = 0.0
        x["fork_contact"] = np.repeat(x["contact"][:, None], 2, axis=1)
        self.assertIn("fork_reload_a", audit.evaluate(**x)["reasons"])
        self.assertNotIn("fork_recontact_a", audit.evaluate(**x)["reasons"])
        x["fork_contact"][390, 0] = False
        self.assertIn("fork_recontact_a", audit.evaluate(**x)["reasons"])
        x = trace()
        x["rims"][401] = False
        self.assertFalse(audit.evaluate(**x)["ok"])
        x = trace()
        x.update(fault=None, markers=[])
        self.assertFalse(audit.evaluate(**x)["ok"])
        x["rims"][:470] = True
        x["pull"][:470] = 64.0
        self.assertTrue(audit.evaluate(**x)["ok"])

    def test_registration(self):
        (HERE / "out").mkdir(exist_ok=True)
        with tempfile.TemporaryDirectory(dir=HERE / "out") as tmp:
            truth = pathlib.Path(tmp) / "truth.json"
            truth.write_text(
                json.dumps(
                    dict(
                        split="dev",
                        seed_sha256="x",
                        station_input_sha256="y",
                        routes_sha256="z",
                        n_normal=1,
                        n_abnormal=1,
                    )
                )
            )
            args = (truth, "script", "continuous", pathlib.Path(tmp) / "registry")
            with self.assertRaises(ValueError):
                grade.register(*args, support=True)
            _, path = grade.register(*args, support=True, reference_digest="a" * 64)
            rec = json.loads(path.read_text())
            self.assertTrue(rec["support"])
            self.assertEqual(rec["support_rules"], audit.RULES)
            _, old = grade.register(*args)
            self.assertNotIn("support", json.loads(old.read_text()))

    def test_rim_brush_resets_detach_timer_only(self):
        x = trace("air_cut")
        x["rims"][92:96] = True
        self.assertFalse(audit.evaluate(**x)["ok"])
        x["markers"][1] = (347, "restore")
        self.assertTrue(audit.evaluate(**x)["ok"])
        x["load"][94] = 0
        self.assertFalse(audit.evaluate(**x)["ok"])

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
