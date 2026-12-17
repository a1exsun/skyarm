"""Assembly, reach and command checks. Models are compiled and posed on private data, never stepped."""

import shutil
import tempfile
import unittest
from pathlib import Path

import mujoco as m
import numpy as np

from sim import nero, nero_trial

# Index and address fields move when a second arm is added. Nothing physical may appear here.
OFFSETS = ("adr", "id", "num")
MOUNTED = {"body_pos", "body_quat"}


class Nero(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.station = nero.Station(nero_trial.SCENE)
        cls.one = m.MjModel.from_xml_path(str(nero.stock()))

    def test_changed_asset_rejected(self):
        with tempfile.TemporaryDirectory() as tmp:
            copy = Path(tmp).resolve() / "nero"
            shutil.copytree(nero.ORIGINAL, copy)
            self.assertEqual(nero.stock(copy), copy / "nero_arm.xml")
            with (copy / "assets/gripper_link1.stl").open("ab") as f:
                f.write(b"\0")
            with self.assertRaisesRegex(ValueError, "gripper_link1"):
                nero.stock(copy)

    def test_scene_constraint_rejected(self):
        nodes = "".join(
            f'<body name="{b}" pos="{i} 0 0"><freejoint/><geom size=".1"/><site name="{s}"/></body>'
            for i, (b, s) in enumerate((("a0", "n0"), ("a1", "n1"), ("c0", "other")))
        )
        spring = '<tendon><spatial><site site="n0"/><site site="n1"/></spatial></tendon>'
        world = f'<worldbody><site name="ground"/>{nodes}</worldbody>'
        nero.build(f'<mujoco><option timestep="0.001"/>{world}{spring}</mujoco>')
        for extra in (
            '<equality><connect body1="a" anchor="0 0 0"/></equality>',
            '<actuator><general body="a"/></actuator>',
            '<contact><exclude body1="a" body2="world"/></contact>',
            '<default><geom friction="9"/></default>',
            '<extension><plugin plugin="x"/></extension>',
            '<compiler angle="radian"/>',
            '<include file="x.xml"/>',
            '<asset><mesh name="x" file="x.stl"/></asset>',
            '<asset><texture name="x" type="2d" file="x.png"/></asset>',
            '<option timestep="0.004"/>',
            '<option gravity="0 0 0"/>',
            '<option><flag gravity="disable"/></option>',
            '<worldbody><body name="b" gravcomp="1"/></worldbody>',
            '<worldbody><body name="b" mocap="true"/></worldbody>',
            '<worldbody><body name="left_link7"/></worldbody>',
            '<tendon><fixed><joint joint="left_joint1" coef="1"/></fixed></tendon>',
            '<tendon><spatial><site site="n0"/><site site="other"/></spatial></tendon>',
            '<tendon><spatial><site site="n0"/><site site="ground"/></spatial></tendon>',
            '<tendon><spatial><site site="n0"/><geom geom="g"/><site site="n1"/></spatial></tendon>',
        ):
            with self.subTest(extra), self.assertRaisesRegex(ValueError, "^scene "):
                nero.build(f"<mujoco>{world}{extra}</mujoco>")

    def test_arm_fields_match_stock(self):
        one, two = self.one, self.station.model
        self.assertEqual((two.vis.global_.offwidth, two.vis.global_.offheight), (1280, 800))
        for name in (
            "timestep",
            "integrator",
            "cone",
            "impratio",
            "solver",
            "iterations",
            "tolerance",
            "noslip_iterations",
            "gravity",
        ):
            np.testing.assert_array_equal(getattr(one.opt, name), getattr(two.opt, name), name)
        named = {"body": "body", "jnt": "joint", "actuator": "actuator", "mesh": "mesh"}
        count = {"body": one.nbody, "jnt": one.njnt, "actuator": one.nu, "mesh": one.nmesh}
        count |= {"dof": one.nv, "geom": one.ngeom, "eq": one.neq}
        for side in nero.SIDES:
            first = {
                "dof": two.joint(side + "_joint1").dofadr[0],
                "geom": two.body(side + "_base_link").geomadr[0],
                "eq": one.neq * nero.SIDES.index(side),
            }
            checked = 0
            for kind, n in count.items():
                rows = range(1 if kind == "body" else 0, n)
                if kind in named:
                    here = [getattr(two, named[kind])(f"{side}_{getattr(one, named[kind])(i).name}").id for i in rows]
                else:
                    here = [first[kind] + i for i in rows]
                for field in (f for f in dir(one) if f.startswith(kind + "_")):
                    a = getattr(one, field)
                    if not isinstance(a, np.ndarray) or len(a) != n or field.endswith(OFFSETS):
                        continue
                    a, b = a[list(rows)], getattr(two, field)[here]
                    if field in MOUNTED:
                        a, b = a[1:], b[1:]  # row 0 is the base, set by the mount
                    # Inverse weights are re-derived at the mounted pose and differ only in rounding.
                    np.testing.assert_allclose(b, a, rtol=1e-11, atol=1e-11, err_msg=f"{side} {field}")
                    checked += 1
            self.assertGreater(checked, 100)
            pairs = {frozenset(two.body(int(b)).name for b in (s >> 16, s & 0xFFFF)) for s in two.exclude_signature}
            for s in one.exclude_signature:
                self.assertIn(frozenset(f"{side}_{one.body(int(b)).name}" for b in (s >> 16, s & 0xFFFF)), pairs)
            base = two.body(side + "_base_link")
            np.testing.assert_allclose(base.pos, nero.MOUNTS[side][0])
        self.assertEqual((two.nexclude, two.neq, two.nu), (2 * one.nexclude, 2 * one.neq, 2 * one.nu))

    def test_reach_round_trip(self):
        model, data = self.station.model, m.MjData(self.station.model)
        for side, sign in (("left", 1), ("right", -1)):
            for tip in ((0, 0, 0.012), (0.05, 0.1 * sign, 0.1), (-0.05, -0.05 * sign, 0.15), nero_trial.park(side)):
                q = nero.reach(side, tip)
                lo, hi = model.jnt_range[[model.joint(f"{side}_joint{i}").id for i in range(1, 8)]].T
                self.assertTrue((np.minimum(q - lo, hi - q) > 0.1).all(), (side, tip, q))
                data.qpos[self.station.joints[side]] = q  # policy: allow B2 private -- static FK only
                m.mj_kinematics(model, data)
                palm = data.body(side + "_link7")
                turn = palm.xmat.reshape(3, 3)
                np.testing.assert_allclose(palm.xpos + turn @ [nero.TOOL, 0, -0.0235], tip, atol=1e-5)
                np.testing.assert_allclose(turn[:, 0], [0, 0, -1], atol=1e-5)
        with self.assertRaisesRegex(ValueError, "cannot reach"):
            nero.reach("left", (0, -0.4, 0))

    def test_command_writes_ctrl_only(self):
        s = self.station
        before = [x.copy() for x in (s.data.qpos, s.data.qvel, s.model.qpos0)]
        s.command("left", np.zeros(7), 9.0)
        self.assertEqual(s.data.ctrl[s.drives["left"][7]], 0.05)
        self.assertFalse(s.data.ctrl[s.drives["right"]].any())
        s.command("left", np.zeros(7), 0.0)
        q = nero.reach("right", (0, 0, 0.1))
        s.command("right", q, 0.02)
        want = q + s.gravity(q) / self.one.actuator_gainprm[:7, 0]
        np.testing.assert_allclose(s.data.ctrl[s.drives["right"]], [*want, 0.02])
        for a, b in zip(before, (s.data.qpos, s.data.qvel, s.model.qpos0), strict=True):
            np.testing.assert_array_equal(a, b)
        with self.assertRaises(ValueError):
            s.command("left", np.full(7, np.nan), 0)

    def test_planned_paths_are_clear(self):
        """Every planned pose, sampled every 50 ms: the empty arms touch nothing and the piece meets only the belt."""
        s = nero.Station(nero_trial.SCENE)
        data = m.MjData(s.model)
        piece = s.model.geom("feed_000").id
        for plan in nero_trial.PLANS.values():
            for pose in nero_trial.targets(plan, 25):
                for side in nero.SIDES:
                    q, opening = pose[side]
                    fingers = [s.model.joint(f"{side}_gripper_joint{i}").qposadr[0] for i in (1, 2)]
                    # The stock coupling mirrors the fingers. Stop them at the piece, as contact would.
                    gap = max(opening, 0.0305)
                    data.qpos[s.joints[side]] = q  # policy: allow B2 private -- static clearance only
                    data.qpos[fingers] = gap, -gap  # policy: allow B2 private -- static clearance only
                m.mj_forward(s.model, data)
                for c in data.contact:
                    self.assertEqual(set(map(int, c.geom)), {piece, s.model.geom("feed_belt").id})


if __name__ == "__main__":
    unittest.main()
