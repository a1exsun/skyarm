"""k03 static only. Compare the same physical supports under two site ownership schemes."""

import mujoco as m
import numpy as np

from sim import feed_dock as dock
from sim import feed_dock_trial as plant
from sim import feed_strip as strip
from sim import feed_tail as tail
from sim import nero_index as idx


def build(case, separate):
    strip.expected(case)
    if type(separate) is not bool:
        raise ValueError("layout")
    spec = idx.spec()
    spec.delete(spec.body("feed_000"))
    rack = spec.body("receiver_rack")
    for lane, y in zip(idx.LANES, idx.OFFSETS, strict=True):
        parts = list(dock.spans(lane))
        length = sum(p[2] for p in parts)
        for i, (x, z, w, a) in enumerate(parts):
            plant.plate(rack, f"grade_{lane}_{i}", x, y, z, w, a, 132 * w / length)
        support = spec.worldbody.add_body(name="stand_" + lane) if separate else spec.worldbody
        end = tail.outlet(lane)
        h = tail.level(lane)
        plant.plate(support, "fixed_" + lane, (dock.ENTRY + end) / 2, 0, h, end - dock.ENTRY, 0, 0)
        for zone, body, start, stop, cy, cz, half in (
            ("deck", rack, 0.11, tail.DOCK, y, h / 2, abs(h) / 2 + 0.02),
            ("exit", rack, tail.DOCK - 0.1, tail.DOCK, y, h, 0.02),
            ("entry", support, dock.ENTRY, dock.ENTRY + 0.1, 0, h, 0.02),
            ("slot", support, dock.ENTRY, dock.ENTRY + 0.86, 0, h, 0.02),
            ("full", support, dock.ENTRY, end, 0, h, 0.02),
        ):
            key = zone + "_" + lane
            body.add_site(
                name=key,
                type=m.mjtGeom.mjGEOM_BOX,
                pos=[(start + stop) / 2, cy, cz],
                size=[(stop - start) / 2 + 0.0001, 0.2701, half],
                rgba=[0, 0, 0, 0],
            )
            spec.add_sensor(name=key, type=m.mjtSensor.mjSENS_TOUCH, objtype=m.mjtObj.mjOBJ_SITE, objname=key)
    for i, lane in enumerate(case[0]):
        name = f"probe_{i}"
        box = spec.worldbody.add_body(name=name, pos=[dock.ENTRY + case[1], 0, tail.level(lane) + 0.0302])
        box.add_freejoint(name=name + "_free")
        box.add_geom(
            name=name,
            type=m.mjtGeom.mjGEOM_BOX,
            size=[0.03] * 3,
            mass=0.18,
            friction=[0.52, 0.003, 0.0001],
            priority=1,
            solref=[0.004, 1],
        )
    model = spec.compile()
    if model.njnt != 19 + len(case[0]) or model.nu != 17 or model.nsensordata != 55 or model.opt.timestep != 0.002:
        raise ValueError("assembly")
    for i, lane in enumerate(idx.LANES):
        owner = model.body("stand_" + lane).id if separate else 0
        if separate:
            np.testing.assert_array_equal(model.body_pos[owner], [0, 0, 0])
            np.testing.assert_array_equal(model.body_quat[owner], [1, 0, 0, 0])
            if model.body_parentid[owner] != 0 or model.body_jntnum[owner] != 0:
                raise ValueError("unfixed support")
        for prefix in ("fixed_", "mirror_fixed_"):
            if model.geom(prefix + lane).bodyid[0] != owner:
                raise ValueError("fused plate")
        for j, zone in enumerate(("deck", "exit", "entry", "slot", "full")):
            site = model.site(zone + "_" + lane)
            target = model.body("receiver_rack").id if j < 2 else owner
            sensor = 30 + 5 * i + j
            if (
                site.bodyid[0] != target
                or model.sensor_objid[sensor] != site.id
                or model.sensor_type[sensor] != m.mjtSensor.mjSENS_TOUCH
            ):
                raise ValueError("fused sensor")
    return model


def compare(case):
    shared = build(case, False)
    isolated = build(case, True)
    for key in (
        "qpos0",
        "jnt_range",
        "actuator_gainprm",
        "actuator_biasprm",
        "actuator_forcerange",
        "actuator_trnid",
        "body_mass",
    ):
        a, b = getattr(shared, key), getattr(isolated, key)
        if key == "body_mass":
            b = np.delete(b, [isolated.body("stand_" + lane).id for lane in idx.LANES])
        np.testing.assert_array_equal(a, b, err_msg=key)
    if (shared.ngeom, shared.nsite) != (isolated.ngeom, isolated.nsite):
        raise ValueError("changed geometry count")
    for i in range(shared.ngeom):
        a = shared.geom(i)
        if not a.name:
            continue
        b = isolated.geom(a.name)
        for attr in (
            "type",
            "pos",
            "quat",
            "size",
            "friction",
            "priority",
            "solref",
            "solimp",
            "contype",
            "conaffinity",
        ):
            np.testing.assert_array_equal(getattr(a, attr), getattr(b, attr), err_msg=a.name)
    for i in range(shared.nsite):
        a = shared.site(i)
        b = isolated.site(a.name)
        for attr in ("pos", "quat", "size", "type"):
            np.testing.assert_array_equal(getattr(a, attr), getattr(b, attr), err_msg=a.name)
    ids = [isolated.geom("fixed_" + lane).bodyid[0] for lane in idx.LANES]
    return list(map(int, ids)), isolated.body_weldid[ids].tolist()
