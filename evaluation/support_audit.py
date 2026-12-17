"""Independent checks for the optional moving fork fixture. No controller or sensor input."""

import copy

import mujoco
import numpy as np
from recorder import STATE_SPEC, contact_forces

FORKS = ("support_fork_a", "support_fork_b")
RULES = {
    "travel_m": [[-0.10, 0.06], [-0.005, 0.465], [-0.003, 0.105]],
    "force_limit_n": [110, 110, 150],
    "approach_m_s": 0.05,
    "lift_m": 0.02,
    "stable_s": 0.5,
    "model": "support_stage/v2",
    "spread_m": [0.0, 0.051],
    "spread_force_n": 40,
    "spread_tolerance_m": 0.0004,
    "thin_m": 0.026,
    "center_tolerance_m": 0.001,
    "yaw_tolerance_rad": 0.002,
    "preload_s": 0.050,
    "each_mg": 0.08,
    "both_mg": 0.65,
    "detached_s": 0.5,
    "cut_samples": 5,
    "sealed_loss_s": 0.05,
    "rise_m": 0.10,
    "belt_z": 0.75,
    "vacuum_n": 55000 * np.pi * 0.02**2,
}


def configuration(enabled, *records, explicit=False):
    """Only a legacy forkless record may omit the switch. Integers are never booleans."""
    return type(enabled) is bool and all(
        isinstance(r, dict) and r.get("support", None if explicit else False) is enabled for r in records
    )


def model_errors(m, enabled):
    """Resolve the option from compiled geometry rather than a station claim."""
    present = any(m.geom(i).name.startswith("support_") for i in range(m.ngeom))
    if present != enabled:
        return ["registered support option differs from compiled geometry"]
    if not enabled:
        return []
    try:
        stage = m.body("support_stage").id
        if m.geom_bodyid[m.geom("support_bar").id] != stage:
            return ["invalid support bar"]
        axes = [
            ("support_" + axis, stage, np.eye(3)[i], RULES["travel_m"][i], RULES["force_limit_n"][i])
            for i, axis in enumerate("xyz")
        ]
        for side, sign in (("a", -1), ("b", 1)):
            slide = m.body("support_slide_" + side).id
            blade = "support_fork_" + side
            g, site, sensor = m.geom(blade).id, m.site(blade).id, m.sensor("support_load_" + side).id
            if (
                m.body_parentid[slide] != stage
                or m.geom_bodyid[g] != slide
                or m.site_bodyid[site] != slide
                or m.sensor_type[sensor] != mujoco.mjtSensor.mjSENS_TOUCH
                or m.sensor_objtype[sensor] != mujoco.mjtObj.mjOBJ_SITE
                or m.sensor_objid[sensor] != site
                or not np.array_equal(m.site_pos[site], m.geom_pos[g])
                or not np.all(m.site_size[site] >= m.geom_size[g])
            ):
                return [f"invalid fork or touch site {side}"]
            axes.append(("support_spread_" + side, slide, [sign, 0, 0], RULES["spread_m"], RULES["spread_force_n"]))
        for name, owner, axis, travel, force in axes:
            j, a, s = m.joint(name).id, m.actuator(name).id, m.sensor(name + "_pos").id
            if (
                m.jnt_type[j] != mujoco.mjtJoint.mjJNT_SLIDE
                or m.jnt_bodyid[j] != owner
                or not m.jnt_limited[j]
                or m.actuator_trntype[a] != mujoco.mjtTrn.mjTRN_JOINT
                or m.actuator_trnid[a, 0] != j
                or not np.array_equal(m.jnt_axis[j], axis)
                or not np.array_equal(m.jnt_range[j], travel)
                or not np.array_equal(m.actuator_forcerange[a], [-force, force])
                or not m.actuator_forcelimited[a]
                or not m.actuator_ctrllimited[a]
                or not np.array_equal(m.actuator_ctrlrange[a], travel)
                or m.sensor_type[s] != mujoco.mjtSensor.mjSENS_JOINTPOS
                or m.sensor_objtype[s] != mujoco.mjtObj.mjOBJ_JOINT
                or m.sensor_objid[s] != j
            ):
                return [f"invalid force-limited slide {name}"]
    except KeyError:
        return ["incomplete support model"]
    return []


def replay_contacts(pkg, model):
    """Only after strict_verify. Reproduce recorded contact facts, which pose equality alone does not validate."""
    m = copy.deepcopy(model)
    if (
        [m.geom(i).name for i in range(m.ngeom)] != pkg.static["geom_name"].tolist()
        or [m.body(i).name for i in range(m.nbody)] != pkg.static["body_name"].tolist()
        or not np.array_equal(m.geom_bodyid, pkg.static["geom_bodyid"])
    ):
        return ["support geometry names differ from reference"]
    d = mujoco.MjData(m)
    mujoco.mj_setState(m, d, pkg.segments[0]["ckpt_state"][0], STATE_SPEC)  # policy: allow B2 audit -- private replay
    m.flg_surfacevel = 1
    k = 0
    for seg in pkg.segments:
        offset = 0
        for i, n in enumerate(seg["contact_n_pre"]):
            if k:
                d.ctrl[:] = seg["ctrl_pre"][i]
                m.geom_surfacevel[pkg.static["belt_geom"]] = seg["surfacevel_pre"][i]
                mujoco.mj_step(m, d)
            if n != d.ncon:
                return [f"contact count differs at step {k}"]
            if n:
                c = d.contact
                fields = {
                    "geom": c.geom,
                    "normal": c.frame[:, :3],
                    "dist": c.dist,
                    "pos": c.pos,
                    "force": contact_forces(m, d, c),
                    "friction": c.friction,
                }
                for key, values in fields.items():
                    actual = seg["contact_" + key][offset : offset + n]
                    if not np.array_equal(values.astype(actual.dtype), actual):
                        return [f"contact {key} differs at step {k}"]
            offset += int(n)
            k += 1
    return []


def loads(rows, pairs, normals, forces, parcel, forks, count):
    """MuJoCo's normal points from geom 1 to geom 2. Never count side or underside compression as lift."""
    result = np.zeros((count, 2))
    for i, g in enumerate(forks):
        sign = ((pairs[:, 1] == parcel) & (pairs[:, 0] == g)).astype(int) - (
            (pairs[:, 0] == parcel) & (pairs[:, 1] == g)
        )
        nz = sign * normals[:, 2]
        np.add.at(result[:, i], rows, np.where(nz >= 0.95, nz * forces, 0))
    return result


def first(mask, start=0):
    hits = np.flatnonzero(mask[start:])
    return int(hits[0]) + start if len(hits) else None


def evaluate(
    *,
    dt,
    weight,
    load,
    contact,
    rims,
    pull,
    over,
    height,
    relative_z,
    fault,
    markers,
    outcome,
    fork_contact=None,
    bad_contact=False,
    penetration=False,
):
    """All arrays are on the pre-step pose clock. FaultHook runs after step k; contact pose k-1,
    applied vacuum controls k+1 (array index k). Markers only corroborate the physical transition."""
    reasons = []
    report = {"reasons": reasons, "ok": False}
    count = len(height)
    if (
        not count
        or load.shape != (count, 2)
        or pull.shape != (count, 4)
        or any(a.shape != (count,) or a.dtype != bool for a in (contact, rims, over))
        or height.shape != (count,)
        or relative_z.shape != (count,)
        or dt != 0.002
        or not np.isfinite(weight)
        or not weight > 0
        or not all(np.isfinite(x).all() for x in (load, pull, height, relative_z))
        or (load < 0).any()
        or load[~contact].any()
        or (pull < 0).any()
        or (pull > RULES["vacuum_n"] + 1e-8).any()
        or (fault is not None and fault.get("rise_m") != RULES["rise_m"])
    ):
        reasons.append("invalid_support_trace")
        return report
    if fork_contact is not None and (
        fork_contact.shape != (count, 2)
        or fork_contact.dtype != bool
        or load[~fork_contact].any()
        or not np.array_equal(contact, fork_contact.any(axis=1))
    ):
        reasons.append("invalid_fork_contacts")
        return report
    if bad_contact:
        reasons.append("forbidden_support_contact")
    if penetration:
        reasons.append("penetration_limit")
    if outcome["drops"] or outcome["straddles"]:
        reasons.append("drop_or_straddle")
    total = load.sum(axis=1)
    bearing = (load.min(axis=1) >= weight * RULES["each_mg"]) & (total >= weight * RULES["both_mg"])
    pre = round(RULES["preload_s"] / dt)
    hit = first(contact)
    if hit is None:
        reasons.append("no_fork_contact")
        return report
    report.update(
        first_s=hit * dt,
        approach_m_s=float((relative_z[hit] - relative_z[max(hit - 1, 0)]) / dt),
        peak_n=float(total.max()),
        impulse_ns=float(total.sum() * dt),
    )
    # A fall onto the fixture cannot become a controlled handoff by settling later.
    if report["approach_m_s"] < -RULES["approach_m_s"] or np.any(~contact[hit : np.flatnonzero(contact)[-1] + 1]):
        reasons.append("impact_or_recontact")
    for i, side in enumerate("ab"):
        on = load[:, i] > 0
        hits = np.flatnonzero(on)
        if len(hits):
            gaps = np.flatnonzero(~on[hits[0] : hits[-1] + 1]) + hits[0]
            report["fork_" + side] = {
                "first_s": float(hits[0] * dt),
                "last_s": float(hits[-1] * dt),
                "load_gap_steps": len(gaps),
                "first_load_gap_s": float(gaps[0] * dt) if len(gaps) else None,
            }
            if len(gaps):
                reasons.append("fork_reload_" + side)
            if fork_contact is not None:
                direct = np.flatnonzero(fork_contact[:, i])
                missing = np.flatnonzero(~fork_contact[direct[0] : direct[-1] + 1, i]) + direct[0]
                report["fork_" + side].update(
                    contact_gap_steps=len(missing), first_contact_gap_s=float(missing[0] * dt) if len(missing) else None
                )
                if len(missing):
                    reasons.append("fork_recontact_" + side)
    rise = first(over & rims & (height > RULES["rise_m"]))
    if rise is None or rise < pre or not bearing[rise - pre : rise + 1].all():
        reasons.append("no_preload_before_rise")
        return report
    report["rise_s"] = rise * dt
    report["preload_min_n"] = float(total[rise - pre + 1 : rise + 1].min())
    report["preload_each_min_n"] = load[rise - pre + 1 : rise + 1].min(axis=0).tolist()
    lost = first(~bearing, rise)
    if lost is not None and bearing[lost:].any():
        reasons.append("reload_after_loss")
    if not fault:
        clear = first(~contact, rise)
        if (
            clear is None
            or not rims[rise : clear + 1].all()
            or not (pull[rise : clear + 1] >= 0.5 * RULES["vacuum_n"]).all()
        ):
            reasons.append("uncontrolled_fork_exit")
        if markers:
            reasons.append("unexpected_fault")
        report["ok"] = not reasons
        return report
    k = rise + 1
    if k >= len(pull) or not (pull[rise] >= 0.8 * RULES["vacuum_n"]).all():
        reasons.append("no_initial_suction")
        return report
    if fault["kind"] == "leak":
        if fault.get("leak_extra") != 400.0 or np.any(pull[k] != 0):
            reasons.append("missing_leak_transition")
    elif fault["kind"] == "air_cut":
        n = RULES["cut_samples"]
        decay = pull[rise : k + n - 1] * (1 - dt * RULES["sealed_loss_s"])
        if k + n > len(pull) or not np.allclose(pull[k : k + n], decay, rtol=1e-8, atol=1e-9):
            reasons.append("missing_supply_cut_decay")
    else:
        reasons.append("unknown_fault")
    detach = first(~rims, k)
    loss = first((pull == 0).all(axis=1), k)
    if detach is None or loss is None or loss >= detach or (pull[loss:detach] != 0).any():
        reasons.append("no_vacuum_loss")
        return report
    # The hook resets its timer on any rim contact, including a lip brushing during vent.
    # The fork load must remain continuous through all such intervals.
    gap = round(RULES["detached_s"] / dt)
    initial = detach
    while (touch := first(rims, detach)) is not None and touch <= detach + gap:
        detach = first(~rims, touch)
        if detach is None:
            reasons.append("no_independent_regrasp")
            return report
    restore = detach + gap
    rejoin = first(rims, detach)
    if rejoin is None or rejoin <= restore or pull[initial:rejoin].any():
        reasons.append("no_independent_regrasp")
        return report
    if markers not in ([(k, fault["kind"]), (restore + 1, "restore")], [(k, fault["kind"]), (restore + 2, "restore")]):
        reasons.append("missing_or_mistimed_injection")
    grip = first(rims & (pull >= 0.5 * RULES["vacuum_n"]).all(axis=1), rejoin)
    if grip is None or not bearing[rise : grip + 1].all():
        reasons.append("lost_support_before_regrasp")
        return report
    report.update(
        injection_s=k * dt,
        zero_pull_s=loss * dt,
        detached_s=detach * dt,
        restore_s=markers[-1][0] * dt if markers and markers[-1][1] == "restore" else None,
        regrasp_s=grip * dt,
        minimum_mg=float(total[rise : grip + 1].min() / weight),
        minimum_each_n=load[rise : grip + 1].min(axis=0).tolist(),
    )
    clear = first(~contact, grip)
    report["clear_s"] = clear * dt if clear is not None else None
    lifted = first(height >= height[grip] + RULES["lift_m"], grip)
    if (
        clear is None
        or lifted is None
        or not rims[grip : max(lifted, clear) + 1].all()
        or not (pull[grip : max(lifted, clear) + 1] >= 0.5 * RULES["vacuum_n"]).all()
        or outcome.get("stable_s", 0) < RULES["stable_s"]
        or any(e["outlet"] != "Q" for e in outcome["entries"] + outcome["brushes"])
        or outcome.get("final_outlet") != "Q"
        or (outcome.get("released_t") or 0) <= max(clear, lifted) * dt
        or not any(e["outlet"] == "Q" and e["t0"] > max(clear, lifted) * dt for e in outcome["entries"])
    ):
        reasons.append("no_lift_then_quarantine")
    report["ok"] = not reasons
    return report


def spread_errors(size, controls, positions):
    """Check the actual child displacement from body poses, not slide telemetry."""
    length, width, height = size
    thin = height < RULES["thin_m"]
    target = RULES["spread_m"][int(thin)]
    errors = []
    if thin and length / 2 - width * 0.05 - 0.0014 < 0.037 + target + 0.005:
        errors.append("thin_fork_clearance")
    if (
        controls.ndim != 2
        or controls.shape[1] != 2
        or len(controls) == 0
        or controls.shape != positions.shape
        or not np.allclose(controls, target, atol=1e-9, rtol=0)
        or not np.allclose(positions, target, atol=RULES["spread_tolerance_m"], rtol=0)
    ):
        errors.append("spread_during_contact")
    return errors


def thin_alignment(cups, center):
    """Use the two opposing pairs of bellows origins to recover the tool x axis."""
    axis = cups[:2, :2].mean(0) - cups[2:, :2].mean(0)
    yaw = float(np.arctan2(axis[1], axis[0]))
    offset = float(cups[:, 0].mean() - center[0])
    return offset, yaw, bool(abs(offset) <= RULES["center_tolerance_m"] and abs(yaw) <= RULES["yaw_tolerance_rad"])


def audit(ph, f, it, outcome, horizon, depths):
    """Use direct contacts only. Loads transmitted through boxes or the carriage do not qualify."""
    m = ph.m
    name = it["name"]
    parcel = m.geom(name).id
    forks = [m.geom(n).id for n in FORKS]
    stage = m.body("support_stage").id
    count = horizon + 1
    idx = (ph.c_geom == parcel).any(axis=1) & (ph.c_row < count)
    pairs = ph.c_geom[idx]
    other = np.where(pairs[:, 0] == parcel, pairs[:, 1], pairs[:, 0])
    rows = ph.c_row[idx]
    fork_contact = np.zeros((count, 2), bool)
    for i, g in enumerate(forks):
        fork_contact[rows[other == g], i] = True
    contact = fork_contact.any(axis=1)
    rims = np.zeros(count, bool)
    rim_ids = [i for i, n in enumerate(ph.gname) if n.startswith("left_cup") and "_rim" in n]
    rims[rows[np.isin(other, rim_ids)]] = True
    load = loads(rows, pairs, ph.c_normal[idx], ph.c_fn[idx], parcel, forks, count)
    acts = [m.actuator(f"left_cup{i}_vacuum").id for i in range(4)]
    pull = ph.pkg.rows["ctrl_pre"][1 : count + 1, acts]
    x, y, z = f["pos"][:count].T
    over = (-1.90 < x) & (x < 0.10) & (np.abs(y) < 0.215)
    height = z - m.geom_size[parcel, 2] - RULES["belt_z"]
    relative_z = z - ph.pkg.rows["body_pos"][:count, stage, 2]
    markers = [
        (e["step"], e["data"].get("phase"))
        for e in ph.pkg.events
        if e["kind"] == "mode" and e["data"].get("support_fault") == name
    ]
    slides = [m.body("support_slide_" + side).id for side in "ab"]
    bad = False
    for left, right in (ph.c_geom.T, ph.c_geom.T[::-1]):
        mask = np.isin(m.geom_bodyid[left], [stage, *slides])
        bad |= bool(np.any(mask & (~np.isin(left, forks) | (ph.gzone[right] != ph.zones["parcel"]))))
    fault = it.get("fault")
    if (f"fault_{fault.get('kind')}" if fault else None) != (it["kind"] if it["kind"].startswith("fault_") else None):
        return {"ok": False, "reasons": ["inconsistent_fault_spec"]}
    report = evaluate(
        dt=ph.dt,
        weight=f["W"],
        load=load,
        contact=contact,
        fork_contact=fork_contact,
        rims=rims,
        pull=pull,
        over=over,
        height=height,
        relative_z=relative_z,
        fault=fault,
        markers=markers,
        outcome=outcome,
        bad_contact=bad,
        penetration=any(d["parcel"] == name and d["excess_steps"] for d in depths),
    )

    direct = np.flatnonzero(contact)
    if len(direct):
        active = slice(direct[0], direct[-1] + 1)
        targets = [m.actuator("support_spread_" + side).id for side in "ab"]
        controls = ph.pkg.rows["ctrl_pre"][1 : count + 1][active, targets]
        body_pos = ph.pkg.rows["body_pos"]
        positions = (body_pos[active, slides, 0] - body_pos[active, stage, 0, None]) * [-1.0, 1.0]
        if it["size"][2] < RULES["thin_m"]:
            cups = [m.body(f"left_cup{i}").id for i in range(4)]
            offset, yaw, aligned = thin_alignment(body_pos[direct[0], cups], f["pos"][direct[0]])
            report.update(thin_offset_x_m=offset, thin_yaw_rad=yaw)
            if not aligned:
                report["reasons"].append("thin_requires_center_and_zero_yaw")
        report["spread_min_m"] = positions.min(axis=0).tolist()
        report["spread_max_m"] = positions.max(axis=0).tolist()
        report["reasons"].extend(spread_errors(it["size"], controls, positions))
        report["ok"] = not report["reasons"]
    return report
