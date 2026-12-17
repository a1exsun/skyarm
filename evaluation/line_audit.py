"""One verified pass. Keep per-item direct contacts for the deadline window and audit late arrivals to EOF."""

import copy
import pathlib

import numpy as np
import reader
import support_audit


def merge_depths(dest, rows):
    for r in rows:
        key = r["parcel"], r["geom"]
        if key not in dest:
            dest[key] = dict(r)
            continue
        target = dest[key]
        for value, stamp in (("peak_mm", "peak_s"), ("impact_n", "impact_s")):
            if r[value] > target[value]:
                target[value], target[stamp] = r[value], r[stamp]
        if target["first_excess_s"] is None:
            target["first_excess_s"] = r["first_excess_s"]
        target["excess_steps"] += r["excess_steps"]
        target["excess_s"] += r["excess_s"]


def merge_collisions(dest, rows):
    for kind, r in rows.items():
        target = dest.setdefault(kind, dict(dangerous=r["dangerous"], steps=0, max_fn=0.0, pairs={}))
        target["steps"] += r["steps"]
        target["max_fn"] = max(target["max_fn"], r["max_fn"])
        for key, pair in r["pairs"].items():
            entry = target["pairs"].setdefault(key, dict(first_t=pair["first_t"], steps=0, max_fn=0.0))
            entry["steps"] += pair["steps"]
            entry["max_fn"] = max(entry["max_fn"], pair["max_fn"])


def groups(pairs, parcel_ids):
    """Group contact indices once per slice, including both participants in box-box contacts."""
    hit = np.isin(pairs, parcel_ids)
    indices, cols = np.nonzero(hit)
    ids = pairs[indices, cols]
    order = np.argsort(ids, kind="stable")
    keys, starts = np.unique(ids[order], return_index=True)
    return dict(zip(keys, np.split(indices[order], starts[1:]), strict=True)) if len(keys) else {}


def package(static, manifest, events):
    # A reader-compatible array view without Package's eager load of all indexed segments.
    view = object.__new__(reader.Package)
    view.static, view.manifest, view.events = static, manifest, events
    view.dt = manifest["dt"]
    view.rows = {}
    view.segments = []
    return view


def validate_session(reg, ops, truth, partial):
    session = ops[0]
    order = [it["name"] for it in truth["items"]]
    cycles = [(o["kind"], o.get("item_seq")) for o in ops if o["kind"] in ("item_start", "item_end")]
    if (
        partial
        or len(order) != 30
        or reg.get("line") != "continuous30_v1"
        or any(reg.get(k) is not None for k in ("items", "segment", "plan_sha256", "segments"))
        or session.get("line") != reg["line"]
        or session.get("sim_kwargs", {}).get("line") != reg["line"]
        or session.get("prior_codes") != []
        or reg.get("order") != order
        or [p["name"] for p in session.get("parcels", [])] != order
        or cycles != [(kind, i) for i in range(1, 31) for kind in ("item_start", "item_end")]
    ):
        raise ValueError("line requires one fresh session with 30 ordered cycles")


def checked_result(result, rows):
    if not (
        result.get("ok")
        and result.get("physics_benchmark") == "pass"
        and rows >= 2
        and result.get("steps_replayed") == rows - 1
        and result.get("summary", {}).get("steps") == rows
    ):
        raise ValueError(f"continuous verification failed: {result.get('problems', [])[:3]}")


class Line:
    def __init__(self, api, batch, info, truth, model):
        self.api, self.batch, self.info, self.truth, self.m = api, pathlib.Path(batch), info, truth, model
        self.reg = info["register"]
        self.pkg = package(reader.load_npz(self.batch / "telemetry/static.npz"), info["manifest"], info["events"])
        self.dt = self.pkg.dt
        self.S = 0
        self.clock = []
        self.previous = None
        self.frames_tail = None
        self.dec = [o for o in info["ops"] if o["kind"] == "decode"]
        self.checked = []
        self.ids = {model.geom(it["name"]).id: it for it in truth["items"]}
        self.windows = {}
        self.results = {}
        self.starts = {}
        self.depths = {}
        self.collisions = {}
        self.problems = set()
        self.tail = {}
        self.stops = {}
        self.cycles = {}
        self.start_events = [
            (e["step"], e["data"].get("item_seq"))
            for e in self.pkg.events
            if e["kind"] == "mode" and e["data"].get("item") == "start"
        ]
        self.support = self.reg.get("support", False)
        self.floor = {model.geom(f"bin_{k}_floor").id: k for k in "ABCDQ"}
        for g in self.floor:
            if model.geom_size[g, 0] != 9.0 or g not in self.pkg.static["belt_geom"]:
                raise ValueError("not a continuous 18 m outlet drive")
        for name in ("bin_C_bridge_a", "bin_C_bridge_b", "bin_Q_bridge"):
            if model.geom(name).id not in self.pkg.static["belt_geom"]:
                raise ValueError("missing outlet bridge")

    def frames(self, s):
        keys = (
            "step",
            "body_pos",
            "body_quat",
            "cam_pos",
            "cam_quat",
            "ctrl_pre",
            "surfacevel_pre",
            "ckpt_step",
            "ckpt_state",
        )
        frames = [o for o in self.dec if s["step"][0] <= o["step"] <= s["step"][-1]]
        part = {k: s[k] for k in keys}
        if self.frames_tail is not None and (frames or not len(s["ckpt_step"])):
            part = {k: np.concatenate([self.frames_tail[k], v]) for k, v in part.items()}
        if frames:
            pkg = copy.copy(self.pkg)
            pkg.rows = part
            pkg.segments = [part]
            validator = self.api.Frames(self.batch, pkg, copy.deepcopy(self.m), self.truth)
            try:
                self.checked.extend(validator.check(o) for o in frames)
            finally:
                for renderer in validator.renderers.values():
                    renderer.close()
        start = int(part["ckpt_step"][-1] - part["step"][0])
        self.frames_tail = {k: v[-1 if k.startswith("ckpt_") else start :].copy() for k, v in part.items()}

    def consume(self, s):
        if int(s["step"][0]) != self.S:
            raise ValueError("line discontinuity")
        self.frames(s)
        self.clock.append({k: s[k].copy() for k in ("step", "t_sim", "t_wall_ns")})
        self.S += len(s["step"])
        view = copy.copy(self.pkg)
        # First contact of a new segment acts on the last pose of the previous segment.
        rows = {k: s[k] for k in ("step", "body_pos", "body_quat", "ctrl_pre")}
        counts = s["contact_n_pre"]
        if self.previous is not None:
            rows = {k: np.concatenate([self.previous[k], v]) for k, v in rows.items()}
            counts = np.r_[np.int32(0), counts]
        self.previous = {k: v[-1:].copy() for k, v in rows.items()}
        view.rows = rows
        view.segments = [dict(s, contact_n_pre=counts)]
        ph = self.api.Physics(view, self.m)
        self.last = ph
        self.drive = s["surfacevel_pre"][-(ph.S - 1) :] if ph.S > 1 else s["surfacevel_pre"][:0]
        merge_depths(self.depths, ph.contact_depths())
        merge_collisions(self.collisions, ph.collisions(set()))
        if self.support:
            stage = np.array([n.startswith("support_") for n in ph.gname])
            fork = np.array([n in support_audit.FORKS for n in ph.gname])
            for a, b in (ph.c_geom.T, ph.c_geom.T[::-1]):
                if np.any(stage[a] & (~fork[a] | (ph.gzone[b] != ph.zones["parcel"]))):
                    self.problems.add("forbidden support contact")
        lookup = groups(ph.c_geom, list(self.ids))
        normals = s["contact_normal"]
        for g, it in self.ids.items():
            idx = lookup.get(g, np.empty(0, int))
            if len(idx) and s["contact_friction"][idx, 0].max() > it["friction"] + 1e-6:
                self.problems.add(f"{it['name']}: friction exceeds declaration")
            self.parcel(ph, g, it, idx, normals, rows)
        for step, seq in self.start_events:
            if ph.steps[0] <= step < ph.steps[-1]:
                at = [name for name, t in self.stops.items() if np.any((t <= step) & (t >= step - 50))]
                self.cycles[seq] = at[0] if len(at) == 1 else None

    def parcel(self, ph, g, it, idx, normals, rows):
        name = it["name"]
        pairs = ph.c_geom[idx]
        other = np.where(pairs[:, 0] == g, pairs[:, 1], pairs[:, 0])
        steps = ph.steps[ph.c_row[idx]]
        stop = other == ph.end_stop
        old = self.stops.get(name, np.empty(0, int))
        self.stops[name] = np.r_[old[old >= int(ph.steps[0]) - 50], steps[stop]]
        zone = ph.gzone[other]
        active = stop | ph.is_robot[other]
        if name not in self.starts and active.any():
            self.starts[name] = int(steps[active][0])
            self.windows[name] = []
        start = self.starts.get(name)
        until = (start + round(self.api.RULES["item_timeout_s"] / self.dt)) if start is not None else None
        if np.any(zone == ph.zones["floor"]):
            self.problems.add(f"{name}: floor contact")
        if start is None or len(steps) and steps[0] < start:
            before = np.ones(len(idx), bool) if start is None else steps < start
            if np.any(before & (zone != ph.zones["conveyor"])):
                self.problems.add(f"{name}: support outside infeed before availability")
        # Keep monitoring all outlet lanes, including after the item deadline.
        signed = np.where(pairs[:, 1] == g, 1.0, -1.0) * normals[idx, 2]
        floor = np.isin(other, list(self.floor))
        force = ph.c_fn[idx]
        outlet = zone >= ph.zones["outlet:A"]
        routed = ph.zones["outlet:" + it["expected"]]
        if until is not None:
            late = (steps > until) & (force > it["mass"] * 9.81 * 0.05)
            if np.any(late & (zone != routed)):
                self.problems.add(f"{name}: late wrong contact")
        self.final_support(ph, name, it, idx, other, force, signed, floor)
        if name not in self.windows:
            return
        lo = max(0, start - int(ph.steps[0]))
        hi = min(len(ph.steps) - 1, until - int(ph.steps[0]) + 1)
        if hi > lo:
            use = (steps >= start) & (steps <= until)
            # Preserve wrong-lane brushes. Only upward normals on real transfer surfaces bear weight.
            surface = np.array([n.startswith("outlet_") or "_bridge" in n or n.endswith("_floor") for n in ph.gname])
            applied = np.where(outlet & (zone == routed), force * np.maximum(0, signed) * surface[other], force)
            self.windows[name].append((rows, lo, hi, steps[use], pairs[use], applied[use], normals[idx[use]]))
        if ph.steps[-1] > until:
            self.close_item(name, it, ph)

    def final_support(self, ph, name, it, idx, other, force, signed, floor):
        n = ph.S - 1
        own = ph.gzone[other] == ph.zones["outlet:" + it["expected"]]
        valid = own & floor & (signed > 0.95)
        upward = np.bincount(ph.c_row[idx[valid]], weights=force[valid] * signed[valid], minlength=n)
        good = upward >= it["mass"] * 9.81 * 0.5
        good[ph.c_row[idx[~own & (force > it["mass"] * 9.81 * 0.05)]]] = False
        if good.any():
            geom = self.m.geom("bin_" + it["expected"] + "_floor").id
            belt = list(self.pkg.static["belt_geom"]).index(geom)
            good &= self.drive[:, belt, 0] == 0
            body = self.m.body(name).id
            pos = ph.pkg.rows["body_pos"][:, body].astype(float)
            quat = ph.pkg.rows["body_quat"][:, body].astype(float)
            quat /= np.linalg.norm(quat, axis=1, keepdims=True)
            good &= np.linalg.norm(np.diff(pos, axis=0), axis=1) < self.api.RULES["vz_max"] * self.dt
            good &= np.abs((quat[1:] * quat[:-1]).sum(1)) > np.cos(self.api.RULES["omega_max"] * self.dt / 2)
        bad = np.flatnonzero(~good)
        self.tail[name] = n - int(bad[-1]) - 1 if len(bad) else self.tail.get(name, 0) + n

    def close_item(self, name, it, ph):
        pieces = self.windows.pop(name)
        if not pieces:
            return
        local = copy.copy(ph)
        view = copy.copy(self.pkg)
        local.pkg = view
        start = self.starts[name]
        view.rows = {
            k: np.concatenate([rows[k][lo:hi] for rows, lo, hi, *_ in pieces])
            for k in ("step", "body_pos", "body_quat")
        }
        view.rows["ctrl_pre"] = np.concatenate(
            [rows["ctrl_pre"][lo + (i > 0) : hi + 1] for i, (rows, lo, hi, *_) in enumerate(pieces)]
        )
        local.steps = view.rows["step"]
        local.S = len(local.steps)
        local.c_row, local.c_geom, local.c_fn, local.c_normal = [
            np.concatenate([p[i] for p in pieces]) for i in range(3, 7)
        ]
        local.c_row -= start
        f = local.parcel(name)
        result = self.api.judge(local, f, it, local.S - 1)
        if self.support:
            result["support"] = support_audit.audit(local, f, it, result, local.S - 1, self.depths.values())
        self.results[name] = result

    def finish(self, verified):
        checked_result(verified, self.S)
        if len(self.checked) != len(self.dec):
            raise ValueError("missing scan frame in stream")
        if self.S * self.dt > self.api.RULES["batch_timeout_s"] + self.dt:
            self.problems.add("continuous batch timeout")
        for it in self.ids.values():
            name = it["name"]
            if name in self.windows:
                self.close_item(name, it, self.last)
            if name in self.results:
                self.results[name]["terminal_lane_s"] = self.tail[name] * self.dt
        if self.cycles != dict(enumerate(self.reg["order"], 1)):
            self.problems.add("item cycles lack ordered stop contacts")
        self.pkg.rows = {k: np.concatenate([s[k] for s in self.clock]) for k in self.clock[0]}
        self.steps = self.pkg.rows["step"]
        return self

    def t(self, i):
        return float(self.steps[i] * self.dt)
