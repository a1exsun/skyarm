"""Live trajectory recorder for the parcel cell (docs/architecture/0001-parcel-cell.md section 9).

Attach with sim.add_step_callback(rec.on_step, every=1); the callback must run right after mj_step and before any
controller, PLC or belt write, so d.ctrl and geom_surfacevel are the values that step actually used.
The recorder never writes to the live MjData: poses and cameras are recomputed on a private MjData from qpos.
Field semantics and package layout: telemetry/README.md.
"""

import hashlib
import json
import os
import pathlib
import platform
import queue
import re
import shutil
import subprocess
import threading
import time
import xml.etree.ElementTree as ET
from array import array

import mujoco
import numpy as np

FORMAT = "skyarm-telemetry"
VERSION = 1
STATE_SPEC = int(mujoco.mjtState.mjSTATE_INTEGRATION)
EVENT_KINDS = {
    "command",
    "receipt",
    "decode",
    "belt",
    "grip",
    "vacuum",
    "drop",
    "safe_stop",
    "recheck",
    "item_done",
    "timeout",
    "mode",
}
ZERO_HASH = "0" * 64
CONTACT_FIELDS = (
    ("contact_geom", (0, 2), np.int32),
    ("contact_pos", (0, 3), np.float32),
    ("contact_normal", (0, 3), np.float32),
    ("contact_dist", (0,), np.float32),
    ("contact_friction", (0, 5), np.float32),
    ("contact_force", (0, 6), np.float32),
)


def sha256_bytes(b: bytes) -> str:
    return hashlib.sha256(b).hexdigest()


def sha256_file(p) -> str:
    h = hashlib.sha256()
    with open(p, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def _atomic_write(path: pathlib.Path, write) -> None:
    tmp = path.with_name(path.name + ".tmp")
    f = open(tmp, "xb")
    try:
        with f:
            write(f)
            f.flush()
            os.fsync(f.fileno())
        os.replace(tmp, path)
    finally:
        tmp.unlink(missing_ok=True)


def _git(*args) -> str | None:
    try:
        return subprocess.run(
            ["git", *args], cwd=pathlib.Path(__file__).parent, capture_output=True, text=True, check=True
        ).stdout.strip()
    except (OSError, subprocess.CalledProcessError):
        return None


def _git_identity() -> dict:
    """Commit and dirty paths of the whole work tree; a missing commit or any dirty path rules out a frozen run."""
    st = _git("status", "--porcelain")
    paths = [x[3:] for x in st.splitlines()] if st else []
    return {"commit": _git("rev-parse", "HEAD"), "dirty": st is None or bool(paths), "dirty_paths": paths[:200]}


def _loadavg():
    return list(os.getloadavg()) if hasattr(os, "getloadavg") else None  # Windows has no load average


def _names(m, kind, n) -> np.ndarray:
    return np.array([mujoco.mj_id2name(m, kind, i) or "" for i in range(n)], dtype=np.str_)


def intrinsics(fovy_deg: float, w: int, h: int) -> list:
    """Pinhole K for a MuJoCo camera rendered at w x h (square pixels, principal point at the image centre)."""
    f = 0.5 * h / np.tan(np.radians(fovy_deg) / 2)
    return [[f, 0.0, w / 2], [0.0, f, h / 2], [0.0, 0.0, 1.0]]


def static_arrays(m, belt_ids) -> dict:
    """Static, version-locked geometry for offline readers (Blender, scorer). Plain arrays only, no pickle."""
    return {
        "body_name": _names(m, mujoco.mjtObj.mjOBJ_BODY, m.nbody),
        "body_parentid": m.body_parentid.copy(),
        "body_mocapid": m.body_mocapid.copy(),
        "geom_name": _names(m, mujoco.mjtObj.mjOBJ_GEOM, m.ngeom),
        "geom_type": m.geom_type.copy(),
        "geom_bodyid": m.geom_bodyid.copy(),
        "geom_size": m.geom_size.copy(),
        "geom_pos": m.geom_pos.copy(),
        "geom_quat": m.geom_quat.copy(),
        "geom_rgba": m.geom_rgba.copy(),
        "geom_dataid": m.geom_dataid.copy(),
        "geom_matid": m.geom_matid.copy(),
        "mesh_vertadr": m.mesh_vertadr.copy(),
        "mesh_vertnum": m.mesh_vertnum.copy(),
        "mesh_faceadr": m.mesh_faceadr.copy(),
        "mesh_facenum": m.mesh_facenum.copy(),
        "mesh_vert": m.mesh_vert.copy(),
        "mesh_face": m.mesh_face.copy(),
        "cam_name": _names(m, mujoco.mjtObj.mjOBJ_CAMERA, m.ncam),
        "cam_bodyid": m.cam_bodyid.copy(),
        "cam_mode": m.cam_mode.copy(),
        "cam_pos": m.cam_pos.copy(),
        "cam_quat": m.cam_quat.copy(),
        "cam_fovy": m.cam_fovy.copy(),
        "jnt_type": m.jnt_type.copy(),
        "jnt_bodyid": m.jnt_bodyid.copy(),
        "jnt_qposadr": m.jnt_qposadr.copy(),
        "sensor_name": _names(m, mujoco.mjtObj.mjOBJ_SENSOR, m.nsensor),
        "sensor_adr": m.sensor_adr.copy(),
        "sensor_dim": m.sensor_dim.copy(),
        "actuator_name": _names(m, mujoco.mjtObj.mjOBJ_ACTUATOR, m.nu),
        "geom_group": m.geom_group.copy(),
        "mat_name": _names(m, mujoco.mjtObj.mjOBJ_MATERIAL, m.nmat),
        "mat_rgba": m.mat_rgba.copy(),
        "mat_emission": m.mat_emission.copy(),
        "mat_texid": m.mat_texid.copy(),
        "mat_texrepeat": m.mat_texrepeat.copy(),
        "mat_texuniform": m.mat_texuniform.copy(),
        "tex_name": _names(m, mujoco.mjtObj.mjOBJ_TEXTURE, m.ntex),
        "tex_type": m.tex_type.copy(),
        "tex_width": m.tex_width.copy(),
        "tex_height": m.tex_height.copy(),
        "belt_geom": np.asarray(belt_ids, dtype=np.int32),
        "timestep": np.float64(m.opt.timestep),
    }


def contact_forces(m, d, c) -> np.ndarray:
    """Contact-frame forces of all active contacts, same values as mj_contactForce."""
    n = len(c.dim)
    f = np.zeros((n, 6))
    if m.opt.cone != mujoco.mjtCone.mjCONE_ELLIPTIC:
        for j in range(n):  # pyramidal needs MuJoCo's conversion
            mujoco.mj_contactForce(m, d, j, f[j])
        return f
    adr, dim = c.efc_address, c.dim  # elliptic: efc_force already holds the contact-frame force
    for k in range(int(dim.max())):
        sel = (adr >= 0) & (dim > k)
        f[sel, k] = d.efc_force[adr[sel] + k]
    return f


class Recorder:
    """Records one row per physics step into steps/NNNNN.npz segments written by a background thread.

    Row k: step, t_sim, t_wall_ns, qpos, body/camera world poses and belt_travel describe the state AFTER
    integration (t = k*dt). Fields ending in _pre (ctrl, surfacevel, sensors, contacts) are what drove step
    k-1 -> k and belong to t = (k-1)*dt, the instant collision and sensors were evaluated inside mj_step.
    """

    def __init__(
        self,
        m,
        d,
        out,
        *,
        belts=(),
        cameras=None,
        model_xml=None,
        asset_files=(),
        seed_sha256=None,
        clock="continuous",
        seg_steps=5000,
        ckpt_every_s=0.5,
    ):
        if clock not in ("continuous", "paused"):
            raise ValueError(f"clock must be continuous or paused, got {clock!r}")
        self.out = pathlib.Path(out)
        if self.out.exists() and any(self.out.iterdir()):
            raise FileExistsError(f"refusing to overwrite non-empty {self.out}")
        (self.out / "steps").mkdir(parents=True, exist_ok=True)
        self.m = m
        self.dt = float(m.opt.timestep)
        belts = tuple(belts)
        self.belt_ids = [m.geom(b).id for b in belts]
        self.seg_steps = int(seg_steps)
        if len(set(self.belt_ids)) != len(belts) or self.seg_steps < 1:
            raise ValueError("expected unique belts and a positive segment length")
        self.ckpt_every = max(1, round(ckpt_every_s / self.dt))
        self.clock = clock
        self.belt = "run"
        self.paused = False
        self._d2 = mujoco.MjData(m)  # private kinematics scratch: never touch the live d
        self._state = np.empty(mujoco.mj_stateSize(m, STATE_SPEC))
        self._cq = np.empty(4)
        self._travel = np.zeros(len(self.belt_ids))
        self._seg = 0
        self._hot_ns = array("Q")
        self._ckpts = []

        mujoco.mj_saveModel(m, str(self.out / "model.mjb"))
        static = static_arrays(m, self.belt_ids)
        _atomic_write(self.out / "static.npz", lambda f: np.savez_compressed(f, **static))
        cams = {}
        for i, name in enumerate(static["cam_name"]):
            wh = (cameras or {}).get(str(name))
            if wh is None and tuple(m.cam_resolution[i]) != (1, 1):
                wh = [int(x) for x in m.cam_resolution[i]]
            fovy = float(m.cam_fovy[i])
            cams[str(name)] = {"resolution": wh, "fovy_deg": fovy, "K": intrinsics(fovy, *wh) if wh else None}
        if model_xml is not None:  # Sim builds the scene with MjSpec, so this is XML text, kept for addressing
            _atomic_write(self.out / "model.xml", lambda f: f.write(model_xml.encode()))
        # meshes and label textures are copied in so the package replays and renders with nothing else on disk
        assets = {}
        for src in map(pathlib.Path, asset_files):
            if src.name in assets and sha256_file(src) != assets[src.name]["sha256"]:
                raise ValueError(f"two different assets named {src.name}: model.xml refers to files by name")
            (self.out / "assets").mkdir(exist_ok=True)
            shutil.copyfile(src, self.out / "assets" / src.name)
            h = sha256_file(self.out / "assets" / src.name)
            assets[src.name] = {"name": src.name, "source": str(src), "sha256": h, "bytes": src.stat().st_size}
        textures = {}
        if model_xml is not None:
            for t in ET.fromstring(model_xml).iter("texture"):
                if t.get("file"):
                    textures[t.get("name")] = re.split(r"[\\/]", t.get("file"))[-1]  # Windows or POSIX path
        missing = sorted(set(textures.values()) - set(assets))
        if missing:
            raise ValueError(f"model textures not among asset_files: {missing}")
        self.manifest = {
            "format": FORMAT,
            "version": VERSION,
            "complete": False,
            "git": _git_identity(),
            # bitwise replay holds only on this triple; physbench refuses to claim it anywhere else
            "platform": {
                "mujoco": mujoco.__version__,
                "system": platform.system(),
                "machine": platform.machine().lower(),
            },
            "packages": {"mujoco": mujoco.__version__, "numpy": np.__version__, "python": platform.python_version()},
            "machine": {
                "platform": f"{platform.system()} {platform.release()} {platform.machine()}",
                "ncpu": os.cpu_count(),
                "loadavg_start": _loadavg(),
            },
            "model": {
                "mjb_sha256": sha256_file(self.out / "model.mjb"),
                "static_sha256": sha256_file(self.out / "static.npz"),
                "xml_sha256": sha256_file(self.out / "model.xml") if model_xml is not None else None,
                "assets": [assets[k] for k in sorted(assets)],
                "textures": textures,
                "nq": m.nq,
                "nbody": m.nbody,
                "ncam": m.ncam,
                "nu": m.nu,
                "nsensordata": m.nsensordata,
                "flg_surfacevel": int(m.flg_surfacevel),
            },
            "seed_sha256": seed_sha256,
            "clock": clock,
            "dt": self.dt,
            "start_utc": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
            "belts": list(belts),
            "cameras": cams,
            "segment_steps": self.seg_steps,
            "checkpoint_every": self.ckpt_every,
            "state_spec": STATE_SPEC,
            "state_size": int(self._state.size),
        }
        self._write_manifest()

        self._events = open(self.out / "events.jsonl", "wb")
        self._ev_prev = ZERO_HASH
        self._ev_seq = 0
        self._idx_prev = ZERO_HASH
        # Bound uncompressed backlog. Backpressure counts against wall-clock validation like any other stall.
        self._q = queue.Queue(maxsize=2)
        self._qmax = 0
        self._werr = None
        self._wbytes = 0
        self._wsec = 0.0
        idx = open(self.out / "index.jsonl", "xb")
        self._writer = threading.Thread(target=self._write_loop, args=(idx,), name="telemetry-writer", daemon=True)
        self._writer.start()

        self.step = round(d.time / self.dt)
        self._new_buffers()
        nan = np.nan
        self._record(
            d, self._kinematics(m, d), ctrl=np.full(m.nu, nan), sv=np.full((len(self.belt_ids), 6), nan), sens=None
        )
        if not self._seg_ckpts:  # replay always starts from the first row
            self._seg_ckpts.append((self.step, self._state.copy()))

    # ---- hot path -------------------------------------------------------------------------------------------
    def on_step(self, m, d) -> None:
        if self._werr:
            raise RuntimeError(f"telemetry writer failed: {self._werr!r}")
        t0 = time.perf_counter_ns()
        # Keep the last row available to close(), even if the final segment is exactly full.
        if self._n == self.seg_steps:
            self._flush()
        self.step += 1
        sv = m.geom_surfacevel[self.belt_ids] if m.flg_surfacevel else np.zeros((len(self.belt_ids), 6))
        self._travel = self._travel + sv[:, 0] * self.dt
        self._record(d, self._kinematics(m, d), ctrl=d.ctrl, sv=sv, sens=d.sensordata)
        self._hot_ns.append(time.perf_counter_ns() - t0)

    def _kinematics(self, m, d):
        d2 = self._d2
        d2.qpos[:] = d.qpos  # policy: allow B2 audit -- private scratch MjData
        d2.mocap_pos[:] = d.mocap_pos  # policy: allow B2 audit -- private scratch MjData
        d2.mocap_quat[:] = d.mocap_quat  # policy: allow B2 audit -- private scratch MjData
        mujoco.mj_kinematics(m, d2)
        mujoco.mj_comPos(m, d2)  # needed by tracking camera modes
        mujoco.mj_camlight(m, d2)
        return d2

    def _record(self, d, kin, *, ctrl, sv, sens) -> None:
        m, b, i = self.m, self._buf, self._n
        b["step"][i] = self.step
        b["t_sim"][i] = d.time
        b["t_wall_ns"][i] = time.monotonic_ns()
        b["body_pos"][i] = kin.xpos
        b["body_quat"][i] = kin.xquat
        b["cam_pos"][i] = kin.cam_xpos
        for c in range(m.ncam):
            mujoco.mju_mat2Quat(self._cq, kin.cam_xmat[c])
            b["cam_quat"][i, c] = self._cq
        b["belt_travel"][i] = self._travel
        b["surfacevel_pre"][i] = sv
        b["ctrl_pre"][i] = ctrl
        b["sensor_pre"][i] = np.nan if sens is None else sens
        n = d.ncon if sens is not None else 0
        b["contact_n_pre"][i] = n
        if n:
            c = d.contact
            # the contact fields are views into d's arena: copy (and narrow) now, the next step overwrites them
            f32 = np.float32
            self._con.append(
                (
                    c.geom.astype(np.int32),
                    c.pos.astype(f32),
                    c.frame[:, :3].astype(f32),
                    c.dist.astype(f32),
                    c.friction.astype(f32),
                    contact_forces(m, d, c).astype(f32),
                )
            )
        mujoco.mj_getState(m, d, self._state, STATE_SPEC)  # kept every step so close() can checkpoint the last one
        if self.step % self.ckpt_every == 0:
            self._seg_ckpts.append((self.step, self._state.copy()))
        self._n += 1

    # ---- segments -------------------------------------------------------------------------------------------
    def _new_buffers(self) -> None:
        m, s, nb = self.m, self.seg_steps, len(self.belt_ids)
        self._buf = {
            "step": np.empty(s, np.int64),
            "t_sim": np.empty(s, np.float64),
            "t_wall_ns": np.empty(s, np.int64),
            "body_pos": np.empty((s, m.nbody, 3), np.float32),
            "body_quat": np.empty((s, m.nbody, 4), np.float32),
            "cam_pos": np.empty((s, m.ncam, 3), np.float32),
            "cam_quat": np.empty((s, m.ncam, 4), np.float32),
            "belt_travel": np.empty((s, nb), np.float64),
            "surfacevel_pre": np.empty((s, nb, 6), np.float64),
            "ctrl_pre": np.empty((s, m.nu), np.float64),
            "sensor_pre": np.empty((s, m.nsensordata), np.float32),
            "contact_n_pre": np.empty(s, np.int32),
        }
        self._n = 0
        self._con = []
        self._seg_ckpts = []

    def _flush(self) -> None:
        if not self._n:
            return
        arrs = {k: v[: self._n] for k, v in self._buf.items()}
        self._ckpts.extend(self._seg_ckpts)
        self._q.put((self._seg, arrs, self._con, self._seg_ckpts))  # concatenation happens on the writer thread
        self._qmax = max(self._qmax, self._q.qsize())
        self._seg += 1
        self._new_buffers()

    def _write_loop(self, idx) -> None:
        while (item := self._q.get()) is not None:
            if self._werr:
                continue
            try:
                seg, arrs, con, ckpts = item
                t = time.perf_counter()
                for j, (k, shape, dt) in enumerate(CONTACT_FIELDS):
                    arrs[k] = np.concatenate([c[j] for c in con]) if con else np.empty(shape, dt)
                arrs["ckpt_step"] = np.array([s for s, _ in ckpts], np.int64)
                arrs["ckpt_state"] = np.array([x for _, x in ckpts], np.float64).reshape(-1, self._state.size)
                rel = f"steps/{seg:05d}.npz"
                _atomic_write(self.out / rel, lambda f, a=arrs: np.savez_compressed(f, **a))
                rec = {
                    "seg": seg,
                    "file": rel,
                    "sha256": sha256_file(self.out / rel),
                    "first": int(arrs["step"][0]),
                    "last": int(arrs["step"][-1]),
                    "rows": len(arrs["step"]),
                    "prev": self._idx_prev,
                }
                line = json.dumps(rec, sort_keys=True).encode() + b"\n"
                idx.write(line)
                idx.flush()
                os.fsync(idx.fileno())
                self._idx_prev = sha256_bytes(line)
                self._wbytes += (self.out / rel).stat().st_size
                self._wsec += time.perf_counter() - t
            except Exception as e:  # surfaced on the next on_step so the batch cannot continue unrecorded
                self._werr = e
        try:
            idx.close()
        except OSError as e:
            self._werr = e

    # ---- events ---------------------------------------------------------------------------------------------
    def sink(self, step, t_sim, kind, fields) -> None:
        """Adapter for Sim.add_event_sink(fn): fn(step, t_sim, kind, fields)."""
        self.event(kind, step=step, t_sim=t_sim, **fields)

    def event(
        self,
        kind,
        *,
        arm=None,
        plan_id=None,
        phase_id=None,
        frame_id=None,
        belt=None,
        paused=None,
        data=None,
        step=None,
        t_sim=None,
    ) -> None:
        if kind not in EVENT_KINDS:
            raise ValueError(f"unknown event kind {kind!r}")
        if kind == "belt" and belt is None and data and "state" in data:
            belt = data["state"]
        step = self.step if step is None else int(step)
        if belt is not None:
            if belt not in ("run", "stopping", "stopped"):
                raise ValueError(f"bad belt state {belt!r}")
            self.belt = belt
        if paused is not None:
            self.paused = bool(paused)
        ev = {
            "v": VERSION,
            "seq": self._ev_seq,
            "step": step,
            "t_sim": step * self.dt if t_sim is None else float(t_sim),
            "t_wall_ns": time.monotonic_ns(),
            "clock": self.clock,
            "paused": self.paused,
            "belt": self.belt,
            "kind": kind,
            "arm": arm,
            "plan_id": plan_id,
            "phase_id": phase_id,
            "frame_id": frame_id,
            "data": data or {},
            "prev": self._ev_prev,
        }
        line = json.dumps(ev, ensure_ascii=False, sort_keys=True).encode() + b"\n"
        self._events.write(line)
        self._events.flush()
        self._ev_prev = sha256_bytes(line)
        self._ev_seq += 1

    # ---- close ----------------------------------------------------------------------------------------------
    def _write_manifest(self) -> None:
        body = json.dumps(self.manifest, indent=1, ensure_ascii=False).encode()
        _atomic_write(self.out / "manifest.json", lambda f: f.write(body))

    def close(self) -> dict:
        if not self._seg_ckpts or self._seg_ckpts[-1][0] != self.step:
            self._seg_ckpts.append((self.step, self._state.copy()))  # final checkpoint so replay covers the tail
        self._flush()
        self._q.put(None)
        self._writer.join()
        self._events.close()
        if self._werr:
            raise RuntimeError(f"telemetry writer failed: {self._werr!r}")
        steps = np.array([s for s, _ in self._ckpts], np.int64)
        states = np.array([x for _, x in self._ckpts], np.float64).reshape(-1, self._state.size)
        _atomic_write(self.out / "state.npz", lambda f: np.savez(f, step=steps, state=states))
        hot = np.array(self._hot_ns or [0], np.int64)
        self.manifest.update(
            complete=True,
            steps={"first": self.step - self._total_rows() + 1, "last": self.step, "segments": self._seg},
            events={"count": self._ev_seq, "head": self._ev_prev},
            index_head=self._idx_prev,
            files={
                f: sha256_file(self.out / f)
                for f in ("model.mjb", "static.npz", "state.npz", "events.jsonl", "index.jsonl")
            },
            stats={
                "hot_ns_mean": float(hot.mean()),
                "hot_ns_p50": float(np.percentile(hot, 50)),
                "hot_ns_p99": float(np.percentile(hot, 99)),
                "hot_ns_max": int(hot.max()),
                "writer_queue_max": self._qmax,
                "writer_seconds": round(self._wsec, 3),
                "steps_bytes": self._wbytes,
            },
        )
        self.manifest["machine"]["loadavg_end"] = _loadavg()
        self._write_manifest()
        return self.manifest

    def _total_rows(self) -> int:
        return len(self._hot_ns) + 1
