"""Plant-side fault injection for the two fault classes of the sample set (vacuum leak, supply cut).

Runs inside the controlled simulation process only, as cockpit run_batch(plant_hook=FaultHook(sim, faults)) or from
evaluation/trial.py. It reads contacts and poses (plant truth) to know when the faulty parcel is lifted, and changes
nothing but the pneumatic plant parameters sim.leak_extra and sim.supply. It never reaches the gateway; the operator
sees the fault only through the whitelisted vacuum reading and what the cameras show.
"""

import numpy as np
import scene  # sim/scene.py; the caller runs with sim/ on sys.path like every station process

RESTORE_S = 0.5  # once the parcel has left the cups this long, the plant goes back to normal (one-shot fault)


class FaultHook:
    """faults: {parcel name: {"kind": "leak"|"air_cut", "rise_m": float, "leak_extra": float}} from truth.json."""

    def __init__(self, sim, faults: dict):
        m = sim.model
        self.sim = sim
        self.support = "support_fork_a" in _names(m)
        self.rims = np.array(sorted(sim.rim_geoms), int)
        self.target = {m.geom(n).id: (n, dict(f)) for n, f in faults.items() if n in _names(m)}
        self.fired: dict[str, float] = {}  # name -> t fired
        self.free_since: dict[str, float] = {}
        self.log: list[dict] = []
        self.active: str | None = None

    def __call__(self, sim) -> None:
        m, d = sim.model, sim.data
        held = set()
        for i in range(d.ncon):
            c = d.contact[i]
            for a, b in ((c.geom1, c.geom2), (c.geom2, c.geom1)):
                if a in self.target and b in self.rims:
                    held.add(a)
        for g, (name, f) in self.target.items():
            if name in self.fired:
                if self.active == name and g not in held:
                    t0 = self.free_since.setdefault(name, sim.t)
                    if sim.t - t0 >= RESTORE_S:
                        sim.leak_extra, sim.supply, self.active = 0.0, True, None
                        if self.support:
                            sim.event("mode", data={"support_fault": name, "phase": "restore"})
                        self.log.append({"t": sim.t, "parcel": name, "restored": True})
                elif g in held:
                    self.free_since.pop(name, None)
                continue
            if g not in held:
                continue
            x, y, z = d.xpos[m.geom_bodyid[g]]
            bottom = z - m.geom_size[g][2]
            over_belt = scene.ZONES[0][1] < x < scene.STOP_X and abs(y) < scene.GUIDE_Y
            if over_belt and bottom > scene.BELT_Z + f["rise_m"]:
                if f["kind"] == "leak":
                    sim.leak_extra = f["leak_extra"]
                else:
                    sim.supply = False
                self.fired[name], self.active = sim.t, name
                if self.support:
                    sim.event("mode", data={"support_fault": name, "phase": f["kind"]})
                self.log.append({"t": sim.t, "parcel": name, "kind": f["kind"]})


def _names(m) -> set[str]:
    return {m.geom(i).name for i in range(m.ngeom)}
