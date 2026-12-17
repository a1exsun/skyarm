"""One private plant process. Only the normal cockpit HTTP gateway is public."""

import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT), str(ROOT / "sim")]
import scene  # noqa: E402

from cockpit.station import load_input, run_batch  # noqa: E402
from evaluation.faults import FaultHook  # noqa: E402


def main():
    request = json.load(sys.stdin)
    if type(request["support"]) is not bool:
        raise ValueError("support must be boolean")
    parcels = load_input(request["input"])
    faults = request["faults"]
    if request["line"] is None:
        size_ok = 1 <= len(parcels) <= 3
    else:
        size_ok = (
            request["line"] == "continuous30_v1"
            and len(parcels) == 30
            and request["seen"] == []
            and request["prior_codes"] == []
        )
    if scene.DT != 0.002 or [p.name for p in parcels] != request["names"] or not size_ok:
        raise ValueError("invalid step or layout")
    if not faults.keys() <= set(request["names"]):
        raise ValueError("fault outside segment")
    hook = None

    def inject(sim):
        nonlocal hook
        if hook is None:
            hook = FaultHook(sim, faults)
            if len(hook.target) != len(faults):
                raise ValueError("missing fault target")
        hook(sim)

    def ready(url):
        Path("ready").write_text(url)

    run_batch(
        parcels,
        request["routes"],
        Path.cwd() / "batch",
        port=request["port"],
        source=request["source"],
        seed_sha256=request["seed_sha256"],
        register_sha256=request["register_sha256"],
        seen_cmd_ids=request["seen"],
        prior_codes=request["prior_codes"],
        support=request["support"],
        line=request["line"],
        batch_timeout=request["timeout"],
        heartbeat_s=5,
        plant_hook=inject if faults else None,
        on_ready=ready,
    )
    Path("plant.json").write_text(json.dumps(hook.log if hook else []))


if __name__ == "__main__":
    main()
