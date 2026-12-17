"""Prepare the private plant inputs and independent scoring references before starting the runner."""

import argparse
import json
import pathlib
import re
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import dataset  # noqa: E402
import grade  # noqa: E402


def write(path, data):
    path.write_text(json.dumps(data, indent=1, sort_keys=True) + "\n")


def prepare(
    dataset_dir, registry, out, source, prompt_sha256, seed_ledger=None, layout_only=False, support=False, line=None
):
    root = pathlib.Path(dataset_dir).resolve()
    truth_path = root / "truth" / "truth.json"
    truth = json.loads(truth_path.read_bytes())
    station = root / "station"
    if layout_only and truth["split"] != "dev":
        raise ValueError("layout-only is for development only")
    if not re.fullmatch("[0-9a-f]{64}", prompt_sha256):
        raise ValueError("expected a SHA-256 prompt digest")
    if grade.sha256_bytes((root / "routes.json").read_bytes()) != truth["routes_sha256"]:
        raise ValueError("routes hash mismatch")
    raw = json.loads((station / "station_input.json").read_bytes())["parcels"]
    specs = {p["name"]: p for p in raw}
    for p in raw:
        for lab in p["labels"]:
            path = (station / lab["png"]).resolve()
            if not path.is_relative_to(station):
                raise ValueError("label outside station")
            lab["png"] = str(path)
        hashes = [grade.sha256_bytes(pathlib.Path(lab["png"]).read_bytes()) for lab in p["labels"]]
        if hashes != truth["label_png_sha256"][p["name"]]:
            raise ValueError("label hash mismatch")
    out = pathlib.Path(out)
    out.mkdir(parents=True, mode=0o700)
    if line is not None:
        fields = grade.line_fields(truth, line, prompt_sha256)
        order = fields["order"]
        if (
            grade.sha256_bytes((station / "station_input.json").read_bytes()) != truth["station_input_sha256"]
            or [p["name"] for p in raw] != order
            or source not in grade.SCORED
        ):
            raise ValueError("line station order, input digest or source mismatch")
        grade.seed_record(truth, grade.sha256_bytes(truth_path.read_bytes()), seed_ledger)
        parcels = dataset.to_parcels(station, order, line=line)
        write(out / "input.json", {"parcels": [dict(specs[p.name], pos=p.pos) for p in parcels]})
        write(out / "faults.json", grade.fault_spec(truth, order))
        if layout_only:
            plan = dict(
                fields,
                source=source,
                clock="continuous",
                split="dev",
                seed_sha256=truth["seed_sha256"],
                station_input_sha256=truth["station_input_sha256"],
                routes_sha256=truth["routes_sha256"],
                truth_sha256=grade.sha256_bytes(truth_path.read_bytes()),
                reference_digest=None,
                register_sha256=None,
                items=None,
                segment=None,
                plan_sha256=None,
                batch_id=None,
            )
            if support:
                plan.update(
                    support=True,
                    support_rules=grade.support_audit.RULES,
                    support_audit_sha256=grade.sha256_bytes(pathlib.Path(grade.support_audit.__file__).read_bytes()),
                )
        else:
            digest = grade.build_reference(station, order, out / "reference", support=support, line=line)
            sha, path = grade.register(
                truth_path,
                source,
                "continuous",
                registry,
                reference_digest=digest,
                seed_ledger=seed_ledger,
                support=support,
                line=line,
                prompt_sha256=prompt_sha256,
            )
            plan = dict(json.loads(path.read_bytes()), register_sha256=sha)
        write(out / "plan.json", plan)
        return plan
    plan_hash, rec = grade.plan(
        truth_path,
        station,
        source,
        "continuous",
        registry,
        prompt_sha256=prompt_sha256,
        seed_ledger=seed_ledger,
        layout_only=layout_only,
        support=support,
    )
    plan = rec if layout_only else json.loads(rec.read_bytes())
    plan["plan_sha256"] = plan_hash
    for seg in plan["segments"]:
        folder = out / f"{seg['index']:02d}"
        folder.mkdir()
        names = seg["names"]
        parcels = dataset.to_parcels(station, names)
        write(folder / "input.json", {"parcels": [dict(specs[p.name], pos=p.pos) for p in parcels]})
        write(folder / "faults.json", grade.fault_spec(truth, names))
        seg["register_sha256"] = None
        if not layout_only:
            digest = grade.build_reference(station, names, folder / "reference", support=support)
            seg["register_sha256"], _ = grade.register(
                truth_path,
                source,
                "continuous",
                registry,
                reference_digest=digest,
                plan=plan_hash,
                segment=seg["index"],
                support=support,
                seed_ledger=seed_ledger,
            )
    write(out / "plan.json", plan)
    return plan


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--dataset", dest="dataset_dir")
    parser.add_argument("--sealed-stdin", action="store_true")
    parser.add_argument("--freeze-tag")
    parser.add_argument("--registry", required=True)
    parser.add_argument("--out", required=True)
    parser.add_argument("--source", required=True, choices=grade.SCORED)
    parser.add_argument("--prompt-sha256", required=True)
    parser.add_argument("--seed-ledger")
    parser.add_argument("--line", choices=[grade.LINE])
    parser.add_argument("--support", action="store_true")
    parser.add_argument("--layout-only", action="store_true")
    args = vars(parser.parse_args())
    if args.pop("sealed_stdin"):
        import sealed

        raise SystemExit(sealed.main(args))
    if args.pop("freeze_tag") is not None or not args["dataset_dir"]:
        parser.error("development requires --dataset without --freeze-tag")
    result = prepare(**args)
    if result.get("line"):
        print(json.dumps({"register_sha256": result["register_sha256"], "line": result["line"]}))
    else:
        print(json.dumps({"plan_sha256": result["plan_sha256"], "segments": len(result["segments"])}))
