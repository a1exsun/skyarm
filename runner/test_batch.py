"""Development schedule, tamper tests and opt-in serial gateway integration."""

import copy
import json
import os
import re
import subprocess
import sys
import time
import unittest
import urllib.error
import urllib.request
from pathlib import Path
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parent))
import batch  # noqa: E402


class WindowTests(unittest.TestCase):
    def test_single_pipe_and_hold(self):
        with mock.patch.object(batch.subprocess, "Popen") as popen, mock.patch.object(batch.time, "sleep") as sleep:
            child = popen.return_value
            child.poll.return_value = None
            child.wait.return_value = 0
            window = batch.Window(18791, 7)
            for _ in range(10):
                window.ready()
            popen.assert_called_once_with(
                ["/usr/bin/swift", batch.ROOT / "cockpit/window.swift", "18791", "--segments"],
                cwd=batch.ROOT,
                stdin=subprocess.PIPE,
                start_new_session=True,
            )
            child.stdin.close.assert_not_called()
            window.close(True)
            sleep.assert_called_once_with(7)
            child.stdin.close.assert_called_once()
            child.wait.assert_called_once_with(timeout=10)

    def test_failed_window(self):
        with mock.patch.object(batch.subprocess, "Popen") as popen, mock.patch.object(batch.time, "sleep") as sleep:
            child = popen.return_value
            child.poll.return_value = None
            child.wait.side_effect = [subprocess.TimeoutExpired("swift", 10), subprocess.TimeoutExpired("swift", 3), -9]
            window = batch.Window(18791, 7)
            window.ready()
            with self.assertRaisesRegex(RuntimeError, "cleanup timed out"):
                window.close(False)
            sleep.assert_not_called()
            child.stdin.close.assert_called_once()
            child.terminate.assert_called_once()
            child.kill.assert_called_once()
            self.assertEqual(child.wait.call_count, 3)


class Schedule(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        out = subprocess.check_output(batch.command("runner/batch.py", "layout"), text=True)
        cls.run_dir = Path(out.splitlines()[0])
        cls.plan = batch.read(cls.run_dir / "prepared/plan.json")

    def test_layout(self):
        names = []
        faults = {}
        for group in self.plan["segments"]:
            folder = self.run_dir / "prepared" / f"{group['index']:02d}"
            front = 0.10
            for parcel in batch.read(folder / "input.json")["parcels"]:
                x, y, z = parcel["pos"]
                half = parcel["size"][0] / 2
                self.assertGreaterEqual(x - half, -1.9)
                self.assertLess(x + half, front)
                self.assertEqual(y, 0)
                self.assertAlmostEqual(z, 0.7501 + parcel["size"][2] / 2)
                front = x - half
                names.append(parcel["name"])
            spec = batch.read(folder / "faults.json")
            self.assertTrue(spec.keys() <= set(group["names"]))
            faults.update(spec)
        self.assertEqual(names, self.plan["order"])
        self.assertLess(len(self.plan["segments"]), 30)
        self.assertCountEqual([v["kind"] for v in faults.values()], ["air_cut", "leak"])
        items = batch.read(self.run_dir / "data/truth/truth.json")["items"]
        self.assertEqual(faults, {i["name"]: i["fault"] for i in items if "fault" in i})
        self.assertEqual(len({i["kind"] for i in items if i["category"] == "abnormal" and "fault" not in i}), 8)

    def test_invalid(self):
        for case in ("duplicate", "partial", "swap", "oversize", "missing", "replay", "index", "substitute"):
            plan = copy.deepcopy(self.plan)
            groups = plan["segments"]
            names = groups[0]["names"]
            match case:
                case "duplicate":
                    names[0] = names[1]
                case "partial":
                    del groups[2:]
                case "swap":
                    names.reverse()
                case "oversize":
                    names.extend(groups.pop(1)["names"])
                case "missing":
                    names.pop()
                case "replay":
                    groups.append(groups[-1])
                case "index":
                    groups[1]["index"] = 0
                case "substitute":
                    names[0] = "foreign"
            with self.subTest(case=case), self.assertRaises(ValueError):
                batch.check_order(plan, self.plan["order"])


def wait_for(fn, limit=4):
    deadline = time.monotonic() + limit
    while time.monotonic() < deadline:
        if value := fn():
            return value
        time.sleep(0.05)
    raise TimeoutError("gateway condition")


def api(url, token, cmd=None):
    req = urllib.request.Request(
        url + ("api/cmd" if cmd else "api/state"),
        data=json.dumps(cmd).encode() if cmd else None,
        headers={"X-Cockpit-Session": token, "Content-Type": "application/json"},
    )
    with urllib.request.urlopen(req, timeout=2) as response:
        return json.load(response)


@unittest.skipUnless(os.environ.get("SKYARM_RUN_SIM") == "1", "opt-in development smoke")
class Live(unittest.TestCase):
    def test_pneumatics(self):
        # Unregistered development fixtures, never a subset selected for scoring.
        out = subprocess.check_output(batch.command("runner/batch.py", "layout"), text=True)
        run = Path(out.splitlines()[0])
        fired = []
        for path in sorted((run / "prepared").glob("*/faults.json")):
            for name, fault in batch.read(path).items():
                parcels = batch.read(path.parent / "input.json")["parcels"]
                p = next(x for x in parcels if x["name"] == name)
                p["pos"][0] = -0.57 - p["size"][0] / 2
                spec = run / (name + ".json")
                batch.write(spec, {"parcels": [p]})
                request = dict(
                    input=str(spec),
                    names=[name],
                    faults={name: fault},
                    source="fixture",
                    routes=batch.read(run / "data/routes.json"),
                    port=18791,
                    timeout=14,
                    register_sha256=None,
                    seed_sha256=None,
                    seen=[],
                    prior_codes=[],
                )
                batch.launch(run / name, request, True)
                fired.extend(e["kind"] for e in batch.read(run / name / "plant.json") if "kind" in e)
        self.assertCountEqual(fired, ["air_cut", "leak"])

    def test_handoff(self):
        with subprocess.Popen(batch.command("runner/batch.py", "smoke"), stdout=subprocess.PIPE, text=True) as child:
            run = Path(child.stdout.readline().strip())
            old = None
            for i in range(2):
                ready = run / f"{i:02d}" / "ready"
                wait_for(lambda ready=ready: child.poll() is not None or ready.exists() and ready.stat().st_size, 60)
                self.assertIsNone(child.poll(), str(run))
                self.assertFalse((run / "data/truth/truth.json").exists())
                self.assertFalse(any((run / "prepared").glob("*/faults.json")))
                url = ready.read_text()
                self.assertEqual(url, "http://127.0.0.1:18791/")
                with urllib.request.urlopen(url, timeout=2) as page:
                    token = re.search(r'name="cockpit-session" content="([a-f0-9]{32})"', page.read().decode())[1]
                obs = wait_for(lambda url=url, token=token: state_with_frame(url, token))
                self.assertFalse({"expected", "score", "fault", "truth", "parcels"} & obs.keys())
                cmd = dict(
                    v=1,
                    session=token,
                    cmd_id="stop-0001",
                    item_seq=obs["item_seq"],
                    frame_id=obs["frame_id"],
                    client_ms=0,
                    skill="estop",
                    args={},
                )
                if old:
                    self.assertNotEqual(token, old)
                    with self.assertRaises(urllib.error.HTTPError) as err:
                        api(url, old, cmd)
                    self.assertEqual(err.exception.code, 403)
                    self.assertEqual(api(url, token, dict(cmd, session=old))["reason"], "bad_session")
                    self.assertEqual(api(url, token, cmd)["reason"], "duplicate")
                    self.assertFalse(api(url, token)["estop"])
                else:
                    self.assertEqual(api(url, token, cmd)["status"], "done")
                    wait_for(lambda url=url, token=token: api(url, token)["estop"])
                    obs = wait_for(lambda url=url, token=token: state_with_frame(url, token))
                    reset = dict(cmd, skill="reset", cmd_id="reset-001", frame_id=obs["frame_id"])
                    self.assertEqual(api(url, token, reset)["status"], "queued")
                    wait_for(lambda url=url, token=token: not api(url, token)["estop"])
                    self.assertEqual(api(url, token, dict(reset, cmd_id="reset-002"))["status"], "rejected")
                old = token
            self.assertEqual(child.wait(timeout=60), 0)
            rows = batch.read(run / "segments.json")["segments"]
            self.assertEqual([r["end_reason"] for r in rows], ["batch_timeout"] * 2)
            self.assertLess(rows[0]["end_ns"], rows[1]["start_ns"])
            self.assertFalse((run / "grade").exists())
            # Independent evaluator must reject a partial submission, even with real references.
            result = subprocess.run(
                batch.command(
                    "evaluation/grade.py",
                    "grade-plan",
                    run / "segments.json",
                    "--truth",
                    run / "data/truth/truth.json",
                    "--registry",
                    run / "registry",
                    "--out",
                    run / "negative",
                ),
                cwd=run,
            )
            self.assertEqual(result.returncode, 1)
            report = batch.read(run / "negative/report.json")
            self.assertFalse(report["valid"])
            self.assertEqual(len(report["items"]), 30)
            self.assertTrue(any("missing" in p for p in report["problems"]))


def state_with_frame(url, token):
    state = api(url, token)
    return state if state["frame_id"] else None


if __name__ == "__main__":
    unittest.main()
