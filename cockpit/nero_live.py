"""Simulation review mailbox. Only the external station owns execution and stop handling."""

import hashlib
import json
import math
import time

import numpy as np

from cockpit.nero_panel import Panel, checked_pose

ACTIONS = ("select", "clear", "confirm", "refresh", "pick_place", "estop")
FAILURES = {
    "interlock",
    "unreachable",
    "tracking",
    "signal_lost",
    "empty_or_lost",
    "interrupted",
    "review_rejected",
    "timeout",
    "execution",
    "stale",
}


def eligible(selection):
    return bool(selection and selection["reviewable"] and selection["single"] and selection["single"]["matched"])


def unchanged(a, b):
    """Conservative repeatability screen, in addition to the station's continuous tracking latch."""
    if not eligible(a) or not eligible(b) or a["point"] != b["point"]:
        return False
    p, q = a["pose"], b["pose"]
    if p["period"] != q["period"]:
        return False
    angle = (p["yaw"] - q["yaw"] + p["period"] / 2) % p["period"] - p["period"] / 2
    return (
        abs(angle) <= 0.5
        and math.dist(a["xyz"], b["xyz"]) <= 0.001
        and math.hypot(p["x"] - q["x"], p["y"] - q["y"]) <= 0.001
        and all(abs(p[k] - q[k]) <= 0.001 for k in ("length", "width", "height"))
    )


def arrival_status(receipt):
    value = receipt["status"]
    return (
        value
        if value
        in (
            "stopped",
            "lost",
            "unstable",
            "jump",
            "timeout",
            "manual",
            "ambiguous",
            "invalid",
            "miss",
            "overrun",
            "untracked",
            "waiting",
            "tracking",
            "braking",
            "settling",
            "occluded",
        )
        else "unknown"
    )


def return_evidence(view, watch, session, requested, initial, point, first):
    """Validate the station's public watch report independently of its latched arrival decision."""
    if (
        type(watch) is not dict
        or set(watch) != {"session", "step", "shot", "samples", "status", "reason", "lost_at", "returned_at", "opened"}
        or requested is None
        or watch["session"] != session
        or watch["status"] != "review"
        or watch["reason"] is not None
        or watch["opened"] is not True
        or arrival_status(view.receipt) != "lost"
        or view.receipt["speed"] != 0
        or not all(type(watch[k]) is int for k in ("step", "shot", "samples", "lost_at", "returned_at"))
        or watch["shot"] != view.frame
        or watch["samples"] < 16
        or watch["step"] != requested + 5 * watch["samples"]
        or not initial < watch["lost_at"] < watch["returned_at"] < requested
        or watch["lost_at"] % 5
        or watch["returned_at"] % 5
        or abs(view.meta["geometry_t"] - watch["step"] * 0.002) > 1e-8
    ):
        return False
    # The original arrival gate must stay lost. Run the independent visual check without authorizing a pick.
    result = view.review(*view.arrays, view.receipt.copy(), click=point.copy())
    if (
        type(result) is not dict
        or result.get("click") != point
        or result.get("confirmed") is not False
        or result.get("reasons") != ["arrival_unconfirmed"]
    ):
        return False
    pose = checked_pose(result.get("pose"))
    return (
        not pose["reasons"]
        and math.hypot(pose["x"] - first["x"], pose["y"] - first["y"]) <= 0.010
        and all(abs(pose[k] - first[k]) <= 0.003 for k in ("length", "width", "height"))
    )


class LivePanel(Panel):
    """One in-flight action plus a preemptive stop. submit must be a nonblocking queue offer."""

    def __init__(self, *, submit, source="unverified", clock=time.monotonic):
        super().__init__(clock)
        if not callable(submit) or source not in ("script", "unverified"):
            raise ValueError("simulation submission required")
        self.submit = submit
        self.client = source
        self.pending = None
        self.stopped = False
        self.phase = "idle"
        self.proof = None
        self.ready = False
        self.motion = None
        self.request_step = None
        self.return_invalid = False
        self.last_check = None

    def publish(self, *args, **kwargs):
        if self.frame or kwargs.get("t_sim") is None or not callable(kwargs.get("review")):
            raise ValueError("initial ramp exposure required")
        super().publish(*args, **kwargs)

    def _matches(self, key):
        return self.pending is not None and self.pending["id"] == key

    def _record(self, cmd, result, reason):
        row = dict(
            seq=len(self.events) + 1,
            ns=time.monotonic_ns(),
            id=cmd["id"],
            frame=cmd["frame"],
            request_ack=cmd["ack"],
            ack=self.ack,
            action=cmd["action"],
            result=result,
            reason=reason,
            observed_frame=self.frame,
            arrival=arrival_status(self.receipt),
            motion=self.motion.copy() if self.motion else None,
            sha256=self.meta["sha256"],
            point=cmd["point"].copy()
            if cmd["action"] in ("select", "pick_place") and reason not in ("invalid", "stale", "interlock")
            else None,
            cmd_sha256=hashlib.sha256(json.dumps(cmd, sort_keys=True).encode()).hexdigest()
            if result != "no_action"
            else None,
        )
        self.events.append(row)
        return row

    def _end(self, result, reason):
        cmd = self.pending
        self.pending = self.proof = None
        self.phase = "idle"
        self.invalidate()
        return self._record(cmd, result, reason)

    def _watch(self):
        if self.beat is not None and not self.connected():
            self.beat = None
            self.invalidate()
            if self.pending and self.pending["action"] != "estop":
                self.stopped = True
                self._end("failed", "signal_lost")

    def _enabled(self):
        if self.stopped:
            return [] if self.pending else ["estop"]
        if self.motion is not None:
            return ["estop"]
        actions = ["estop"]
        if not self.pending:
            actions += ["refresh", "select", "clear"]
            if self.selection and self.selection["reviewable"] and not self.confirmed:
                actions.append("confirm")
            if self.confirmed and eligible(self.selection):
                actions.append("pick_place")
        return actions

    def state(self):
        with self.lock:
            self._watch()
            self.beat = self.clock()
            return dict(
                self.meta,
                source=self.client,
                ack=self.ack,
                fresh=self.fresh(),
                selection=self.selection,
                confirmed=self.confirmed,
                recent=self.events[-8:][::-1],
                live=dict(
                    client=self.client,
                    enabled=self._enabled(),
                    pending=self.pending["id"] if self.pending else None,
                    stopped=self.stopped,
                    phase=self.phase,
                    check=self.last_check,
                    motion=self.motion.copy() if self.motion else None,
                    arrival=arrival_status(self.receipt),
                    physical="unassessed",
                    identity="unverified",
                ),
            )

    def command(self, obj):
        with self.lock:
            self._watch()
            if (
                type(obj) is not dict
                or set(obj) != {"session", "frame", "id", "ack", "action", "point"}
                or obj["session"] != self.session
                or type(obj["id"]) is not str
                or len(obj["id"]) != 32
                or any(x not in "0123456789abcdef" for x in obj["id"])
                or obj["action"] not in ACTIONS
                or type(obj["frame"]) is not int
                or type(obj["ack"]) is not int
            ):
                return {"result": "rejected", "reason": "invalid"}
            action = obj["action"]
            point = obj["point"]
            if obj["id"] in self.seen:
                return dict(
                    result="rejected",
                    reason="debounced",
                    id=obj["id"],
                    action=action,
                    frame=obj["frame"],
                    request_ack=obj["ack"],
                    ack=self.ack,
                )
            self.seen.add(obj["id"])
            if action != "estop" and (not self.connected() or obj["frame"] != self.frame or obj["ack"] != self.ack):
                return self._record(obj, "rejected", "stale")
            if action not in self._enabled():
                return self._record(obj, "rejected", "interlock")
            if action in ("select", "pick_place"):
                if type(point) is not list or len(point) != 2 or any(type(i) is not int for i in point):
                    return self._record(obj, "rejected", "invalid")
            elif point is not None:
                return self._record(obj, "rejected", "invalid")
            if action == "select":
                self.last_check = None
                self.invalidate()
                # This records intent on the displayed frame, never permission to move.
                return self._record(obj, *self._inspect(point.copy(), self.connected))
            if action == "clear":
                self.invalidate()
                return self._record(obj, "no_action", "cancelled")
            if action == "confirm":
                self.confirmed = True
                self.ack += 1
                return self._record(obj, "done", "completed")
            if action == "pick_place" and point != self.selection["point"]:
                return self._record(obj, "rejected", "interlock")
            if action == "estop":
                self.stopped = True
                if self.pending:
                    self._end("dropped", "interrupted")
            self.last_check = None
            self.original = self.selection
            self.invalidate()
            self.issued = self.clock()
            self.pending = json.loads(json.dumps(obj))
            self.phase = "queued"
            try:
                accepted = self.submit(json.loads(json.dumps(obj))) is True
            except Exception:
                self.stopped = True
                return self._end("failed", "execution")
            if not accepted:
                return self._end("rejected", "busy")
            return self._record(obj, "queued", "accepted")

    def recheck(self, key, *args, continuous=False, **kwargs):
        return self._capture(key, False, continuous, args, kwargs)

    def request_return(self, key, step):
        """Station only, immediately after observing the first rest sample."""
        with self.lock:
            self._watch()
            if self.stopped or not self._matches(key) or self.phase != "moving":
                return False
            if (
                self.return_invalid
                or self.request_step is not None
                or type(step) is not int
                or step % 5
                or step <= self.initial_step
            ):
                self.return_invalid = True
                self.motion["review"] = "manual"
                return False
            self.request_step = step
            self.request_time = self.clock()
            self.motion.update(review="sampling", request_step=step)
            self.ack += 1
            return True

    def postcheck(self, key, *args, watch=None, **kwargs):
        return self._capture(key, True, False, args, kwargs, watch)

    def _capture(self, key, after, continuous, args, kwargs, watch=None):
        with self.lock:
            self._watch()
            if self.stopped or not self._matches(key) or self.phase != ("moving" if after else "queued"):
                return False
            cmd = self.pending
            p02 = after and (self.request_step is not None or self.return_invalid or watch is not None)
            if after:
                self.motion.update(ended=True, review="manual" if p02 else "not_requested")
            self.phase = "checking"
            start = self.clock()
        # Never hold the stop/heartbeat lock during encoding or external vision calls.
        view = Panel(self.clock)
        try:
            view.publish(*args, **kwargs)
            if (
                view.when is None
                or view.frame <= self.frame
                or view.when <= self.when
                or view.captured <= self.captured
                or view.captured < self.issued
                or (after and view.captured < self.started)
                or view.meta["curtain"] != 231
                or not callable(view.review)
            ):
                raise ValueError("unpaired capture")
            if p02:
                try:
                    reviewed = (
                        not self.return_invalid
                        and self.request_step is not None
                        and view.captured >= self.request_time
                        and self.receipt["target"] == view.receipt["target"]
                        and return_evidence(
                            view,
                            watch,
                            self.session,
                            self.request_step,
                            self.initial_step,
                            cmd["point"],
                            self.proof["pose"],
                        )
                    )
                except (KeyError, TypeError, ValueError, RuntimeError):
                    reviewed = False
            elif cmd["action"] == "pick_place":
                # Preserve the actual public single-gripper reply, including its confirmation.
                review = view.review
                evidence = None

                def checked(*channels, click):
                    nonlocal evidence
                    evidence = review(*channels, click=click)
                    return evidence

                view.review = checked
                view.beat = start
                view.choose(cmd["point"].copy())
                view.review = review
        except (ValueError, TypeError, RuntimeError, KeyError):
            return False
        with self.lock:
            self._watch()
            if self.stopped or not self._matches(key) or self.phase != "checking":
                return False
            original = self.original
            stable = (
                continuous is True
                and cmd["action"] == "pick_place"
                and unchanged(original, view.selection)
                and self.receipt["target"] == view.receipt["target"]
                and np.array_equal(self.receipt["distances"] >= 0, view.receipt["distances"] >= 0)
                and np.max(np.abs(self.receipt["distances"] - view.receipt["distances"])) <= 0.001
            )
            if stable:
                u, v = cmd["point"]
                roi = np.s_[max(0, v - 12) : v + 13, max(0, u - 12) : u + 13]
                delta = self.arrays[0][roi].astype(np.int16) - view.arrays[0][roi]
                stable = np.mean(np.abs(delta)) <= 5
            self.frame, self.captured, self.when = view.frame, view.captured, view.when
            self.images, self.arrays, self.receipt = view.images, view.arrays, view.receipt
            self.select, self.review = view.select, view.review
            self.meta = dict(view.meta, session=self.session)
            self.invalidate()
            good = self.fresh() and self.meta["gate"] == "stopped"
            if after:
                self.motion.update(arrival=arrival_status(self.receipt), frame=self.frame)
            if p02:
                good = reviewed and self.fresh()
                if good:
                    self.motion.update(
                        review="review_only",
                        samples=watch["samples"],
                        lost_at=watch["lost_at"],
                        returned_at=watch["returned_at"],
                        step=watch["step"],
                    )
            elif cmd["action"] == "pick_place":
                good = good and (eligible(view.selection) if after else stable)
            self.last_check = dict(
                id=key,
                frame=self.frame,
                gate=self.meta["gate"],
                stage="return" if after else "capture",
                passed=bool(good),
                point=cmd["point"],
                reasons=view.selection["reasons"] if view.selection else [],
                single=view.selection["single"] if view.selection else None,
            )
            self.phase = ("verified" if after or cmd["action"] == "refresh" else "ready") if good else "reselect"
            if p02 and good:
                self.phase = "review_only"
            if self.phase == "ready":
                self.proof = json.loads(json.dumps(evidence, allow_nan=False))
            return bool(good)

    def reviewed(self, key):
        with self.lock:
            self._watch()
            if self._matches(key) and self.phase == "ready" and self.fresh():
                return json.loads(json.dumps(self.proof))
            return None

    def allowed(self, key):
        with self.lock:
            self._watch()
            if self.stopped or not self._matches(key) or not self.connected():
                return False
            if self.phase == "ready" and self.fresh():
                self.started = self.clock()
                self.initial_step = round(self.meta["geometry_t"] / 0.002)
                self.motion = dict(
                    id=key, ended=False, review="not_requested", arrival=arrival_status(self.receipt), frame=self.frame
                )
                self.phase = "moving"
            return self.phase == "moving"

    def finish(self, key, status, reason):
        with self.lock:
            self._watch()
            if not self._matches(key):
                return False
            action = self.pending["action"]
            if status == "done" and reason == "reviewed":
                if action != "pick_place" or self.phase != "review_only":
                    return False
            elif status == "done" and reason == "completed":
                if action != "estop" and self.phase != "verified":
                    return False
            elif status not in ("failed", "rejected") or reason not in FAILURES:
                return False
            if self.phase == "moving" or reason in ("tracking", "signal_lost", "empty_or_lost", "interrupted"):
                self.stopped = True
            self._end(status, reason)
            return True
