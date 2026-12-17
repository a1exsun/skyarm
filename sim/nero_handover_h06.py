"""H06 sampled force interlock. No simulation imports. One tick is 2 ms."""

import numpy as np

WINDOW = 51
REST = 501
TIMEOUT = 1000


class Interlock:
    """Return the plan index to apply, using the immediately preceding instrument packet.

    Packet: acquisition tick, deck N, right wrist lift N, two pad normals N,
    summed vertical finger load N, peak arm rad/s, peak slide m/s.
    Braking always continues to issue the last command. Rest evidence is provisional.
    """

    def __init__(self, phases):
        self.phases = phases
        self.cursor = 0
        self.clock = 0
        self.weight = None
        self.reason = None
        self.history = []
        self.stale = 0
        self.wait = 0
        self.rest = 0
        self.cleared = set()

    @property
    def stationary_window(self):
        """Only instrument evidence. Never substitutes for the separate parcel-motion audit."""
        return self.rest >= REST

    def brake(self, reason):
        if self.reason is None:
            self.reason = reason
            self.rest = 0
            self.history.clear()

    def stable(self, release=False):
        if self.weight is None or len(self.history) < WINDOW:
            return False
        deck, wrist, first, second, fingers, speed, slide = np.asarray(self.history).T
        w = self.weight
        return bool(
            np.all((deck >= (0.95 if release else 0.2) * w) & (deck <= 1.05 * w))
            and np.ptp(deck) <= 0.05 * w
            and np.all(abs(deck + wrist - w) <= 0.05 * w)
            and np.all(abs(wrist - fingers) <= 0.05 * w)
            and np.all(wrist >= -0.05 * w)
            and (not release or np.all(abs(wrist) <= 0.05 * w))
            and speed.max() <= 0.01
            and slide.max() <= 0.0005
            and min(first.min(), second.min()) > 0
        )

    def observe_rest(self, values):
        deck, wrist, first, second, fingers, speed, slide = values
        w = self.weight
        # A stationary active hold is distinct from a released load on the deck.
        if w is None or speed > 0.01 or slide > 0.0005 or min(speed, slide) < 0:
            return False
        held = first > 0 and second > 0 and wrist > 0
        free = abs(first) <= 0.01 and abs(second) <= 0.01 and deck >= 0.95 * w and abs(wrist) <= 0.05 * w
        return (
            (held or free)
            and deck >= -0.05 * w
            and abs(deck + wrist - w) <= 0.05 * w
            and abs(fingers - wrist) <= 0.05 * w
        )

    def tick(self, packet, emergency=False):
        tick = self.clock
        self.clock += 1
        if emergency:
            self.brake("emergency")
        previous = max(0, self.cursor - 1)
        if tick == 0 and packet is None and not self.reason:
            self.cursor = 1
            return 0
        try:
            sample = np.asarray(packet, dtype=float)
        except (ValueError, TypeError):
            sample = np.empty(0)
        if (
            sample.shape != (8,)
            or not np.isfinite(sample).all()
            or sample[0] > tick - 1
            or sample[0] < 0
            or not sample[0].is_integer()
            or min(sample[-2:]) < 0
        ):
            self.brake("invalid")
            self.history.clear()
            self.rest = 0
            return previous
        if sample[0] != tick - 1:
            self.history.clear()
            self.rest = 0
            self.stale += 1
            if self.stale > 20:
                self.brake("stale")
            return previous
        self.stale = 0
        v = sample[1:]
        self.history.append(v.copy())
        self.history = self.history[-WINDOW:]
        if self.reason or self.cursor >= self.phases["leave"][1]:
            stable = self.observe_rest(v) and np.ptp(np.asarray(self.history)[:, 0]) <= 0.05 * self.weight
            self.rest = self.rest + 1 if stable else 0
            return previous
        if self.cursor == 199:
            deck = np.asarray(self.history)[:, 0]
            if len(deck) != WINDOW or deck.min() <= 0 or np.ptp(deck) > 0.05 * deck.mean():
                self.brake("unstable scale")
                return previous
            self.weight = float(deck.mean())
        if self.weight is not None:
            deck, wrist, a, b, fingers, _, _ = v
            opening = self.phases["open"][0]
            if "unload" in self.cleared and self.cursor <= opening:
                if min(a, b) <= 0 or deck < 0.15 * self.weight or abs(wrist - fingers) > 0.1 * self.weight:
                    self.brake("lost preload")
            if "open" in self.cleared:
                if (
                    deck < 0.90 * self.weight
                    or deck > 1.10 * self.weight
                    or abs(wrist) > 0.10 * self.weight
                    or abs(wrist - fingers) > 0.10 * self.weight
                ):
                    self.brake("lost deck")
        if self.reason:
            return previous
        for label in ("unload", "open", "leave"):
            if self.cursor != self.phases[label][0]:
                continue
            ready = self.stable(label == "open")
            if label == "leave":
                ready = len(self.history) == WINDOW and all(
                    self.observe_rest(row) and max(abs(row[2:4])) <= 0.01 for row in self.history
                )
            if not ready:
                self.wait += 1
                if self.wait >= TIMEOUT:
                    self.brake("timeout " + label)
                return previous
            self.wait = 0
            self.cleared.add(label)
            self.history.clear()
        self.cursor += 1
        return self.cursor - 1
