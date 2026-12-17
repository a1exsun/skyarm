"""H07 measured-load trim on top of H06. No plant, clock source or state access."""

import numpy as np

from sim import nero_handover_h06 as base

LIMIT = 0.0018
STEP = 0.000003
RIGHT = slice(8, 15)


class Commands(base.Interlock):
    """Use H06 plan rows and the previous Reader packet. The clock runs even when locked."""

    def __init__(self, phases, rows):
        super().__init__(phases)
        self.rows = np.array(rows, dtype=float, copy=True)
        start, end = phases["unload"]
        leave, finish = phases["leave"]
        if (
            self.rows.shape != (finish, 16)
            or not np.isfinite(self.rows).all()
            or not 199 < start < end < leave
            or phases["open"] != [end, leave]
            or (finish - leave) * STEP < LIMIT
        ):
            raise ValueError("invalid H06 schedule")
        delta = self.rows[end - 1, RIGHT] - self.rows[start - 1, RIGHT]
        if not np.any(delta):
            raise ValueError("missing unloading direction")
        self.direction = delta / abs(delta).max()
        self.trim = 0.0
        self.applied = 0.0
        self.last_change = -base.WINDOW

    def stable(self, release=False):
        if not super().stable(release):
            return False
        if not release:
            return all(min(row[1], row[4]) >= 0 for row in self.history)
        return self.clock - 1 - self.last_change >= base.WINDOW and all(
            0 <= row[4] <= 0.05 * self.weight for row in self.history
        )

    def guard(self, packet):
        """Check fresh packets before the inherited cursor can advance. H06 handles invalid or stale data."""
        try:
            sample = np.asarray(packet, dtype=float)
        except (TypeError, ValueError):
            return
        if sample.shape != (8,) or not np.isfinite(sample).all() or sample[0] != self.clock - 1 or min(sample[-2:]) < 0:
            return
        _, deck, wrist, a, b, fingers, _, _ = sample
        w = self.weight
        if abs(deck + wrist - w) > 0.05 * w or abs(wrist - fingers) > 0.05 * w:
            self.brake("inconsistent load")
        elif "open" in self.cleared:
            if not 0.95 * w <= deck <= 1.05 * w or max(abs(wrist), abs(fingers)) > 0.05 * w:
                self.brake("lost deck")
        elif min(wrist, fingers) < 0 or deck > 1.05 * w:
            self.brake("rebound")
        elif min(a, b) <= 0 or deck < 0.2 * w:
            self.brake("lost preload")

    def adjust(self):
        if not self.stable():
            return
        deck, wrist, _, _, fingers, _, _ = np.asarray(self.history).T
        w = self.weight
        if deck.max() >= 0.95 * w or min(wrist.min(), fingers.min()) <= 0.05 * w:
            return
        error = min(w - deck[-1], wrist[-1], fingers[-1]) / w - 0.04
        new = min(LIMIT, self.trim + min(STEP, 0.000030 * error))
        if new > self.trim:
            self.trim = new
            self.last_change = self.clock - 1

    def tick(self, packet, emergency=False):
        if not emergency and not self.reason and "unload" in self.cleared:
            self.guard(packet)
        before = self.cursor
        index = super().tick(packet, emergency)
        if not self.reason and before == self.cursor == self.phases["open"][0]:
            self.adjust()
        return index

    def next_command(self, packet, emergency=False):
        index = self.tick(packet, emergency)
        leave, finish = self.phases["leave"]
        self.applied = self.trim * min(1, (finish - 1 - index) / (finish - leave))
        command = self.rows[index].copy()
        command[RIGHT] += self.applied * self.direction
        return index, command
