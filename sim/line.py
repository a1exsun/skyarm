"""Continuous infeed layout and independent indexed outlet drives (SI units)."""

import math

LINE = "continuous30_v1"
START = -16.0
COUNT = 30
PITCH = 0.56
LENGTH = 18.0
GAP = 0.10
FIRST = -0.57


def positions(sizes, yaws, belt_z):
    if len(sizes) != COUNT or len(yaws) != COUNT:
        raise ValueError("continuous line requires exactly 30 parcels")
    front = FIRST
    result = []
    for (length, width, height), yaw in zip(sizes, yaws, strict=True):
        c, s = abs(math.cos(yaw)), abs(math.sin(yaw))
        dx, dy = length * c + width * s, width * c + length * s
        if not (
            min(length, width, height) > 0 and 0.10 <= dx <= 0.36 and 0.09 <= dy <= 0.32 and 0.01 <= height <= 0.215
        ):
            raise ValueError("parcel outside continuous line envelope")
        result.append((front - dx / 2, 0.0, belt_z + height / 2 + 0.0001))
        front -= dx + GAP
    if front + GAP < START + 0.02:
        raise ValueError("continuous line overflow")
    return result


def drives(k):
    bridge = {"C": ("bin_C_bridge_a", "bin_C_bridge_b"), "Q": ("bin_Q_bridge",)}
    return (*bridge.get(k, ()), f"bin_{k}_floor")


class Indexer:
    """Latch occupancy at the receiver. Advance a pitch after the arm clears, then brake."""

    def __init__(self):
        self.travel = 0.0
        self.target = None
        self.armed = False
        self.stop_reason = None

    def request(self, occupied, held, end, stopped):
        if end:
            self.stop_reason = "end_occupied"
        if self.stop_reason:
            return False
        if self.target is not None:
            if held:
                self.stop_reason = "receiver_busy"
                return False
            if self.travel < self.target:
                return True
            if stopped:
                self.target = None
                if occupied:
                    self.stop_reason = "failed_to_clear"
            return False
        if held:
            self.armed = True
        elif self.armed:
            self.armed = False
            if occupied:
                self.target = self.travel + PITCH
                return True
        return False
