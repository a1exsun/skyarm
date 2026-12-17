"""Checks over measured depth, gauge and vacuum samples. SI units except kPa."""

import numpy as np


def top_extent(depth, camera, belt_z, lead, centre_y, width):
    """Measure the first flat surface upstream of the stop. No object IDs or masks.

    The calibrated top camera looks straight down, with +X up and -Y right.
    Locate a seed strip 60 mm behind the leading edge using the belt plane,
    then reproject at its measured height. Require agreement across five lanes.
    """
    pos, rotation, fovy = camera
    if not np.allclose(rotation, [[0, 1, 0], [-1, 0, 0], [0, 0, 1]], atol=1e-5):
        raise ValueError("top_camera_alignment")
    rows, cols = depth.shape
    focal = 0.5 * rows / np.tan(np.deg2rad(fovy) / 2)
    belt_depth = pos[2] - belt_z
    if not np.isfinite([lead, centre_y, width]).all() or width < 0.10:
        raise ValueError("invalid_side_gaps")

    def row_at(x, z):
        return round(rows / 2 - 0.5 - (x - pos[0]) * focal / z)

    def columns(z):
        ys = centre_y + width * np.linspace(-0.3, 0.3, 5)
        ix = np.rint(cols / 2 - 0.5 - (ys - pos[1]) * focal / z).astype(int)
        if ix.min() < 2 or ix.max() >= cols - 2:
            raise ValueError("top_out_of_view")
        return ix[:, None] + np.arange(-2, 3)

    seed = row_at(lead - 0.060, belt_depth)
    if not 2 <= seed < rows - 2:
        raise ValueError("top_out_of_view")
    z = float(np.median(depth[seed - 2 : seed + 3, columns(belt_depth)]))
    if not 0.005 <= belt_depth - z <= 0.215:
        raise ValueError("top_height_invalid")
    start = row_at(lead - 0.006, z)
    if not 0 <= start < seed:
        raise ValueError("top_out_of_view")
    profiles = np.median(depth[start:, columns(z)], axis=2)
    edges = []
    for profile in profiles.T:
        # A small embossed label or depth noise is not a new parcel. A hole,
        # unobserved tail or isolated discontinuity is not a trustworthy edge.
        breaks = np.flatnonzero(~(np.abs(profile - z) <= 0.004))
        if not breaks.size:
            raise ValueError("top_no_edge")
        end = int(breaks[0])
        tail = profile[end : end + 3]
        if len(tail) != 3 or not np.isfinite(tail).all() or not np.all(tail - z > 0.004):
            raise ValueError("top_ambiguous_edge")
        edges.append(lead - (pos[0] + (rows / 2 - start - end) * z / focal))
    if np.ptp(edges) > 0.008:
        raise ValueError("top_inconsistent_edges")
    return float(np.median(edges)), float(belt_depth - z)


def confirm_extent(gauge, measured):
    if gauge is None:
        raise ValueError("no_gauge_length")
    length, height = gauge
    visual_length, visual_height = measured
    if not 0.12 <= length <= 0.350 or not 0.005 <= height <= 0.215:
        raise ValueError("gauge_out_of_range")
    if not (abs(length - visual_length) <= 0.010 and abs(height - visual_height) <= 0.004):
        raise ValueError("gauge_depth_mismatch")


def retry_offset(length, first, pressures, supply):
    """Allow one small shift only for a partial seal, never for uniform pressure loss."""
    if pressures is None or len(pressures) != 4:
        return None
    if not all(0 < p <= supply for p in pressures) or not (
        min(pressures) < 0.5 * supply and max(pressures) >= 0.8 * supply
    ):
        return None
    # Cup edges extend 60 mm longitudinally. Leave 5 mm at both ends and
    # preserve 10 mm finger clearance for boxes that permit handover.
    low, high = 0.065 - length / 2, length / 2 - (0.125 if length >= 0.20 else 0.065)
    for delta in (0.008, -0.008):
        if low <= first + delta <= high:
            return first + delta
    return None


def forks_clear(position, loads):
    """Three stage and two spread encoders in metres, two force probes in N."""
    return (
        len(position) == 5
        and all(abs(x) < 0.0004 for x in position)
        and len(loads) == 2
        and all(x >= 0 for x in loads)
        and sum(loads) <= 0.1
    )


def sealed(pressures):
    return len(pressures) == 4 and all(44 <= p <= 55 for p in pressures)


class SupportCheck:
    """One attempt only. The physical controller verifies continuous bearing."""

    def __init__(self, spread):
        self.spread = spread
        self.stage = "waiting"
        self.weight = 0.0

    def bearing(self, event, loads, weight, position):
        if event == "loaded" and self.stage == "waiting":
            self.weight = weight
        elif event != "transfer" or self.stage != "loaded":
            self.stage = "failed"
            return
        valid = (
            len(position) == 5
            and all(abs(x - self.spread) < 0.0004 for x in position[3:])
            and type(self.weight) in (int, float)
            and 0.15 <= self.weight <= 30
            and isinstance(loads, (list, tuple))
            and len(loads) == 2
            and all(type(x) in (int, float) and 0.08 * self.weight <= x <= 60 for x in loads)
            and sum(loads) >= 0.65 * self.weight
        )
        self.stage = event if valid else "failed"

    def vacuum(self, valve, pressures):
        if self.stage == "transfer" and valve == "off":
            self.stage = "venting"
        elif self.stage == "venting" and valve == "on":
            self.stage = "regrasp"
        elif self.stage == "regrasp" and pressures is not None:
            self.stage = "resealed" if sealed(pressures) else "failed"

    def finish(self, reason, holding, pressures, position, loads):
        expected = {"held": "loaded", "quarantine_required": "resealed"}
        if (
            self.stage != expected.get(reason)
            or not holding
            or not sealed(pressures)
            or not forks_clear(position, loads)
        ):
            self.stage = "failed"
            return False
        self.stage = "recovered" if reason == "quarantine_required" else "clear"
        return True
