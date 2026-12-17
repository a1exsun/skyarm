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


def top_region(depth, camera, belt_z, centre, size):
    """Return normalized bounds only for a separated, unobstructed top at the stop.

    Inputs are calibrated scan_top range pixels and the PLC estimate. Allow
    4 mm at the perimeter for gauge quantisation and a small residual yaw.
    Check the rear gap at both projected depths to account for parallax.
    """
    pos, rotation, fovy = camera
    if not np.allclose(rotation, np.eye(3), atol=1e-5):
        raise ValueError("top_alignment")
    length, width, height = size
    if not 0.12 <= length <= 0.350 or not 0.005 <= height <= 0.215:
        raise ValueError("gauge_out_of_range")
    if not 0.10 <= width <= 0.42 or not np.isfinite(centre).all():
        raise ValueError("top_side_gaps")
    rows, cols = depth.shape
    f = 0.5 * rows / np.tan(np.deg2rad(fovy) / 2)
    belt = pos[2] - belt_z
    z = belt - height
    if not np.isfinite([*pos, f]).all() or f <= 0 or z <= 0:
        raise ValueError("top_calibration")
    x = (np.arange(cols) + 0.5 - cols / 2) / f
    y = (rows / 2 - np.arange(rows) - 0.5) / f
    rear, front = centre[0] - pos[0] + np.array([-0.5, 0.5]) * length
    low, high = centre[1] - pos[1] + np.array([-0.5, 0.5]) * width
    bounds = (
        0.5 + rear * f / z / cols,
        0.5 - high * f / z / rows,
        0.5 + front * f / z / cols,
        0.5 - low * f / z / rows,
    )
    if min(bounds) < 0.01 or max(bounds) > 0.99:
        raise ValueError("top_clipped")
    band = depth[(y * z > low + 0.004) & (y * z < high - 0.004)]
    face = band[:, (x * z > rear + 0.004) & (x * z < front - 0.004)]
    if not face.size or not np.all(np.abs(face - z) < 0.004):
        raise ValueError("top_occluded")
    edge = min(rear / z, rear / belt)
    gap = band[:, (x > edge - 0.016 / belt) & (x < edge - 0.010 / belt)]
    if not gap.size or not np.all(np.abs(gap - belt) < 0.003):
        raise ValueError("top_not_separated")
    return tuple(map(float, bounds))


def scan_quality(rgb, result, bounds):
    """Reject off-face symbols and clusters of clipped highlights in the inspected area."""
    if bounds is not None:
        x0, y0, x1, y1 = bounds
        h, w = rgb.shape[:2]
        for code in result["codes"] + result["errors"]:
            if len(code["corners"]) != 4 or not all(
                x0 * w <= x <= x1 * w and y0 * h <= y <= y1 * h for x, y in code["corners"]
            ):
                return "outside"
        rgb = rgb[int(y0 * h) : int(y1 * h), int(x0 * w) : int(x1 * w)]
    if result["errors"]:
        return "decode_error"
    # Local clipping, not a global average. At native resolution sample
    # every fourth pixel within 32 px tiles. Threshold awaits optical tests.
    white = (rgb[::4, ::4] >= 254).all(axis=2)
    h, w = white.shape
    if h < 8 or w < 8:
        return "partial"
    tiles = white[: h // 8 * 8, : w // 8 * 8].reshape(h // 8, 8, w // 8, 8)
    if (tiles.sum(axis=(1, 3)) >= 60).any():
        return "glare"
    return "clear"
