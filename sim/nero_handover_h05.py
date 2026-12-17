"""Offline H05 controls and a separate load-cell feasibility check. No station or execution loop."""

import numpy as np

from sim import nero_handover_h04 as h04

WEIGHT = 0.18 * 9.81


def source_ticks(label, count):
    """Map the extended B clock to the original H04 samples, one-based to include the last target."""
    if label == "lower":
        if count != 1500:
            raise ValueError("unexpected descent schedule")
        # Integral of 1 - 2/3 smoothstep5(t). The 120-tick blend covers 80 old ticks.
        u = np.arange(1, 121) / 120
        blend = 840 + 120 * (u - (2 / 3) * (2.5 * u**4 - 3 * u**5 + u**6))
        return np.r_[1:841, blend, 920 + np.arange(1, 841) / 3, 1201:1501]
    if label in ("unload", "open"):
        active = count * 4 // 5
        return np.r_[np.arange(1, 2 * active + 1) / 2, np.arange(active + 1, count + 1)]
    return np.arange(1, count + 1)


def plan(case):
    """Return H04-compatible nominal arrays. Only precomputed controls can drive the arms."""
    if case not in ("A", "B"):
        raise ValueError("unregistered case")
    phases, arrays = h04.plan()
    if phases["lower"] != [12850, 14350] or len(arrays["ctrl"]) != 15850:
        raise ValueError("H04 schedule changed")
    for axis, close, released in ((7, "grasp", "withdraw"), (15, "close", "leave")):
        section = slice(phases[close][0], phases[released][0])
        arrays["ctrl"][section, axis] = np.interp(arrays["goal"][section, axis], [0.030, 0.045], [0.021, 0.045])
    if case == "A":
        return phases, arrays
    blocks = {key: [] for key in arrays}
    schedule = {}
    cursor = 0
    for label, (start, end) in phases.items():
        ticks = source_ticks(label, end - start)
        schedule[label] = [cursor, cursor + len(ticks)]
        cursor += len(ticks)
        for key, data in arrays.items():
            if len(ticks) == end - start:
                block = data[start:end]
            else:
                base = ticks.astype(int)
                left = start + base - 1
                right = np.minimum(left + 1, end - 1)
                block = data[left] + (ticks - base)[:, None] * (data[right] - data[left])
            blocks[key].append(block)
    return schedule, {key: np.concatenate(values) for key, values in blocks.items()}


def supported(samples, *, release=False):
    """Independent offline design for a stopped, isolated weighing deck. No simulation input.

    Rows: monotonic millisecond timestamp, fresh tared deck load N, gravity-corrected wrist lift N.
    The caller must reject invalid, stale, saturated or moving-platform observations before use.
    """
    values = np.asarray(samples, dtype=float)
    if values.shape != (51, 3) or not np.isfinite(values).all():
        return False
    time, deck, wrist = values.T
    if not np.all(np.diff(time) == 2):
        return False
    threshold = 0.95 if release else 0.20
    return bool(
        np.all(deck >= threshold * WEIGHT)
        and np.all(deck <= 1.05 * WEIGHT)
        and np.all(wrist >= -0.05 * WEIGHT)
        and np.all(abs(deck + wrist - WEIGHT) <= 0.05 * WEIGHT)
        and np.ptp(deck) <= 0.05 * WEIGHT
        and (not release or np.all(abs(wrist) <= 0.05 * WEIGHT))
    )
