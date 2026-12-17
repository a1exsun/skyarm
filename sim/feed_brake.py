"""One-way emergency observation after the k04 public curtain rejection."""

import math

DURATION = 250
HOLD = 1000


REASONS = ("lost silhouette", "low deck load")


def unsupported(deck, slot):
    if not all(math.isfinite(value) and value >= 0 for value in (deck, slot)):
        raise ValueError("invalid load")
    return deck + slot < 0.10


def schedule(reason, phase, lane, feed, speed):
    """No reservation, restart or arm command is available here."""
    if reason not in REASONS or (phase, lane, feed) != ("unload", "B", 0.0) or not 0 < speed <= 0.15:
        raise ValueError("unregistered stop")
    result = []
    for k in range(DURATION):
        u = 1 - (k + 1) / DURATION
        result.append(speed * u**3 * (10 - 15 * u + 6 * u * u))
    return tuple(result) + (0.0,) * HOLD


def transition(x, ease=0.8, facet=0.1):
    """B entry only. Optical z follows the smooth profile, support follows its chords."""
    s = x - 1.31
    if ease not in (0.8, 1.2) or facet not in (0.05, 0.1) or not 0 <= s <= ease + 1e-12:
        raise ValueError("outside entry")
    curvature = -0.38 / ((5 - ease) * ease)
    left = min(math.floor(s / facet) * facet, ease - facet)
    z = curvature * s * s / 2
    chord = curvature * (left * left / 2 + (s - left) * (left + facet / 2))
    return z, chord, curvature * s, curvature * (left + facet / 2)


def projected_edge(slope):
    """Horizontal change of the leading edge between 8 and 16 mm at fixed pitch."""
    if not math.isfinite(slope):
        raise ValueError("invalid pitch")
    return -0.008 * slope
