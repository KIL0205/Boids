"""
sim/threat.py
=============
How near a sailfish must come before a sardine notices it.

A sardine flees every sailfish it notices.  ``sardine_threat_rule`` decides at which
distance ``R`` that happens, with ``F`` = ``radius_flee``:

``"distance"``
    ``R = F``.  The original rule: only the distance counts.
``"speed"``
    ``R = F * sqrt(v / 250)``, where ``v`` is the speed of the sailfish (px/s).
``"approach"``
    ``R = F * sqrt(u / 250)``, but at least ``radius_flee_near``.  ``u`` is the part of
    the sailfish's own velocity that points at the sardine, 0 if it points away.

``R`` is never larger than ``F``, so every rule sees the same direct, fast approach
(250 px/s or more) at the same distance as the original one.

The rule changes the distance only.  Escape direction and strength of flight do not
depend on ``R``: a noticed sailfish counts in full, however near it is.

Both cues use the velocity the sailfish really has at the start of the step.  ``u``
leaves out the motion of the sardine on purpose.  With the speed at which the gap
closes instead, a sardine that flees successfully would stop noticing its pursuer.
Nothing here reads the state, target, or energy of a sailfish.

The square root follows from fleeing when something grows quickly in view.  All numbers
are exploratory, not measured on sardines.

The same rule exists three times, for three ways of computing sardine forces:
``notice_r2()`` (one sardine at a time), ``notice_r2_pairs()`` (NumPy), and the WGSL
shader in sim/sardine_gpu.py.  ``TestSardineThreat`` compares them.
"""

from __future__ import annotations

import math

import numpy as np

# Speed (px/s) at which a sailfish is noticed at the full ``radius_flee``.
REFERENCE_SPEED: float = 250.0


def notice_r2(rule: str, vx: float, vy: float, ux: float, uy: float,
              flee_r2: float, near_r2: float) -> float:
    """Squared distance within which a sardine notices one sailfish.

    Args:
        rule: ``"speed"`` or ``"approach"``.  Callers handle ``"distance"`` themselves.
        vx, vy: Velocity of the sailfish (px/s).
        ux, uy: Unit vector from the sailfish to the sardine, across the world edge if
            that way is shorter.
        flee_r2: ``radius_flee`` squared.
        near_r2: ``radius_flee_near`` squared.  Used by ``"approach"`` only.

    Returns:
        The squared distance (px²), finite for finite input.  It can exceed *flee_r2* only
        if *near_r2* does; callers look no further than ``radius_flee`` anyway.  The
        function has no side effects.
    """
    if rule == "speed":
        return flee_r2 * min(1.0, math.sqrt(vx * vx + vy * vy) / REFERENCE_SPEED)
    toward = vx * ux + vy * uy
    return max(near_r2, flee_r2 * min(1.0, max(0.0, toward) / REFERENCE_SPEED))


def notice_r2_pairs(rule: str, vx: np.ndarray, vy: np.ndarray, ux: np.ndarray,
                    uy: np.ndarray, flee_r2: float, near_r2: float) -> np.ndarray:
    """``notice_r2()`` for many sardine-sailfish pairs at once.

    Args:
        rule, flee_r2, near_r2: As in ``notice_r2()``.
        vx, vy, ux, uy: As in ``notice_r2()``, one entry per pair, all of one shape.

    Returns:
        Array of squared distances (px²) of that shape.  The function has no side effects.
    """
    if rule == "speed":
        return flee_r2 * np.minimum(1.0, np.sqrt(vx * vx + vy * vy) / REFERENCE_SPEED)
    toward = vx * ux + vy * uy
    return np.maximum(
        near_r2, flee_r2 * np.minimum(1.0, np.maximum(0.0, toward) / REFERENCE_SPEED))
