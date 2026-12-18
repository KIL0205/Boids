"""
sim/threat.py
=============
How near a sailfish must come before a sardine notices it, and which way the sardine flees.

Distance
--------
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

``sardine_threat_rule`` changes the distance only.  Escape direction and strength of
flight do not depend on ``R``: a noticed sailfish counts in full, however near it is.

Both cues use the velocity the sailfish really has at the start of the step.  ``u``
leaves out the motion of the sardine on purpose.  With the speed at which the gap
closes instead, a sardine that flees successfully would stop noticing its pursuer.
Nothing here reads the state, target, or energy of a sailfish.

The square root follows from fleeing when something grows quickly in view.  All numbers
are exploratory, not measured on sardines.

Direction
---------
The escape vector of one sailfish has length 1 and points straight away from it.
``sardine_escape_angle`` (degrees, 0 = off) turns this vector away from the course of the
sailfish, to the side on which the sardine already is::

    h       unit vector along the velocity of the sailfish
    u       unit vector from the sailfish to the sardine
    theta   angle between h and u, 0 (dead ahead) to 180 degrees (directly behind)
    result  the vector at min(theta + angle, 180 degrees) from h, on the side of u

* The turn stops at 180 degrees, parallel to the course and against it.  Turning further
  would send a sardine behind the sailfish across its wake and back again.
* Dead ahead there is no side.  The sideways motion of the sardine itself then decides.
  Without any, it flees straight away.  No random numbers are drawn.
* A sailfish that stands still has no course; nothing is turned.

``sardine_escape_side_hold`` (degrees, 0 = off) widens the region straight ahead of the
sailfish in which the sardine's own sideways motion, not its position, picks the side.
With ``s = h x u`` and ``t = h x own velocity``, after the test for the wake:

    if |s| > max(sin(hold), ON_COURSE)    side of s     (as with 0)
    elif |t| > ON_COURSE                  side of t     (the sardine keeps its own way)
    elif |s| > ON_COURSE                  side of s
    else                                  straight away

With 0 this is the rule above, bit for bit.  If the escape angle is at least ``hold``, it
acts only ahead of the sailfish, within ``hold`` of its course; behind it the wake test
decides first.  It does nothing if the escape angle is 0.  Nothing is remembered: a
sailfish whose course swings past the limit changes the side again.  The value has no
measured source; 12 degrees is under test because the sailfish aims at most about 11
degrees ahead of a fleeing sardine.  ``t`` uses the velocity in px/s, as the original
fallback did, so its sign is that of the sardine's heading.

The turned vector still has length 1.  With several sailfish, each vector is turned for
its own sailfish before they are added; that is not the same as turning the sum.  Nothing
is remembered from step to step.

The idea follows the flee angle of Bartashevich et al. 2024 (Communications Biology,
doi:10.1038/s42003-024-07267-2).  In their model of a school under attack, 30 degrees kept
the predator furthest away; it is not a measured angle.  The rule here is a simplified
adaptation of theirs and not calibrated.

Versions
--------
Both rules exist three times, for three ways of computing sardine forces: here for one pair
(``notice_r2()``, ``turn_escape()``) and for NumPy arrays (``notice_r2_pairs()``,
``turn_escape_pairs()``), and in the WGSL shader in sim/sardine_gpu.py.
``TestSardineThreat`` and ``TestSardineEscapeAngle`` compare them.
"""

from __future__ import annotations

import math

import numpy as np

# Speed (px/s) at which a sailfish is noticed at the full ``radius_flee``.
REFERENCE_SPEED: float = 250.0

# A slower sailfish (px/s) counts as standing still: it has no course to turn away from.
MIN_COURSE_SPEED: float = 1.0

# A sardine is dead ahead if the sine of its angle off the course is at most this
# (0.06 degrees, 0.1 px at 100 px).  Its own sideways speed must exceed the same number
# (px/s) to decide the side.  Large enough for the 32-bit numbers of the graphics card.
ON_COURSE: float = 1e-3


def side_hold(degrees: float) -> float:
    """Limit on ``|h x u|`` below which the sardine's own motion picks the side.

    Args:
        degrees: ``sardine_escape_side_hold``, 0 to 45.

    Returns:
        ``max(sin(degrees), ON_COURSE)``; ``ON_COURSE`` for 0, which is the original rule.
        The function has no side effects.
    """
    return max(math.sin(math.radians(degrees)), ON_COURSE)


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


def turn_escape(ux: float, uy: float, vx: float, vy: float, own_vx: float, own_vy: float,
                cos_a: float, sin_a: float, hold: float = ON_COURSE) -> tuple[float, float]:
    """Escape direction of a sardine from one sailfish, turned away from its course.

    Args:
        ux, uy: Unit vector from the sailfish to the sardine, across the world edge if
            that way is shorter.
        vx, vy: Velocity of the sailfish (px/s).
        own_vx, own_vy: Velocity of the sardine (px/s).  Used only dead ahead.
        cos_a, sin_a: Cosine and sine of the escape angle, which is above 0 and at most
            90 degrees.  Callers handle 0 themselves.
        hold: ``side_hold()`` of ``sardine_escape_side_hold``.  The default is the
            original rule.

    Returns:
        (x, y) of the turned vector, of length 1.  The function has no side effects.
    """
    speed = math.sqrt(vx * vx + vy * vy)
    if speed < MIN_COURSE_SPEED:
        return ux, uy
    hx = vx / speed
    hy = vy / speed
    if hx * ux + hy * uy <= -cos_a:                  # the turn would cross the wake
        return -hx, -hy
    side = hx * uy - hy * ux
    if abs(side) <= hold:
        own = hx * own_vy - hy * own_vx
        if abs(own) > ON_COURSE:
            side = own
        elif abs(side) <= ON_COURSE:
            return ux, uy
    s = sin_a if side > 0.0 else -sin_a
    return cos_a * ux - s * uy, s * ux + cos_a * uy


def turn_escape_pairs(ux: np.ndarray, uy: np.ndarray, vx: np.ndarray, vy: np.ndarray,
                      own_vx: np.ndarray, own_vy: np.ndarray,
                      cos_a: float, sin_a: float,
                      hold: float = ON_COURSE) -> tuple[np.ndarray, np.ndarray]:
    """``turn_escape()`` for many sardine-sailfish pairs at once.

    Args:
        ux, uy, vx, vy, own_vx, own_vy: As in ``turn_escape()``, one entry per pair, all of
            one shape.
        cos_a, sin_a, hold: As in ``turn_escape()``.

    Returns:
        Two arrays of that shape, x and y.  The function has no side effects.
    """
    speed = np.sqrt(vx * vx + vy * vy)
    moving = speed >= MIN_COURSE_SPEED
    speed = np.where(moving, speed, 1.0)
    hx = vx / speed
    hy = vy / speed
    side = hx * uy - hy * ux
    own = hx * own_vy - hy * own_vx
    side = np.where(np.abs(side) > hold, side,
                    np.where(np.abs(own) > ON_COURSE, own,
                             np.where(np.abs(side) > ON_COURSE, side, 0.0)))
    s = np.sign(side) * sin_a
    c = np.where(side != 0.0, cos_a, 1.0)
    wake = hx * ux + hy * uy <= -cos_a
    x = np.where(wake, -hx, c * ux - s * uy)
    y = np.where(wake, -hy, s * ux + c * uy)
    return np.where(moving, x, ux), np.where(moving, y, uy)
