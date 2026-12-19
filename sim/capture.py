"""
sim/capture.py
==============
Which sardine within eating range a sailfish can eat when it must be in front of it.

``sailfish_capture_side_reach`` (pixels, ``S``) decides.  At 0 (off) the eating pass in
sim/simulation.py takes the nearest sardine within ``sailfish_eat_radius``, whatever its
direction, and does not use this module unless the mouth zone (below) is on.  Above 0 a
sardine must also lie in a lane ahead of the fish::

    r       from the fish to the sardine, across the world edge if that way is shorter
    h       unit vector along the velocity of the fish
    ahead = h . r                        must be above 0
    side  = | hx * ry - hy * rx |        must be at most S

The region is the front half of the eating circle, cut to a lane ``2 * S`` wide along the
course of the fish.  It is not a cone: its width does not depend on the distance.  From
``S = sailfish_eat_radius`` on, only "ahead" is left of the rule.

* Every sardine in the region counts, whether or not it is the target.  The nearest one is
  eaten, so a nearer sardine outside the region does not protect one inside it.
* ``h`` is the motion the fish really has, after the forces and limits of this step.  It is
  also the direction in which the fish is drawn (``Boid.heading``).  The direction in which
  the fish wants to swim plays no part.
* A fish slower than ``MIN_COURSE_SPEED`` has no course.  Nothing is in front of it.
* ``r`` starts at the position of the fish, the middle of its body: the tip of the drawn
  triangle is 24 px further on (``_boid_verts`` in rendering/renderer.py).  As in the original
  rule, the fish counts where it is after this step and the sardine where it was before it.
* Both limits of size include the limit itself; a sardine exactly level with the fish is not
  ahead.  There is no tolerance: results exactly on a limit depend on the last digit.
* The test runs once per step and does not look at the path in between.

Mouth zone
----------
``sailfish_mouth_front_reach`` (pixels, ``F``, 0 = off) separates touching a sardine from
eating it.  Above 0, a sardine that the rules above would allow must also satisfy::

    0 < ahead <= F      and      side <= sailfish_mouth_side_reach

The nearest one that does is eaten; if there is none, the fish eats nothing, however many
sardines it touches.  The zone is cut out of the region above, so it fits any value of
``sailfish_eat_radius`` and ``sailfish_capture_side_reach``, 0 included.  Course, wrapping,
limits and ties work as above.  A sardine that is touched but not eaten stays unharmed, and
nothing records the touch.

This is the shape of a reach, not a strike: no time, no chance, no injury, no extra cost.
The values of the research reference, 12 px and for the mouth zone 18 px ahead and 6 px
beside, are assumptions and not measured on sailfish.  By default both rules are off.
"""

from __future__ import annotations

import math
from typing import TYPE_CHECKING, Iterable

from sim.threat import MIN_COURSE_SPEED

if TYPE_CHECKING:
    from sim.boid import Boid


def nearest_ahead(
    fish: "Boid", within_range: Iterable["Boid"], side_reach: float,
    width: float, height: float, front_reach: float = math.inf,
) -> "Boid | None":
    """Return the nearest sardine in the lane ahead of *fish*, or None.

    Args:
        fish: The sailfish, after its movement in this step.
        within_range: Sardines within eating range, as ``SpatialHash.query()`` returns them.
            Their places are read from ``_gx`` and ``_gy``, set when the grid was built.
        side_reach: Greatest distance to the side of the course (pixels), from 0.
        width, height: World size (pixels).
        front_reach: Greatest distance ahead (pixels).  Without it, only the eating range
            limits how far ahead a sardine may be.

    Returns:
        The sardine, or None if none is in the lane or the fish has no course.  Of two at
        exactly the same distance the later one wins, as in ``SpatialHash.query_first()``.
        The function has no side effects.
    """
    vx, vy = float(fish.velocity[0]), float(fish.velocity[1])
    speed = math.hypot(vx, vy)
    if not speed >= MIN_COURSE_SPEED:                                    # also catches NaN
        return None
    hx, hy = vx / speed, vy / speed
    x, y = float(fish.position[0]), float(fish.position[1])
    half_w, half_h = width / 2.0, height / 2.0

    best = None
    best_d2 = math.inf
    for prey in within_range:
        dx = prey._gx - x
        dy = prey._gy - y
        if dx > half_w:    dx -= width
        elif dx < -half_w: dx += width
        if dy > half_h:    dy -= height
        elif dy < -half_h: dy += height
        ahead = hx * dx + hy * dy
        if ahead <= 0.0 or ahead > front_reach or abs(hx * dy - hy * dx) > side_reach:
            continue
        d2 = dx * dx + dy * dy
        if d2 <= best_d2:
            best_d2 = d2
            best = prey
    return best
