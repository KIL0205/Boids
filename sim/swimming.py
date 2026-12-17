"""
sim/swimming.py
===============
How a sailfish's speed follows the speed it wants.

Behavior decides the *wanted* speed: cruise or burst speed, or the lower limits
while handling a capture or sated.  This module decides the *actual* speed.  It is
used while ``sailfish_glide_length`` is above 0; at 0 the limit cuts the speed
within one step (``Boid._clamp_speed``).

One step, from speed ``s0`` with the steering acceleration ``a``:

1. One body, one strength.  The sum of all steering forces is limited to
   ``strongest``, the acceleration of a full chase.
2. The part of ``a`` along the heading changes the speed, the part across it turns
   the fish.
3. A fish does not push itself above the wanted speed ``U``.  While it is faster, it
   does not push at all: drag slows it, ``dv/dt = -v**2 / G``, and backward
   steering brakes on top of that.  Both end at ``U``.
4. Below the minimum speed the fish speeds up, with the strength that the steering
   leaves.  Nothing lifts it there at once.

``G`` is the glide length in pixels.  A fish that only coasts loses speed
exponentially with distance, ``v(x) = v0 * exp(-x / G)``: 63 % over one glide length.
The step uses the exact solution, ``s0 / (1 + s0 * dt / G)``, so the result does not
depend on the step length and the speed can never turn negative.

What this is not: a model of the water.  At or below the wanted speed, steering
forces are *net* accelerations, with drag already overcome.  Drag shows there only in
the work below.  The values are exploratory, not measured on sailfish.

Work
----
``work`` is what the muscles add to the motion in one step, per unit of mass::

    work = (s1**2 - s0**2) / 2  +  s0 * s1 * (s0 + s1) / 2 * dt / G
           change of motion energy    lost to drag

Above 0 the fish pushed, below 0 it braked, and exactly 0 means that it coasted.
``effort_cost()`` in sim/energy.py turns it into energy.
"""

from __future__ import annotations

import math

# Only a numerical safety net, far above every wanted speed.  The rule itself never
# makes a fish faster than it wants to be.
EMERGENCY_SPEED: float = 10_000.0
_EPS: float = 1e-9


def swim(
    vx0: float, vy0: float, vx: float, vy: float, dt: float,
    wanted: float, minimum: float, glide: float, strongest: float,
) -> tuple[float, float, float, bool]:
    """Work out the velocity at the end of one step.

    Args:
        vx0, vy0: Velocity before the step (px/s).
        vx, vy: The same plus all steering forces of the step.
        dt: Length of the step (seconds).
        wanted: Speed the behavior asks for.
        minimum: Lowest swimming speed.  Counts only up to *wanted*.
        glide: Glide length (px), above 0.
        strongest: Largest steering acceleration (px/s^2).

    Returns:
        (vx, vy, work, emergency).  *emergency* is True if the safety net had to act,
        because the input was not finite or faster than ``EMERGENCY_SPEED``.
    """
    s0 = math.hypot(vx0, vy0)
    emergency = False
    if not s0 <= EMERGENCY_SPEED:             # also catches NaN
        emergency = True
        scale = EMERGENCY_SPEED / s0 if math.isfinite(s0) else 0.0
        vx0, vy0 = (vx0 * scale, vy0 * scale) if scale else (0.0, 0.0)
        s0 = math.hypot(vx0, vy0)
        vx, vy = vx0, vy0

    # 1. Sum of all forces
    dvx, dvy = vx - vx0, vy - vy0
    change, most = math.hypot(dvx, dvy), strongest * dt
    if not change <= most:
        if math.isfinite(change):
            dvx *= most / change
            dvy *= most / change
        else:
            emergency = True
            dvx = dvy = 0.0
    wx, wy = vx0 + dvx, vy0 + dvy
    w = math.hypot(wx, wy)

    # 2. Speed from the part along the heading; from rest, whatever the forces give
    speed = s0 + (dvx * vx0 + dvy * vy0) / s0 if s0 > _EPS else w
    if speed <= 0.0:
        speed = w

    # 3. Wanted speed
    speed = min(speed, max(wanted, s0))
    if speed > wanted:
        speed = max(wanted, speed / (1.0 + s0 * dt / glide))

    if w > _EPS:
        hx, hy = wx / w, wy / w               # new heading
    elif s0 > _EPS:
        hx, hy = vx0 / s0, vy0 / s0
    else:
        hx, hy = 1.0, 0.0                     # no heading yet: +x, as in Boid

    # 4. Minimum speed: the highest speed on the new heading that a change of velocity
    #    of at most `most` can reach
    floor = min(minimum, wanted)
    if speed < floor:
        along = hx * vx0 + hy * vy0
        reach = along + math.sqrt(max(0.0, most * most - s0 * s0 + along * along))
        speed = max(speed, min(floor, reach))

    vx, vy = hx * speed, hy * speed
    work = (speed * speed - s0 * s0) / 2.0 + s0 * speed * (s0 + speed) / 2.0 * dt / glide
    return vx, vy, work, emergency
