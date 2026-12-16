"""
sim/energy.py
=============
``EnergyAccount`` — one bounded energy reserve per sailfish, together with a
complete record of everything that entered and left it.

The unit is the energy a fish spends in one second at rest.  It is a simulation
unit, not a calorie, and the reserve stands for available energy and feeding
motivation together.  It does not model a stomach, digestion, or body fat.

At every moment, up to floating-point rounding::

    reserve   = initial + acquired - requested - overflow + unmet
    requested = supported + unmet

``requested`` is what swimming cost, ``supported`` the part the reserve could
pay, and ``unmet`` the part it could not.  ``overflow`` is food energy that did
not fit.  An empty reserve does not stop a fish; ``unmet`` is how that shows.

Order within one ``Simulation.update()`` step
---------------------------------------------
1. Movement.  The speed limit of a sated fish uses ``sated`` as the previous step
   left it (``Sailfish.update``).
2. ``spend()`` for the whole step, at the speed reached in it.
3. ``gain()``, if the fish is credited with a capture in this step.
4. ``update_sated()``, once, from the reserve that steps 2 and 3 left.

So ``sated`` changes at most once per step, and a change acts from the next step.
"""

from __future__ import annotations

import math

# Speed (px/s) at which the speed-dependent cost equals the cost coefficient.
# Fixed on purpose: tied to a configured cruise speed, it would make the same
# swimming speed cost more for a fish that is set up to swim slowly.
REFERENCE_SPEED: float = 250.0


class EnergyAccount:
    """Energy reserve of one sailfish and the totals that explain it.

    Attributes:
        initial: Reserve at the start of the account.
        reserve: Energy available now, from 0 to the capacity.
        acquired: Energy of all credited captures, before the capacity limit.
        requested: Cost of all swimming, whether or not the reserve covered it.
        supported: Part of ``requested`` paid from the reserve.
        unmet: Part of ``requested`` that an empty reserve could not pay.
        overflow: Energy lost because the reserve was full.
        captures: Number of captures credited to this account.
        sated: True from reaching the upper mark until falling to the lower one.
    """

    __slots__ = ("initial", "reserve", "acquired", "requested", "supported",
                 "unmet", "overflow", "captures", "sated")

    def __init__(self, hungry_below: float, sated_above: float, capacity: float,
                 initial: float | None = None, sated: bool = False) -> None:
        """Open an account.

        Args:
            hungry_below: Lower mark.
            sated_above: Upper mark.
            capacity: Largest possible reserve.
            initial: Starting reserve.  None places it halfway between the marks.
            sated: Starting state if *initial* lies between the marks.  At or
                beyond a mark, that mark decides.

        Raises:
            ValueError: If *initial* is not a finite number from 0 to *capacity*.
        """
        start = float(initial) if initial is not None else (
            hungry_below + (sated_above - hungry_below) / 2.0)
        if not 0.0 <= start <= capacity:      # also rejects NaN
            raise ValueError(f"initial reserve must be from 0 to {capacity}, got {initial!r}")
        self.initial: float = start
        self.reserve: float = start
        self.acquired: float = 0.0
        self.requested: float = 0.0
        self.supported: float = 0.0
        self.unmet: float = 0.0
        self.overflow: float = 0.0
        self.captures: int = 0
        self.sated: bool = bool(sated)
        self.update_sated(hungry_below, sated_above)

    def spend(self, speed: float, dt: float, speed_cost: float) -> None:
        """Charge one step of swimming.

        Args:
            speed: Speed during the step (px/s).
            dt: Length of the step (simulated seconds).
            speed_cost: Extra cost per second at ``REFERENCE_SPEED``, in units.
        """
        ratio = speed / REFERENCE_SPEED
        cost = dt * (1.0 + speed_cost * ratio * ratio * ratio)
        paid = min(cost, self.reserve)
        self.requested += cost
        self.supported += paid
        self.unmet += cost - paid
        self.reserve -= paid

    def gain(self, amount: float, capacity: float) -> None:
        """Credit one capture worth *amount* units, storing at most *capacity*."""
        self.captures += 1
        self.acquired += amount
        self.reserve += amount
        self.limit(capacity)

    def limit(self, capacity: float) -> None:
        """Move anything above *capacity* from the reserve to ``overflow``."""
        if self.reserve > capacity:
            self.overflow += self.reserve - capacity
            self.reserve = capacity

    def update_sated(self, hungry_below: float, sated_above: float) -> None:
        """Set ``sated`` from the reserve; between the two marks it stays as it is."""
        if self.reserve >= sated_above:
            self.sated = True
        elif self.reserve <= hungry_below:
            self.sated = False

    def imbalance(self) -> float:
        """Return how far the account is from balancing, in units.

        The result is the larger of the two deviations from the equations in the
        module description.  Only rounding can make it differ from 0.
        """
        explained = (self.initial + self.acquired - self.requested
                     - self.overflow + self.unmet)
        return max(abs(self.reserve - explained),
                   abs(self.requested - self.supported - self.unmet))
