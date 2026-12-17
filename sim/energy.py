"""
sim/energy.py
=============
``EnergyAccount`` — one bounded energy reserve per sailfish, together with a
complete record of everything that entered and left it.

The reserve is the only measure of how well fed a sailfish is.  Its hunger in
hunting decisions, its hungry or sated state, and its starvation all follow from
it; nothing counts the time since the last meal.

The unit is the energy a fish spends in one second at rest.  It is a simulation
unit, not a calorie, and the reserve stands for available energy and feeding
motivation together.  It does not model a stomach, digestion, or body fat.

At every moment, up to floating-point rounding::

    reserve   = initial + acquired - requested - overflow + unmet
    requested = supported + unmet

``requested`` is what swimming cost, ``supported`` the part that was paid, and
``unmet`` the part that was not.  ``overflow`` is food energy that did not fit.

A step that the reserve cannot pay in full leaves a ``shortfall``.  A capture in the
same step pays it before anything is stored; that part is also counted in
``settled``.  What is still open when the step ends stays unmet for good: later meals
do not pay old debts.  A fish with a shortfall at the end of a step is ``exhausted``.
It dies while ``sailfish_starvation_enabled``; otherwise it swims on, and ``unmet``
shows that its way of life does not feed it.

Order within one ``Simulation.update()`` step
---------------------------------------------
1. Movement.  The speed limit of a sated fish uses ``sated`` as the previous step
   left it (``Sailfish.update``).
2. ``spend()`` for the whole step, at the speed reached in it, or ``charge()`` with
   the effort of the step (``sailfish_effort_cost_enabled``).
3. ``gain()``, if the fish is credited with a capture in this step.  The meal first
   settles the shortfall of step 2.
4. ``update_sated()``, once, from the reserve that steps 2 and 3 left.
5. Starvation, from ``exhausted`` as steps 2 and 3 left it.  A capture in this step
   saves the fish only if the meal covers the whole shortfall.

So ``sated`` changes at most once per step, and a change acts from the next step.
"""

from __future__ import annotations

import math

# Speed (px/s) at which the speed-dependent cost equals the cost coefficient.
# Fixed on purpose: tied to a configured cruise speed, it would make the same
# swimming speed cost more for a fish that is set up to swim slowly.
REFERENCE_SPEED: float = 250.0


# Cost of braking as a share of the cost of pushing with the same work.  Muscles that
# yield under load use roughly a fifth to a quarter of the energy of muscles that do
# the same work by shortening.  That is known from land animals; nothing has been
# measured for braking fish, so the value is an assumption.
BRAKING_COST: float = 0.25


def steady_cost(speed: float, dt: float, speed_cost: float) -> float:
    """Return the cost of one step of swimming steadily at *speed*.

    Args:
        speed: Speed during the step (px/s).
        dt: Length of the step (simulated seconds).
        speed_cost: Extra cost per second at ``REFERENCE_SPEED``, in units.
    """
    ratio = speed / REFERENCE_SPEED
    return dt * (1.0 + speed_cost * ratio * ratio * ratio)


def effort_cost(work: float, dt: float, speed_cost: float, glide: float) -> float:
    """Return the cost of one step from the work the muscles did in it.

    At a steady speed this equals ``steady_cost()``.  Speeding up costs more, coasting
    costs only the second at rest, and braking costs ``BRAKING_COST`` of the same work
    of pushing.  No energy ever comes back.  Turning at a steady speed is not charged.

    Args:
        work: Work per unit of mass, from ``sim.swimming.swim()``.
        dt: Length of the step (simulated seconds).
        speed_cost: As in ``steady_cost()``.
        glide: Glide length (px), above 0.
    """
    share = work if work >= 0.0 else -BRAKING_COST * work
    return dt + speed_cost * glide / REFERENCE_SPEED ** 3 * share


class EnergyAccount:
    """Energy reserve of one sailfish and the totals that explain it.

    Attributes:
        initial: Reserve at the start of the account.
        reserve: Energy available now, from 0 to the capacity.
        acquired: Energy of all credited captures, before the capacity limit.
        requested: Cost of all swimming, whether or not the reserve covered it.
        supported: Part of ``requested`` that was paid, from the reserve or, for a
            shortfall, by a capture in the same step.
        shortfall: Part of the latest step that is still unpaid.
        settled: Total of all shortfalls that a capture in the same step paid.
        overflow: Energy lost because the reserve was full.
        captures: Number of captures credited to this account.
        sated: True from reaching the upper mark until falling to the lower one.
    """

    __slots__ = ("initial", "reserve", "acquired", "requested", "supported",
                 "shortfall", "settled", "_unmet_before", "overflow", "captures",
                 "sated")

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
        self.shortfall: float = 0.0
        self.settled: float = 0.0
        self._unmet_before: float = 0.0       # shortfalls of all earlier steps
        self.overflow: float = 0.0
        self.captures: int = 0
        self.sated: bool = bool(sated)
        self.update_sated(hungry_below, sated_above)

    @property
    def unmet(self) -> float:
        """Part of ``requested`` that was never paid."""
        return self._unmet_before + self.shortfall

    @property
    def exhausted(self) -> bool:
        """True while part of the latest step is unpaid."""
        return self.shortfall > 0.0

    def spend(self, speed: float, dt: float, speed_cost: float) -> None:
        """Charge one step of steady swimming; see ``steady_cost()``."""
        self.charge(steady_cost(speed, dt, speed_cost))

    def charge(self, cost: float) -> None:
        """Charge *cost* units for one step."""
        paid = min(cost, self.reserve)
        self.requested += cost
        self.supported += paid
        self._unmet_before += self.shortfall
        self.shortfall = cost - paid
        self.reserve -= paid

    def gain(self, amount: float, capacity: float) -> None:
        """Credit one capture worth *amount* units.

        The meal pays the shortfall of this step first, as far as it goes.  The rest
        is stored, up to *capacity*.
        """
        self.captures += 1
        self.acquired += amount
        payment = min(amount, self.shortfall)
        self.shortfall -= payment
        self.settled += payment
        self.supported += payment
        self.reserve += amount - payment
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

    def hunger(self, capacity: float) -> float:
        """Return the empty share of the reserve: 0 when full, 1 when empty."""
        return 1.0 - self.reserve / capacity

    def imbalance(self) -> float:
        """Return how far the account is from balancing, in units.

        The result is the larger of the two deviations from the equations in the
        module description.  Only rounding can make it differ from 0.
        """
        explained = (self.initial + self.acquired - self.requested
                     - self.overflow + self.unmet)
        return max(abs(self.reserve - explained),
                   abs(self.requested - self.supported - self.unmet))
