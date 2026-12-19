"""
config/config.py
================
Central configuration for the sardine/sailfish boid simulation.

All tunable parameters live here as a frozen dataclass so they can be
imported by any module.  Change values here; do NOT scatter magic numbers
throughout the codebase.

This file is the authoritative developer reference for all simulation
tuning.  Every field documents its purpose, units, behavioral effect,
interactions with other fields, and recommended tuning guidance.

Override mechanism
------------------
At startup, ``config_io.py`` reads the settings file of the chosen profile
(``main.py --config``; ``boids_overrides.json`` by default), and its values take
the place of the defaults below.  The live config menu (TAB) replaces fields at
runtime.  Neither mechanism changes this file: all changes are ephemeral or
written to the profile's file with the in-app Save (S key).

Defaults, profiles, and the research reference
----------------------------------------------
Settings file and defaults need not agree.  The rules added by the research are off
by default, so that a settings file that does not name them keeps its behaviour;
keep them off.  Where a comment below says "research reference", it means the final
one for short visits: ``config/reference_visit.json``, started with
``main.py --config ref``.  It is a reference for experiments, not a calibrated model.
PROJECT_LOG.md, section 3, lists every research setting with its state.
"""

import math
import numbers
from dataclasses import dataclass


def validate_capture_handling_time(seconds: float) -> None:
    """Check a value for ``SimConfig.sailfish_capture_handling_time``.

    Args:
        seconds: Proposed handling time in simulated seconds.

    Returns:
        None.  The function has no side effects.

    Raises:
        ValueError: If *seconds* is negative, infinite, or not a number (NaN).
        TypeError: If *seconds* is not a real number.
    """
    if not math.isfinite(seconds) or seconds < 0.0:
        raise ValueError(
            "sailfish_capture_handling_time must be finite and >= 0, "
            f"got {seconds!r}"
        )


def validate_handling_speed_mult(mult: float) -> None:
    """Check a value for ``SimConfig.sailfish_handling_speed_mult``.

    Args:
        mult: Proposed share of the normal cruise speed, as a plain factor.

    Returns:
        None.  The function has no side effects.

    Raises:
        ValueError: If *mult* is not above 0 and at most 1, or is NaN.
        TypeError: If *mult* is not a real number.
    """
    if not 0.0 < mult <= 1.0:
        raise ValueError(
            f"sailfish_handling_speed_mult must be > 0 and <= 1, got {mult!r}"
        )


def validate_glide_length(length: float) -> None:
    """Check a value for ``SimConfig.sailfish_glide_length``.

    Args:
        length: Proposed glide length in pixels; 0 switches the mechanism off.

    Returns:
        None.  The function has no side effects.

    Raises:
        ValueError: If *length* is not from 0 to 10,000, or is NaN.
        TypeError: If *length* is not a real number.
    """
    if not 0.0 <= length <= 10_000.0:
        raise ValueError(f"sailfish_glide_length must be from 0 to 10000, got {length!r}")


def validate_target_reach_weight(weight: float) -> None:
    """Check a value for ``SimConfig.sailfish_target_reach_weight``.

    Args:
        weight: Proposed score weight (dimensionless).

    Returns:
        None.  The function has no side effects.

    Raises:
        TypeError: If *weight* is not a real number, or is a bool.
        ValueError: If *weight* is NaN, infinite, below 0, or above 5.
    """
    if isinstance(weight, bool) or not isinstance(weight, numbers.Real):
        raise TypeError(f"sailfish_target_reach_weight must be a number, got {weight!r}")
    if not 0.0 <= weight <= 5.0:                                         # rejects NaN too
        raise ValueError(
            f"sailfish_target_reach_weight must be >= 0 and <= 5, got {weight!r}"
        )


# Allowed range of each target-switching setting: smallest value, whether it is itself
# allowed, and largest value.  Reach times end at 4 s, so a larger gain cannot occur.
TARGET_SWITCH_RANGES: dict[str, tuple[float, bool, float]] = {
    "sailfish_target_switch_gain": (0.0, True, 4.0),
    "sailfish_target_check_interval": (0.0, False, 60.0),
}


def validate_target_switch_setting(name: str, value: float) -> None:
    """Check one target-switching setting of ``SimConfig``.

    Args:
        name: Field name, one of the keys of ``TARGET_SWITCH_RANGES``.
        value: Proposed value in seconds.

    Returns:
        None.  The function has no side effects.

    Raises:
        TypeError: If *value* is not a real number, or is a bool.
        ValueError: If *value* is NaN, infinite, or outside the field's range.
    """
    if isinstance(value, bool) or not isinstance(value, numbers.Real):
        raise TypeError(f"{name} must be a number, got {value!r}")
    low, low_allowed, high = TARGET_SWITCH_RANGES[name]
    if not (low < value <= high or (low_allowed and value == low)):      # rejects NaN too
        raise ValueError(f"{name} must be {'>=' if low_allowed else '>'} {low:g} "
                         f"and <= {high:g}, got {value!r}")


# How a sardine judges a sailfish; meaning of each rule: sim/threat.py.
SARDINE_THREAT_RULES: tuple[str, ...] = ("distance", "speed", "approach")


def validate_threat_rule(rule: str) -> None:
    """Check a value for ``SimConfig.sardine_threat_rule``.

    Args:
        rule: Proposed rule name.

    Returns:
        None.  The function has no side effects.

    Raises:
        TypeError: If *rule* is not a string.
        ValueError: If *rule* is not one of ``SARDINE_THREAT_RULES``.
    """
    if not isinstance(rule, str):
        raise TypeError(f"sardine_threat_rule must be a str, got {rule!r}")
    if rule not in SARDINE_THREAT_RULES:
        raise ValueError(
            f"sardine_threat_rule must be one of {SARDINE_THREAT_RULES}, got {rule!r}")


# Shapes of the zone in which a sardine notices a sailfish (sim/threat.py).
SARDINE_FEAR_SHAPES: tuple[str, ...] = ("circle", "egg")


def validate_fear_shape(shape: str) -> None:
    """Check a value for ``SimConfig.sardine_fear_shape``.

    Args:
        shape: Proposed shape name.

    Returns:
        None.  The function has no side effects.

    Raises:
        TypeError: If *shape* is not a string.
        ValueError: If *shape* is not one of ``SARDINE_FEAR_SHAPES``.
    """
    if not isinstance(shape, str):
        raise TypeError(f"sardine_fear_shape must be a str, got {shape!r}")
    if shape not in SARDINE_FEAR_SHAPES:
        raise ValueError(
            f"sardine_fear_shape must be one of {SARDINE_FEAR_SHAPES}, got {shape!r}")


def validate_fear_trail_seconds(seconds: float) -> None:
    """Check a value for ``SimConfig.sardine_fear_trail_seconds``.

    Args:
        seconds: Proposed length of the trail in seconds of the sailfish's path.

    Returns:
        None.  The function has no side effects.

    Raises:
        TypeError: If *seconds* is not a real number, or is a bool.
        ValueError: If *seconds* is not from 0.1 to 5, or is NaN.
    """
    if isinstance(seconds, bool) or not isinstance(seconds, numbers.Real):
        raise TypeError(f"sardine_fear_trail_seconds must be a number, got {seconds!r}")
    if not 0.1 <= seconds <= 5.0:                                        # rejects NaN too
        raise ValueError(
            f"sardine_fear_trail_seconds must be from 0.1 to 5, got {seconds!r}")


def validate_fear_trail_end(fraction: float) -> None:
    """Check a value for ``SimConfig.sardine_fear_trail_end``.

    Args:
        fraction: Proposed radius at the end of the trail, as a fraction of radius_flee.

    Returns:
        None.  The function has no side effects.

    Raises:
        TypeError: If *fraction* is not a real number, or is a bool.
        ValueError: If *fraction* is not from 0 to 1, or is NaN.
    """
    if isinstance(fraction, bool) or not isinstance(fraction, numbers.Real):
        raise TypeError(f"sardine_fear_trail_end must be a number, got {fraction!r}")
    if not 0.0 <= fraction <= 1.0:                                       # rejects NaN too
        raise ValueError(f"sardine_fear_trail_end must be from 0 to 1, got {fraction!r}")


def validate_fear_ahead(fraction: float) -> None:
    """Check a value for ``SimConfig.sardine_fear_ahead``.

    Args:
        fraction: Proposed reach straight ahead of a sailfish, as a fraction of
            radius_flee.

    Returns:
        None.  The function has no side effects.

    Raises:
        TypeError: If *fraction* is not a real number, or is a bool.
        ValueError: If *fraction* is not from 0.3 to 1, or is NaN.
    """
    if isinstance(fraction, bool) or not isinstance(fraction, numbers.Real):
        raise TypeError(f"sardine_fear_ahead must be a number, got {fraction!r}")
    if not 0.3 <= fraction <= 1.0:                                       # rejects NaN too
        raise ValueError(f"sardine_fear_ahead must be from 0.3 to 1, got {fraction!r}")


def validate_fear_side(fraction: float) -> None:
    """Check a value for ``SimConfig.sardine_fear_side``.

    Args:
        fraction: Proposed reach beside a sailfish, as a fraction of radius_flee.

    Returns:
        None.  The function has no side effects.

    Raises:
        TypeError: If *fraction* is not a real number, or is a bool.
        ValueError: If *fraction* is not from 0.3 to 1, or is NaN.
    """
    if isinstance(fraction, bool) or not isinstance(fraction, numbers.Real):
        raise TypeError(f"sardine_fear_side must be a number, got {fraction!r}")
    if not 0.3 <= fraction <= 1.0:                                       # rejects NaN too
        raise ValueError(f"sardine_fear_side must be from 0.3 to 1, got {fraction!r}")


def validate_flee_near_radius(radius: float) -> None:
    """Check a value for ``SimConfig.radius_flee_near``.

    Args:
        radius: Proposed distance in pixels.

    Returns:
        None.  The function has no side effects.

    Raises:
        TypeError: If *radius* is not a real number, or is a bool.
        ValueError: If *radius* is not from 0 to 10,000, or is NaN.
    """
    if isinstance(radius, bool) or not isinstance(radius, numbers.Real):
        raise TypeError(f"radius_flee_near must be a number, got {radius!r}")
    if not 0.0 <= radius <= 10_000.0:                                    # rejects NaN too
        raise ValueError(f"radius_flee_near must be from 0 to 10000, got {radius!r}")


def validate_capture_side_reach(reach: float) -> None:
    """Check a value for ``SimConfig.sailfish_capture_side_reach``.

    Args:
        reach: Proposed distance in pixels; 0 switches the mechanism off.

    Returns:
        None.  The function has no side effects.

    Raises:
        TypeError: If *reach* is not a real number, or is a bool.
        ValueError: If *reach* is not from 0 to 10,000, or is NaN.
    """
    if isinstance(reach, bool) or not isinstance(reach, numbers.Real):
        raise TypeError(f"sailfish_capture_side_reach must be a number, got {reach!r}")
    if not 0.0 <= reach <= 10_000.0:                                     # rejects NaN too
        raise ValueError(
            f"sailfish_capture_side_reach must be from 0 to 10000, got {reach!r}")


# The two settings of the mouth zone (sim/capture.py), both from 0 to 10,000 px.
MOUTH_REACHES: tuple[str, ...] = ("sailfish_mouth_front_reach", "sailfish_mouth_side_reach")


def validate_mouth_reach(name: str, reach: float) -> None:
    """Check a value for one of the two mouth-zone settings of ``SimConfig``.

    Args:
        name: Field name, one of ``MOUTH_REACHES``.
        reach: Proposed distance in pixels.

    Returns:
        None.  The function has no side effects.

    Raises:
        TypeError: If *reach* is not a real number, or is a bool.
        ValueError: If *reach* is not from 0 to 10,000, or is NaN.
    """
    if isinstance(reach, bool) or not isinstance(reach, numbers.Real):
        raise TypeError(f"{name} must be a number, got {reach!r}")
    if not 0.0 <= reach <= 10_000.0:                                     # rejects NaN too
        raise ValueError(f"{name} must be from 0 to 10000, got {reach!r}")


def validate_pursuit_turn_gain(gain: float) -> None:
    """Check a value for ``SimConfig.sailfish_pursuit_turn_gain``.

    Args:
        gain: Proposed factor for the course error; 1 switches the mechanism off.

    Returns:
        None.  The function has no side effects.

    Raises:
        TypeError: If *gain* is not a real number, or is a bool.
        ValueError: If *gain* is not from 1 to 10, or is NaN.
    """
    if isinstance(gain, bool) or not isinstance(gain, numbers.Real):
        raise TypeError(f"sailfish_pursuit_turn_gain must be a number, got {gain!r}")
    if not 1.0 <= gain <= 10.0:                                          # rejects NaN too
        raise ValueError(f"sailfish_pursuit_turn_gain must be from 1 to 10, got {gain!r}")


def validate_escape_angle(angle: float) -> None:
    """Check a value for ``SimConfig.sardine_escape_angle``.

    Args:
        angle: Proposed angle in degrees.

    Returns:
        None.  The function has no side effects.

    Raises:
        TypeError: If *angle* is not a real number, or is a bool.
        ValueError: If *angle* is not from 0 to 90, or is NaN.
    """
    if isinstance(angle, bool) or not isinstance(angle, numbers.Real):
        raise TypeError(f"sardine_escape_angle must be a number, got {angle!r}")
    if not 0.0 <= angle <= 90.0:                                         # rejects NaN too
        raise ValueError(f"sardine_escape_angle must be from 0 to 90, got {angle!r}")


def validate_escape_side_hold(hold: float) -> None:
    """Check a value for ``SimConfig.sardine_escape_side_hold``.

    Args:
        hold: Proposed angle in degrees.

    Returns:
        None.  The function has no side effects.

    Raises:
        TypeError: If *hold* is not a real number, or is a bool.
        ValueError: If *hold* is not from 0 to 45, or is NaN.
    """
    if isinstance(hold, bool) or not isinstance(hold, numbers.Real):
        raise TypeError(f"sardine_escape_side_hold must be a number, got {hold!r}")
    if not 0.0 <= hold <= 45.0:                                          # rejects NaN too
        raise ValueError(f"sardine_escape_side_hold must be from 0 to 45, got {hold!r}")


# Allowed range of each numeric energy setting: smallest value, whether it is
# itself allowed, and largest value.  The upper bound of 1e6 units is far beyond any
# sensible reserve; it keeps single steps from vanishing in rounding.
ENERGY_RANGES: dict[str, tuple[float, bool, float]] = {
    "sailfish_sated_speed_mult": (0.0, False, 1.0),
    "sailfish_energy_per_capture": (0.0, False, 1e6),
    "sailfish_energy_speed_cost": (0.0, True, 1e6),
    "sailfish_energy_hungry_below": (0.0, True, 1e6),
    "sailfish_energy_sated_above": (0.0, False, 1e6),
    "sailfish_energy_capacity": (0.0, False, 1e6),
}


def validate_energy_setting(name: str, value: float) -> None:
    """Check one numeric energy setting of ``SimConfig`` on its own.

    Args:
        name: Field name, one of the keys of ``ENERGY_RANGES``.
        value: Proposed value.

    Returns:
        None.  The function has no side effects.

    Raises:
        TypeError: If *value* is not a real number, or is a bool.
        ValueError: If *value* is NaN, infinite, or outside the field's range.
    """
    if isinstance(value, bool) or not isinstance(value, numbers.Real):
        raise TypeError(f"{name} must be a number, got {value!r}")
    low, low_allowed, high = ENERGY_RANGES[name]
    if not (low < value <= high or (low_allowed and value == low)):      # rejects NaN too
        raise ValueError(f"{name} must be {'>=' if low_allowed else '>'} {low:g} "
                         f"and <= {high:g}, got {value!r}")


def validate_energy_marks(hungry_below: float, sated_above: float, capacity: float) -> None:
    """Check that the three reserve marks of ``SimConfig`` fit together.

    Args:
        hungry_below: ``sailfish_energy_hungry_below``.
        sated_above: ``sailfish_energy_sated_above``.
        capacity: ``sailfish_energy_capacity``.

    Returns:
        None.  The function has no side effects.

    Raises:
        ValueError: Unless hungry_below < sated_above <= capacity.
    """
    if not hungry_below < sated_above <= capacity:
        raise ValueError(
            "sailfish energy marks must satisfy hungry_below < sated_above <= "
            f"capacity, got {hungry_below!r}, {sated_above!r}, {capacity!r}"
        )


@dataclass(frozen=True)
class SimConfig:
    """Immutable simulation configuration.

    Instantiate once in ``main.py`` and pass into ``Simulation`` /
    ``Renderer``.  All agents hold a reference to the same instance;
    ``apply_config()`` swaps it atomically when the menu edits a value.
    """

    # ═══════════════════════════════════════════════════════════════════
    # WINDOW / RENDERING
    # ═══════════════════════════════════════════════════════════════════

    # Logical window width in pixels.  The window may be resized at runtime
    # via ``Simulation.resize()`` + ``Renderer.on_resize()``; this value is
    # only used at startup and for the initial world-boundary calculation.
    window_width: int = 1400

    # Logical window height in pixels.  Same startup-only caveat as
    # ``window_width``.  Fish positions wrap toroidally inside this boundary.
    window_height: int = 700

    # Target frame rate in frames per second.  The main loop uses a pyglet
    # scheduled update at this rate.  Actual CPU cost scales with agent count,
    # not the target FPS.  Lowering this (e.g. 30) reduces CPU load at the
    # cost of choppier motion; raising it beyond 120 has diminishing returns.
    target_fps: int = 60

    # ═══════════════════════════════════════════════════════════════════
    # POPULATION
    # ═══════════════════════════════════════════════════════════════════

    # Starting number of sardines spawned at simulation launch.  This is not
    # the same as ``sardine_max_count``: the simulation always starts with
    # exactly this many sardines regardless of the cap.  The runtime
    # population then drifts based on starvation and reproduction.
    # CPU cost scales roughly linearly with sardine count because the batched
    # sardine force computation (Phase 4C) dominates the update budget.
    # Values above ~3 000 may cause noticeable frame-rate drops on older
    # hardware; the spatial-hash mitigates but does not eliminate O(n) cost.
    num_sardines: int = 2518

    # Starting number of sailfish spawned at simulation launch.  Sailfish
    # are individually updated (not batched), so their per-fish cost is higher
    # than sardines.  More than ~20 sailfish rarely adds visual interest and
    # can destabilize the ecosystem by wiping out sardines faster than they
    # can reproduce.
    num_sailfish: int = 11

    # ═══════════════════════════════════════════════════════════════════
    # SARDINE MOVEMENT
    # ═══════════════════════════════════════════════════════════════════

    # Maximum swim speed for sardines (pixels per second).  At 1 px ≈ 1 cm,
    # 150 px/s ≈ 1.5 m/s, which is biologically plausible for burst-swimming
    # sardines.  Raising this makes sardines harder to catch but also causes
    # the school to spread out more when fleeing, which can break tight
    # baitball formations.  Lowering it makes sardines easier prey and tends
    # to produce denser, more compact schools.
    # Interaction: sailfish_max_speed should be ≥ 1.3× this value to ensure
    # predators can eventually close on healthy prey.
    sardine_max_speed: float = 150.0

    # Minimum swim speed for sardines (pixels per second).  Prevents sardines
    # from decelerating to a full stop, which would look unnatural and break
    # the flocking physics (zero-velocity fish cannot contribute to alignment).
    # Keep at roughly 30–40% of sardine_max_speed.
    sardine_min_speed: float = 50.0

    # Maximum steering force budget for sardines (pixels per second squared).
    # This is the total steer capacity applied per frame before normalization.
    # The ratio max_force / max_speed ≈ 1.0 produces natural turning arcs; a
    # lower ratio gives sluggish cornering, a higher ratio gives snap-turns.
    # At 60 fps each flocking force contributes roughly weight × max_force × dt
    # pixels/second of velocity change per frame.
    sardine_max_force: float = 150.0

    # ═══════════════════════════════════════════════════════════════════
    # SARDINE FLOCKING (Reynolds rules)
    # ═══════════════════════════════════════════════════════════════════
    #
    # The three core Reynolds rules are applied in priority order:
    #   separation > alignment > cohesion
    # Each weight is a dimensionless multiplier on the steer force contributed
    # by that rule.  Per-frame velocity change ≈ weight × max_force × dt.
    # At 60 fps with max_force=150:  weight 2.0 → ~5 px/s per frame.

    # Separation weight: pushes sardines away from immediate neighbors to
    # prevent overlap.  This is the highest-priority rule — without it schools
    # collapse into a single point.  Increase for more personal space and
    # looser schools; decrease to allow denser packing (risks visual clumping).
    weight_separation: float = 2.0

    # Alignment weight: steers each sardine toward the average heading of
    # its neighbors.  The primary driver of coordinated school turns and
    # polarized waves.  Higher values produce tighter heading lock and faster
    # collective turns; lower values make the school look like a loose swarm.
    weight_alignment: float = 1.2

    # Cohesion weight: pulls each sardine toward the center of mass of its
    # neighbors.  Keeps the school from fragmenting.  Increasing this relative
    # to separation causes fish to pack tighter; decreasing it allows the school
    # to spread into loose, extended formations.
    weight_cohesion: float = 1.2

    # Noise weight: adds a small random force each frame to break perfect
    # symmetry and create organic micro-variation in direction.  Keep ≤ 0.05
    # so noise never dominates a real flocking force.  Set to 0.0 for a
    # deterministic, crystalline school (useful for tests).
    weight_noise: float = 0.02

    # ═══════════════════════════════════════════════════════════════════
    # SARDINE PERCEPTION RADII
    # ═══════════════════════════════════════════════════════════════════
    #
    # Hard constraint: radius_separation < radius_alignment ≤ radius_cohesion.
    # For best spatial-hash performance all radii should be ≤ cell_size so a
    # single 3×3-ring lookup covers all neighbors.  Larger radii require
    # scanning more cells (proportionally more CPU).

    # Radius within which a sardine applies separation force away from each
    # neighbor (pixels).  Roughly 3 sardine body-lengths at the default size.
    # Must be the smallest of the three radii.  Increasing it gives each fish
    # more personal space and produces a looser school overall.
    radius_separation: float = 34.0

    # Radius within which a sardine matches heading with its neighbors
    # (pixels).  Broader than separation so more fish contribute to the
    # school's average direction.  Increasing this tightens heading lock
    # across larger subgroups; decreasing fragments the school into pods.
    radius_alignment: float = 85.0

    # Radius within which a sardine is attracted toward the local center of
    # mass (pixels).  Should be ≥ radius_alignment.  Setting it much larger
    # than alignment causes fish to chase the COM of distant neighbors they
    # cannot see, which collapses the school into one clump.
    radius_cohesion: float = 90.0

    # ═══════════════════════════════════════════════════════════════════
    # SPATIAL HASH / PERFORMANCE
    # ═══════════════════════════════════════════════════════════════════

    # Cell size for the primary sardine spatial hash (pixels).  Neighbor
    # queries scan a 3×3 ring of cells centered on the querying fish.  Setting
    # cell_size ≥ radius_cohesion ensures one ring scan covers all relevant
    # neighbors.  Smaller cells mean more cells to scan per query (slower);
    # larger cells mean each cell contains more fish (slower inner loop).
    # The sweet spot is cell_size ≈ max(radius_alignment, radius_cohesion).
    # Do NOT change this while the simulation is running without also calling
    # Simulation.apply_config() — the grid is rebuilt each frame but the span
    # caches on each sardine are refreshed only in apply_config.
    cell_size: float = 80.0

    # ═══════════════════════════════════════════════════════════════════
    # WORLD BOUNDARY
    # ═══════════════════════════════════════════════════════════════════

    # Boundary wrapping mode.  "wrap" = toroidal: fish that exit one edge
    # re-enter the opposite edge, simulating open ocean without walls.
    # Any other value activates reflective/clamping walls (not fully
    # implemented — "wrap" is strongly recommended for flocking stability).
    boundary: str = "wrap"

    # ═══════════════════════════════════════════════════════════════════
    # SARDINE VISUAL APPEARANCE
    # ═══════════════════════════════════════════════════════════════════

    # Half-length of a sardine's body triangle in pixels.  The rendered body
    # spans roughly 3× this value.  Increasing this makes sardines easier to
    # see individually at large populations; decreasing allows more fish to
    # fit on screen without crowding.  Does not affect any physics radius.
    sardine_size: float = 6.0

    # Background fill color as RGBA bytes (0–255 each).  Default is a
    # deep-water midnight blue.  Applied once per frame via glClear.
    background_color: tuple[int, int, int, int] = (0, 20, 50, 255)

    # ═══════════════════════════════════════════════════════════════════
    # SARDINE COLOR SYSTEM — DRIVER + PALETTE
    # ═══════════════════════════════════════════════════════════════════
    #
    # The color pipeline has two independent stages:
    #   1. Driver: selects a per-fish normalized scalar in [0, 1].
    #   2. Palette: maps that scalar to an RGB color.
    # Cycle driver with the config menu; cycle palette with the V key at runtime.

    # Which kinematic signal drives the per-fish color scalar.
    #   "velocity" — composite of heading direction, forward speed, and
    #                turn rate (legacy default behavior).
    #   "age"      — normalized lifetime: 0.0 at birth → 1.0 at
    #                sardine_age_gradient_seconds.  Older fish appear at
    #                the palette's high end.  Useful for seeing generation
    #                turnover and identifying long-lived individuals.
    sardine_color_driver: str = "velocity"

    # Which color palette maps the scalar to a visible color.
    #   "white"   — static silvery white; driver value ignored.  Best for
    #               performance or when visual color adds no information.
    #   "rainbow" — full HSV wheel (0°–360° mapped to scalar 0–1).
    #   "cool"    — blues / teals / purples; constrained hue band.
    #   "warm"    — reds / oranges / yellows; constrained hue band.
    #   "ocean"   — deep aquatic blue-teal-green; slightly dimmer than cool.
    #   "sunset"  — purples / magentas / pinks with orange wrap.
    #   "mono"    — grayscale; scalar maps to brightness only.
    sardine_color_palette: str = "cool"

    # Per-channel weights for the velocity color driver.  All are
    # dimensionless multipliers; 0.0 disables that channel entirely.

    # How strongly the sardine's heading direction (angle) cycles through the
    # palette hue.  1.2 means one full palette cycle per full rotation.
    # Increase for rapid color cycling as fish change direction; set to 0 to
    # remove heading contribution entirely.
    vel_color_heading_weight: float = 1.2

    # How strongly forward speed shifts the hue.  At weight=1 a sardine at
    # max speed offsets hue by roughly ¼ of the palette wheel.  Increase for
    # stronger speed-to-color mapping; useful for identifying fast-fleeing fish.
    vel_color_speed_weight: float = 1.2

    # How strongly turning rate desaturates the color.  Higher values make
    # sharply-turning fish appear washed-out, highlighting panic maneuvers.
    # Keep ≤ 2.0 to avoid all fish looking white during normal swimming.
    vel_color_turn_weight: float = 1.4

    # Exponential moving average coefficient for the per-fish turn-rate
    # estimate used by vel_color_turn_weight.  Range [0, 0.99].  Values
    # close to 1.0 give heavy smoothing (slow response); values near 0 make
    # turn color react immediately but look jittery.  0.84 is a good balance.
    vel_color_smoothing: float = 0.84

    # Age normalization window in seconds for the "age" color driver.  A
    # sardine exactly this old maps to a normalized scalar of 1.0.  Fish
    # older than this clamp to 1.0.  Decrease to see generational turnover
    # faster; increase to stretch the gradient over longer lifespans.
    sardine_age_gradient_seconds: float = 60.0

    # ═══════════════════════════════════════════════════════════════════
    # SAILFISH MOVEMENT
    # ═══════════════════════════════════════════════════════════════════

    # Maximum cruise speed for sailfish in pixels per second.  Real sailfish
    # reach ~3× sardine sprint speed; 250 px/s (≈ 1.67× sardine max) keeps
    # pursuits visible and competitive without making sardines impossible to
    # catch.  Increasing this accelerates repositioning during orbit and
    # makes herding pressure more effective; too high causes sailfish to
    # overshoot baitballs and miss strikes.
    # Interaction: should remain ≥ 1.3× sardine_max_speed for reliable prey
    # acquisition.  During burst attacks this is further multiplied by
    # sailfish_burst_speed_mult.
    sailfish_max_speed: float = 250.0

    # Minimum swim speed for sailfish in pixels per second.  Prevents full
    # stops that would break flocking physics.  Keep at roughly 30–35% of
    # sailfish_max_speed.  If set too high sailfish cannot slow down for
    # tight baitball orbit work and will overshoot their slots.
    sailfish_min_speed: float = 80.0

    # Maximum steering force for sailfish in pixels per second squared.
    # force / speed = 0.48 < sardine's 1.0, giving sailfish wider, less
    # snappy turning arcs — more like a large predatory fish and less like a
    # nimble sardine.  Increasing this allows tighter turns during orbit but
    # can produce jittery heading changes.  During burst attacks this is
    # multiplied by sailfish_burst_force_mult.
    sailfish_max_force: float = 120.0

    # Glide length of a sailfish in pixels: how far it coasts.  A fish that is faster
    # than it wants to be loses 63 % of its speed over this distance (more over each
    # further one), and brakes on top of that where its steering points backwards.
    #     0         off: speed limits cut the speed within one step, as before
    #     250-1000  the range that was studied; 500 in the research reference
    # Above 0 the sum of all steering forces is also limited to that of a full chase
    # (sailfish_max_force times the larger pursuit weight, times the burst multiplier in
    # a burst), and a fish below sailfish_min_speed speeds up instead of jumping there.
    # What the fish wants to do does not change.  Details: sim/swimming.py.  The value
    # is exploratory; it has not been measured for sailfish.  From 0 to 10,000.
    sailfish_glide_length: float = 0.0

    # Detection radius within which a sailfish can see sardines and begin
    # tracking the school center-of-mass (pixels).  This is the outermost
    # awareness boundary.  All sardines within this range are visible to the
    # sailfish and contribute to COM calculations and baitball detection.
    # Increasing it causes predators to engage schools earlier and remain
    # active longer; decreasing it creates more patrol time between hunts.
    # Performance note: this is the radius used for the sardine-grid query
    # inside each sailfish's _compute_forces — large values scan more cells.
    radius_sailfish_awareness: float = 350.0

    # Force weight on the long-range COM-pursuit steer applied in
    # TRACK_SCHOOL state.  This is the "heading toward the school" force.
    # Higher values make sailfish converge on schools faster; lower values
    # give a more casual approach.  During ORBIT_BAITBALL a reduced fraction
    # (0.35×) of this is still applied as a loose centering bias.
    weight_pursuit: float = 1.6

    # ═══════════════════════════════════════════════════════════════════
    # SAILFISH STATE MACHINE — INDIVIDUAL TARGET LOCK
    # ═══════════════════════════════════════════════════════════════════

    # Radius within which a sailfish locks onto an individual sardine for
    # predictive interception pursuit (pixels).  Must be smaller than
    # radius_sailfish_awareness.  When baitball herding is active, lock
    # acquisition is suppressed unless the target is on the baitball edge
    # (controlled by sailfish_target_lock_suppressed_near_baitball).
    # Smaller values make individual lock harder to acquire, keeping sailfish
    # in COM-pursuit mode longer; larger values cause early lock-on before
    # the fish is really close, which can be less effective than baitball
    # herding when a dense school is present.
    sailfish_target_acquire_radius: float = 150.0

    # Distance at which an existing individual lock is released (pixels).
    # If the locked sardine drifts beyond this radius the lock breaks and the
    # sailfish returns to TRACK_SCHOOL.  Should be meaningfully larger than
    # sailfish_target_acquire_radius (ideally 1.5–2× so targets are not
    # immediately re-acquired after a brief escape).
    sailfish_target_drop_radius: float = 260.0

    # Maximum duration (seconds) of a single individual target lock before
    # the sailfish automatically releases and re-evaluates.  Prevents stale
    # lock-on when a sardine leads the predator on a long chase without
    # getting close enough for a burst.  The sailfish may immediately
    # re-acquire the same or a different target on the next evaluation.
    sailfish_target_lock_time: float = 4.0

    # Look-ahead cap (seconds) for predictive interception in TARGET_LOCK
    # and BURST_ATTACK states.  The intercept point is computed as the
    # sardine's current position + velocity × min(dist/sailfish_speed,
    # prediction_time).  A larger cap allows longer-range prediction but
    # overshoots when the sardine changes direction sharply.  0.25 s is
    # conservative enough to handle most evasive maneuvers while still
    # leading the target.
    sailfish_prediction_time: float = 0.25

    # Course correction in TARGET_LOCK and BURST_ATTACK.  1 = off: the fish steers
    # towards the predicted point itself (original rule), and corrects a small
    # course error with only a small part of its strength.  Above 1, it steers as if
    # the error were this many times as large, up to 90 degrees; from 90 degrees on
    # nothing changes.  So it uses its full strength at smaller errors (at 3, from
    # about 10 instead of 29 degrees).  The greatest steering force, the top speed,
    # and the tightest turn stay the same (sim/sailfish.py, sharpen_turn).
    # A sated fish that still follows a sardine steers as with 1.
    # Research reference: 3, together with the mouth zone (sailfish_mouth_front_reach).
    # The value was chosen for the simulation and not measured on sailfish.  Must be from
    # 1 to 10.  Takes effect at once.
    sailfish_pursuit_turn_gain: float = 1.0

    # Force weight on the individual-target predictive pursuit steer.
    # Slightly higher than weight_pursuit so close-in chasing is more
    # decisive than the long-range COM approach.  Values around 2.0 produce
    # tight, intentional pursuit; much higher values cause overshooting.
    weight_target_pursuit: float = 2.0

    # When True, suppresses new individual TARGET_LOCK acquisition while a
    # dense baitball is active, unless the candidate sardine is in the
    # outer edge band (see sailfish_baitball_edge_band_width).  This prevents
    # sailfish from abandoning the cooperative herding formation to chase
    # individual sardines deep in the school.  Set False to allow individual
    # lock regardless of baitball state (reverts to pre-baitball behavior).
    sailfish_target_lock_suppressed_near_baitball: bool = True

    # ═══════════════════════════════════════════════════════════════════
    # SAILFISH STATE MACHINE — BURST ATTACK
    # ═══════════════════════════════════════════════════════════════════

    # Distance (pixels) from a locked target that triggers a burst sprint.
    # When the target enters this radius the sailfish switches from sustained
    # pursuit to a short-duration high-speed burst.  Smaller values delay the
    # burst until the fish is very close (precise but harder to trigger);
    # larger values start the burst early (wastes speed on a longer sprint).
    sailfish_burst_trigger_radius: float = 90.0

    # Duration of a single burst in seconds.  Long enough to close on typical
    # evasive sardines but short enough that the energy cost (recovery period)
    # is meaningful.  Set to 0.0 to disable bursts entirely — the sailfish
    # will still pursue in TARGET_LOCK but never escalate to BURST_ATTACK.
    sailfish_burst_duration: float = 0.6

    # Cooldown between consecutive bursts (seconds).  After a burst ends the
    # sailfish enters RECOVER for sailfish_recovery_duration, then must wait
    # an additional burst_cooldown before the next burst can fire.  Longer
    # cooldowns space out attacks realistically; too short allows continuous
    # sprinting which makes sailfish nearly impossible to escape.
    sailfish_burst_cooldown: float = 5.0

    # Speed multiplier during a burst attack, applied on top of
    # sailfish_max_speed.  1.45× gives a 45% speed boost — enough to
    # decisively close on a fleeing sardine.  Values above ~1.8 risk
    # overshooting the target within a single frame step.
    sailfish_burst_speed_mult: float = 1.45

    # Force multiplier during a burst attack, applied on top of
    # sailfish_max_force.  Higher values allow tighter turning at burst speed,
    # which is important for tracking evasive sardines.  Tune alongside
    # burst_speed_mult: high speed with low force means the sailfish will
    # overshoot turns; matched values (both ~1.5×) produce clean interception.
    sailfish_burst_force_mult: float = 1.6

    # ═══════════════════════════════════════════════════════════════════
    # SAILFISH STATE MACHINE — RECOVERY
    # ═══════════════════════════════════════════════════════════════════

    # Duration of the RECOVER state after a burst or baitball strike ends
    # (seconds).  During recovery the sailfish moves at normal speed toward
    # the school COM but cannot lock a new target or trigger another burst.
    # This models post-sprint fatigue and creates a natural rhythm of attack
    # → rest → reposition.  If a baitball is still active when recovery ends,
    # the sailfish preferentially returns to ORBIT_BAITBALL.
    sailfish_recovery_duration: float = 1.5

    # Time (seconds) a sailfish can stay in TRACK_SCHOOL without seeing any
    # sardines before falling back to PATROL wander.  This handles the case
    # where sardines move out of awareness range mid-chase.  Shorter values
    # produce more alert-then-patrol cycling; longer values make sailfish
    # persist in the pursuit mindset even when the school is temporarily
    # hidden.
    sailfish_no_sardines_timeout: float = 5.0

    # ═══════════════════════════════════════════════════════════════════
    # BAITBALL DETECTION
    # ═══════════════════════════════════════════════════════════════════
    #
    # The baitball detector scans the sardine spatial hash each frame to find
    # dense clusters.  It is O(occupied cells × neighborhood), not O(n²), so
    # it scales safely with large sardine populations.  Detected baitballs are
    # pushed to every sailfish via set_baitball_context() before their update.

    # Master toggle for baitball detection and all cooperative sailfish
    # behavior that depends on it (herding, orbit, baitball strikes).
    # Disabling this reverts sailfish to fully independent individual hunters.
    sailfish_baitball_enabled: bool = True

    # Spatial radius (pixels) used by the baitball detector to scan for
    # sardine clusters.  Each occupied grid cell is tested against its
    # neighbors within this radius to count local sardine density.  Larger
    # values detect more diffuse clusters; too large and nearly any school
    # qualifies as a "baitball," making the cooperative herding trigger too
    # frequently.  Should be tuned so only genuinely dense schools trigger.
    sailfish_baitball_detection_radius: float = 120.0

    # Minimum number of sardines that must be present within the detection
    # radius to register a baitball.  Prevents very small groups from
    # triggering cooperative herding, which would waste all sailfish on a
    # handful of fish.  Increase for more selective baitball detection.
    sailfish_baitball_min_sardines: int = 24

    # Minimum density score (sardines / radius) for a cluster to be
    # recognized as a baitball.  The score normalizes for cluster size, so a
    # small tight ball can qualify while a large diffuse school cannot.
    # Typical range: 0.1 (loose) to 0.5 (very tight).  Increase to require
    # tighter packing before sailfish cooperate; decrease to trigger herding
    # on more diffuse schools.
    sailfish_baitball_density_threshold: float = 0.24

    # How long (seconds) a sailfish remembers a previously detected baitball
    # after it disappears from the current frame's detection results.  This
    # handles transient detection gaps when sardines rearrange.  Set to 0.0
    # to require continuous detection (more reactive but less stable orbits).
    sailfish_baitball_memory_seconds: float = 1.8

    # ── Post-detection candidate merging ──────────────────────────────────
    #
    # The per-cell detector generates one candidate baitball per occupied
    # grid cell, so a single large school can produce many overlapping
    # candidates.  The merge pass collapses them into one stable baitball.
    #
    # Two candidates A and B are merged when either condition is true:
    #   center_dist < merge_distance_multiplier × max(r_A, r_B)   [near]
    #   center_dist < (r_A + r_B) × merge_overlap_threshold        [overlap]
    # The merged baitball uses count-weighted center and the smallest
    # enclosing radius from that center.  Merge is greedy, strongest
    # candidate (density × count) first.

    # Multiplier applied to the larger radius to form the "near" merge
    # distance test.  1.2 means "merge if centers are within 1.2 × max
    # radius."  Raise to merge more aggressively (good for elongated schools);
    # lower to keep slightly separated clusters as distinct baitballs.
    sailfish_baitball_merge_distance_multiplier: float = 0.8

    # Overlap fraction for the second merge test: merge if the circles
    # overlap by more than this fraction of their combined radii.  0.55
    # means the centers must be within 55 % of (r_A + r_B), i.e. more than
    # 45 % overlap.  Raise toward 1.0 to merge all touching circles; lower
    # to require substantial overlap before merging.
    sailfish_baitball_merge_overlap_threshold: float = 0.2

    # Maximum number of distinct baitballs returned after merging.  Replaces
    # the old hardcoded cap of 4.  Raise to support large worlds with many
    # genuinely separate dense schools; lower to keep sailfish cooperation
    # focused on fewer targets.
    sailfish_baitball_max_final_baitballs: int = 6

    # Maximum radius (pixels) a merged baitball may grow to before it is
    # locked from accepting further candidates.  Once a merged baitball
    # reaches this size it stays segmented — subsequent candidates that would
    # push it larger instead start a new baitball (if the cap allows) or are
    # discarded.  This prevents a giant map-scale school from collapsing into
    # one enormous entity and keeps sailfish behavior localized to distinct
    # sub-clusters.  Set to 0 to disable the limit (no maximum radius).
    sailfish_baitball_max_merge_radius: float = 400.0

    # ═══════════════════════════════════════════════════════════════════
    # PROTO-COLLABORATION / TURN-TAKING
    # ═══════════════════════════════════════════════════════════════════
    #
    # Sailfish take turns striking rather than all attacking simultaneously.
    # A frame-level count of active baitball attackers (injected by
    # Simulation into each sailfish) gates new strike attempts.

    # Orbit patience: minimum seconds in ORBIT_BAITBALL before a sailfish
    # may attempt any strike (center pass-through or edge target).  Enforces
    # patient positioning before attacking — prevents fish from immediately
    # striking on entering orbit.  Each fish randomizes this by adding a
    # jitter value (see sailfish_baitball_patience_jitter_seconds).
    sailfish_baitball_patience_seconds: float = 3.5

    # Hard minimum orbit time that cannot be reduced by negative jitter
    # (seconds).  Even the most impatient fish (maximum negative jitter) will
    # orbit for at least this long before striking.
    sailfish_baitball_min_orbit_seconds: float = 2.5

    # Per-fish patience randomization range (seconds).  Each fish's actual
    # patience goal = patience_seconds + uniform(−jitter, +jitter), clamped
    # to min_orbit_seconds.  Higher jitter causes fish to strike at different
    # times, creating the staggered turn-taking pattern.
    sailfish_baitball_patience_jitter_seconds: float = 1.2

    # Group-level strike cooldown (seconds).  After any sailfish launches a
    # baitball strike, all sailfish see this cooldown and cannot initiate a
    # new group attack until it expires.  This is the primary mechanism that
    # enforces turn-taking across the whole group.  Increase for longer pauses
    # between any two consecutive attacks; decrease for more frequent strikes.
    # Interaction: should be longer than sailfish_recovery_duration so the
    # attacker has time to recover before the next fish strikes.
    sailfish_baitball_strike_group_cooldown_seconds: float = 4.5

    # ═══════════════════════════════════════════════════════════════════
    # BAITBALL STRIKE — EDGE TARGET MODE
    # ═══════════════════════════════════════════════════════════════════
    #
    # After sufficient orbit patience, a sailfish may switch to TARGET_LOCK
    # on a sardine in the outer band of the baitball.  This is the more
    # common strike type; center pass-throughs are rarer.

    # LEGACY / NOT READ — formerly used as the per-second probability that an
    # orbit-ready sailfish launches an edge target strike.  Superseded by the
    # query_hunting_target() scoring system (2026-05-08): edge-target opportunities
    # are now scored and compared against cooperative baitball pressure rather than
    # rolled as an independent per-frame probability.  Retained for backward
    # compatibility with boids_overrides.json files and test fixtures that may set
    # it; the value has zero effect on simulation behaviour.
    sailfish_baitball_edge_target_chance: float = 0.14  # DEAD — zero behavioral effect

    # Per-second probability that an orbit-ready sailfish launches a center
    # pass-through strike.  Should be lower than edge target chance to make
    # center passes a relatively rare dramatic event (roughly 1:2 ratio with
    # edge strikes in practice).
    sailfish_baitball_center_strike_chance: float = 0.06

    # Width of the "edge band" around the baitball perimeter from which edge
    # targets are selected (pixels).  Only sardines at a distance from the
    # baitball center between (baitball.radius − edge_band_width) and
    # baitball.radius are eligible.  Increasing this widens the zone and
    # makes more sardines eligible; decreasing it restricts attacks to the
    # outermost shell only.  Should be smaller than the baitball radius to
    # prevent targets from the school interior being selected.
    sailfish_baitball_edge_band_width: float = 18.0

    # ═══════════════════════════════════════════════════════════════════
    # BAITBALL ORBIT FORCE MODEL
    # ═══════════════════════════════════════════════════════════════════

    # Orbit radius multiplier used specifically in ORBIT_BAITBALL state
    # (separate from the deprecated sailfish_herding_radius_multiplier).
    # Values > 1.0 place sailfish outside the school perimeter.  1.95×
    # positions fish at 95% beyond the school edge — enough standoff that
    # the school has breathing room and sardines are less likely to scatter
    # from fleet radius alone, keeping baitballs looser and more stable.
    sailfish_baitball_orbit_radius_multiplier: float = 1.95

    # Force weight on the tangential (circling) component of orbit motion.
    # Positive values make sailfish circle the baitball perimeter; higher
    # values increase the circling speed relative to the slot-hold force.
    # Setting to 0.0 makes fish sit statically at their slots (no orbit).
    # The tangential direction is determined per-fish by _orbit_dir.
    sailfish_baitball_orbit_tangent_strength: float = 0.95

    # Base inward pressure force weight.  Applies a mild push toward the
    # baitball center from the orbit position, helping compress the school.
    # This is the PRIMARY tuning dial for inward pressure — set it to the
    # desired force level.  It is then capped by sailfish_baitball_max_inward_pressure
    # (the absolute safety ceiling) and tapered by the inner falloff.
    # Accessible via the config menu "Orbit inward" control.
    # Keep low (0.10–0.25) to avoid translating the whole baitball across
    # the screen.  Most containment should come from the orbit slot force.
    sailfish_baitball_inward_pressure_strength: float = 0.12

    # Random angular jitter applied to each fish's orbit angle each frame
    # (scaled by this value, in radians).  Adds micro-variation to the orbit
    # position, preventing a rigid geometric ring.  Higher values produce
    # more organic spread; too high causes fish to drift away from their
    # intended slot entirely.
    sailfish_baitball_slot_jitter: float = 0.22

    # Base angular velocity of the orbit ring (radians per second).  Each
    # sailfish's actual orbit speed is this value multiplied by its personal
    # _orbit_speed_mult (set at spawn).  Slower values give more patient,
    # stationary containment; faster values produce visible rotation of the
    # whole group (which looks like flocking, not hunting).  Keep ≤ 0.5 for
    # hunting realism; 0.0 disables orbit rotation for static containment.
    sailfish_baitball_orbit_rotation_speed: float = 0.38

    # ═══════════════════════════════════════════════════════════════════
    # BAITBALL HERDING / COOPERATIVE ORBIT — SLOT ASSIGNMENT
    # ═══════════════════════════════════════════════════════════════════
    #
    # When a baitball is detected, sailfish enter ORBIT_BAITBALL and are
    # assigned stable angular slots around the perimeter.  The slot system
    # distributes sailfish evenly by default but each fish has per-fish
    # variation (speed, radius, direction) to prevent conga-line orbiting.

    # Master toggle for cooperative herding / slot-orbit behavior.
    # When False, sailfish ignore baitballs and hunt individually.
    sailfish_herding_enabled: bool = True

    # DEPRECATED — not referenced by sailfish.py.  The effective orbit radius
    # multiplier is sailfish_baitball_orbit_radius_multiplier (BAITBALL ORBIT
    # FORCE MODEL section).  This field is retained only for backward
    # compatibility with saved boids_overrides.json files that include it;
    # changing its value has no effect on simulation behaviour.
    sailfish_herding_radius_multiplier: float = 1.35

    # Slot-hold force weight (dimensionless multiplier on the steer toward
    # the assigned orbit slot target position).  This is the primary force
    # keeping each sailfish at its designated angular position around the
    # baitball.  Increase for tighter slot adherence; decrease for a looser,
    # more drifting orbit.  Excessively high values cause fish to snap
    # rigidly to their slots and negate the per-fish variation system.
    sailfish_herding_pressure_strength: float = 0.95

    # LEGACY / NOT READ — superseded by sailfish_baitball_slot_jitter (BAITBALL
    # ORBIT FORCE MODEL section), which drives the per-fish angular jitter in
    # _apply_herding_pressure().  This field is retained only for backward
    # compatibility with saved boids_overrides.json files that include it;
    # changing its value has no effect on simulation behaviour.
    sailfish_herding_slot_jitter: float = 0.35  # DEAD — zero behavioral effect

    # Minimum number of sailfish required before cooperative herding
    # activates.  Below this count, individual hunting is more efficient.
    # Keep ≥ 2; a single herding sailfish cannot create meaningful pressure.
    sailfish_herding_min_sailfish: int = 3

    # ═══════════════════════════════════════════════════════════════════
    # BAITBALL STRIKE — CENTER PASS-THROUGH MODE
    # ═══════════════════════════════════════════════════════════════════
    #
    # The less common strike type: a sailfish at high speed straight through
    # the baitball center on a fixed exit line, eating any sardines contacted
    # along the way.  Uses BAITBALL_STRIKE state (distinct from TARGET_LOCK).

    # Master toggle for center pass-through strikes.  When False, sailfish
    # can only use edge target strikes and never enter BAITBALL_STRIKE state.
    sailfish_baitball_strike_enabled: bool = True

    # Minimum baitball density score required to permit a center pass-through
    # strike.  Higher than the detection threshold — only very dense, compact
    # schools are worth a high-speed center pass.  Increase for more
    # selective center strikes.
    sailfish_baitball_strike_density_threshold: float = 0.34

    # LEGACY / NOT READ — formerly used as the single strike-chance probability.
    # Superseded by sailfish_baitball_center_strike_chance (per-second probability
    # for center pass-through strikes) and the query_hunting_target() scoring
    # system (for edge target selection introduced 2026-05-08).  No active code
    # path in sailfish.py or simulation.py reads this field.  Retained ONLY for
    # backward compatibility with boids_overrides.json files and test fixtures that
    # may set it; the value has zero effect on simulation behaviour.
    sailfish_baitball_strike_chance: float = 0.08  # DEAD — zero behavioral effect

    # Speed multiplier during a center pass-through strike.  Applied on top
    # of sailfish_max_speed for the duration of the BAITBALL_STRIKE state.
    # Higher values produce a more dramatic burst through the school; too
    # high risks overshooting the exit point within a single frame step.
    sailfish_baitball_strike_speed_multiplier: float = 1.55

    # Duration of the BAITBALL_STRIKE state (seconds).  If the sailfish
    # reaches its exit point before this timer expires, it exits early.  If
    # the timer runs out first, it also exits.  0.75 s is long enough to
    # cross a typical baitball at strike speed.
    sailfish_baitball_strike_duration_seconds: float = 0.75

    # Per-fish cooldown after a center pass-through strike (seconds).  During
    # this time the sailfish cannot initiate another center strike or baitball
    # attack.  Interacts with the group cooldown; the effective wait is
    # max(individual_cooldown, group_cooldown).
    sailfish_baitball_strike_cooldown_seconds: float = 5.0

    # Distance beyond the baitball center the sailfish aims for as its exit
    # point (pixels).  The exit point is computed as baitball_center +
    # approach_direction × (baitball.radius + exit_distance).  Larger values
    # push the exit point deeper past the school, producing a longer transit;
    # smaller values exit sooner (shorter pass, fewer contacts).
    sailfish_baitball_strike_exit_distance: float = 36.0

    # ═══════════════════════════════════════════════════════════════════
    # ANTI-CONGA-LINE ORBIT VARIATION
    # ═══════════════════════════════════════════════════════════════════
    #
    # Each sailfish receives per-fish random multipliers at spawn that
    # persist for its lifetime.  These break the synchronized ring rotation
    # that produces a conga-line effect where all fish follow the same path
    # one after another.

    # Range of per-fish orbit speed variation.  Each fish's orbit speed
    # is multiplied by a random value drawn from [1 - jitter, 1 + jitter].
    # 0.55 means individual fish orbit at 45%–155% of the base orbit speed,
    # causing them to naturally drift apart over time.  Set to 0.0 for
    # perfectly synchronized rotation (conga-line behavior).
    sailfish_orbit_speed_jitter: float = 0.55

    # Range of per-fish orbit radius variation.  Each fish's orbit radius is
    # multiplied by a random value drawn from [1 - jitter, 1 + jitter].
    # 0.22 means individual fish orbit at 78%–122% of the target radius,
    # giving the ring a loose radial spread rather than a perfect circle.
    sailfish_orbit_radius_jitter: float = 0.22

    # Fraction of sailfish assigned counter-clockwise orbit direction at
    # spawn.  The remainder orbit clockwise.  0.35 means roughly 35% CCW and
    # 65% CW.  Having a mix of directions is the single most effective way to
    # prevent a conga line — fish orbiting in opposite directions cannot form
    # a synchronized following chain.  0.5 = half each way; 0.0 = all CW.
    sailfish_orbit_ccw_fraction: float = 0.35

    # ═══════════════════════════════════════════════════════════════════
    # SAILFISH LATERALIZATION (stable per-fish attack side preference)
    # ═══════════════════════════════════════════════════════════════════

    # Master toggle for per-fish lateralization.  When True each sailfish
    # receives a stable attack_side preference (LEFT = -1 or RIGHT = +1) and
    # a lateralization_bias strength at spawn.  These persist for the fish's
    # lifetime and bias: (a) which side of the baitball the fish approaches
    # from when selecting edge targets, and (b) which side of center the
    # pass-through corridor is offset toward during center strikes.  The bias
    # does not force behavior 100%; it scores candidates and offsets geometry.
    sailfish_lateralization_enabled: bool = True

    # Overall strength of the lateralization bias, scaled by each fish's
    # personal lateralization_bias value (a per-fish random in [0.35, 1.0]).
    # The effective bias per fish = sailfish_lateralization_strength ×
    # fish.lateralization_bias.  At 0.65 a fully biased fish (bias=1.0)
    # scores preferred-side edge targets roughly 65% of the baitball radius
    # higher than same-distance opposite-side targets.  At 0.0 lateralization
    # is disabled even if the toggle is on.
    sailfish_lateralization_strength: float = 0.65

    # ═══════════════════════════════════════════════════════════════════
    # PROTO-COLLABORATION — PER-FISH COOLDOWNS & CAPS
    # ═══════════════════════════════════════════════════════════════════

    # Maximum number of sailfish allowed to be in a baitball attack
    # simultaneously (BAITBALL_STRIKE, or TARGET_LOCK/BURST_ATTACK launched
    # from orbit).  Set to 1 for strict turn-taking; 2 allows occasional
    # paired attacks while still preventing full group rushes.  Values above
    # ~3 produce behavior indistinguishable from uncoordinated simultaneous
    # strikes.
    sailfish_max_simultaneous_baitball_strikes: int = 2

    # Per-fish cooldown (seconds) before the same sailfish can launch another
    # baitball attack after completing one.  Distinct from the group-level
    # cooldown (sailfish_baitball_strike_group_cooldown_seconds) which gates
    # all sailfish together.  This per-fish cooldown ensures individual fish
    # spend time recovering and repositioning before striking again, creating
    # a natural rotation of attackers over time.
    sailfish_individual_strike_cooldown_seconds: float = 7.0

    # ═══════════════════════════════════════════════════════════════════
    # BAITBALL ANCHOR / DRIFT DAMPING
    # ═══════════════════════════════════════════════════════════════════

    # Master toggle for drift damping.  When True, each orbiting sailfish
    # estimates the baitball's frame-to-frame movement and applies a counter-
    # force proportional to the drift velocity.  This counteracts the tendency
    # for multiple sailfish applying inward pressure from one side to
    # translate the whole school across the screen.  The forces from multiple
    # sailfish on different sides naturally cancel when the baitball is
    # stationary, but damping corrects residual drift when they don't.
    sailfish_baitball_anchor_enabled: bool = True

    # Force weight on the drift-damping counter-force (dimensionless steer
    # multiplier).  Higher values more aggressively oppose baitball drift;
    # too high can cause oscillation where the baitball bounces back and
    # forth.  0.60 provides firm anchoring that counteracts residual drift
    # from the reduced inward pressure.  Only triggers when detected drift
    # speed exceeds 3 px/s to filter position noise.
    sailfish_baitball_drift_damping_strength: float = 0.60

    # Absolute safety ceiling on the inward-pressure force per sailfish per
    # frame (dimensionless steer weight).  The effective inward force is
    # min(sailfish_baitball_inward_pressure_strength, this value), so this
    # cap only bites if strength is set higher than the ceiling.  Prevents
    # runaway compression if the strength dial is turned up too far.
    # The cap is applied before the falloff taper.
    sailfish_baitball_max_inward_pressure: float = 0.16

    # Radial falloff threshold as a fraction of the orbit radius.  When a
    # sailfish is inside this fraction of its orbit radius (measured from the
    # baitball center), inward pressure is linearly tapered to zero.  A fish
    # at the baitball center applies zero inward force; one at the falloff
    # boundary applies full force.  This prevents fish that drift inside the
    # school from applying inward force in the wrong direction and pushing
    # sardines outward.  Range [0.0, 1.0]; 0.85 means the inner 85% of the
    # orbit ring is a "soft zone" with reduced inward pressure, further
    # reducing compression on fish at typical orbit distances.
    sailfish_baitball_inner_pressure_falloff: float = 0.85

    # ═══════════════════════════════════════════════════════════════════
    # ATTACK PRESSURE SUPPRESSION
    # ═══════════════════════════════════════════════════════════════════

    # Scale factor [0.0–1.0] applied to all herding forces for a sailfish
    # that is currently performing a baitball attack (BAITBALL_STRIKE state,
    # or TARGET_LOCK/BURST_ATTACK launched from orbit).  At 0.08, an
    # attacking sailfish contributes only 8% of its normal herding pressure.
    # This prevents the attacker from simultaneously compressing the school
    # AND chasing a target — the two behaviors would interfere.  Non-attacking
    # sailfish maintain full containment while the attacker focuses on its
    # target.  Set to 1.0 to revert to the old behavior where all sailfish
    # always apply full herding regardless of attack state.
    sailfish_attack_pressure_suppression: float = 0.08

    # ═══════════════════════════════════════════════════════════════════
    # INTER-SAILFISH SPACING DURING ORBIT
    # ═══════════════════════════════════════════════════════════════════
    #
    # An additional lateral separation force applied between neighboring
    # sailfish during baitball orbit.  This is distinct from the general
    # sailfish-to-sailfish flocking separation (weight_sailfish_separation)
    # and specifically targets the conga-line pattern where fish follow
    # directly behind each other along the orbit path.

    # Master toggle for the orbit spacing force.  When False, only the
    # general sailfish flocking separation applies during orbit (which is
    # radially oriented and does not specifically break conga lines).
    sailfish_spacing_enabled: bool = True

    # Radius within which sailfish push each other apart during orbit
    # (pixels).  Sailfish within this distance of each other experience the
    # spacing separation force.  Should be larger than
    # radius_sailfish_separation (52 px) to catch fish that are not quite
    # within the general separation radius but are still close enough to
    # form a visual chain.  85 px ≈ 7 sailfish body-lengths.
    sailfish_spacing_radius: float = 85.0

    # Force weight on the lateral orbit spacing push.  Deliberately weaker
    # than weight_sailfish_separation (3.0) so it does not dominate movement
    # or break orbit slot adherence.  Its purpose is to create a gentle
    # spreading tendency, not strong repulsion.
    sailfish_spacing_strength: float = 1.5

    # Force weight on the following-penalty counter-tangential impulse.
    # When sailfish B is ahead of sailfish A in the orbit direction, A
    # receives a small force opposing its tangential motion.  This slows A's
    # orbital progress relative to B, causing them to spread apart over time
    # rather than following at a fixed distance.  Set to 0.0 to disable
    # following-penalty (only spatial separation applies).
    sailfish_following_penalty_strength: float = 0.7

    # ═══════════════════════════════════════════════════════════════════
    # SAILFISH VULNERABLE-TARGET SCORING
    # ═══════════════════════════════════════════════════════════════════
    #
    # When a sailfish has multiple candidates within the acquire radius it
    # selects the most "vulnerable" one using a weighted score.  Each weight
    # is dimensionless; set to 0.0 to disable that factor entirely.

    # Proximity score weight.  Prefers sardines that are already closer to
    # the sailfish (less distance to cover = lower interception cost).
    # Normalized within the acquire radius so the nearest possible sardine
    # scores 1.0 and one at the boundary scores 0.0.
    sailfish_target_dist_weight: float = 1.0

    # Isolation score weight.  Prefers sardines that are far from the local
    # sardine school center-of-mass — edge fish are less protected by
    # neighbors and harder for the school to shield.  This encourages
    # realistic predation of peripheral, straggling fish.
    sailfish_target_isolation_weight: float = 1.4

    # Slowness score weight.  Prefers sardines moving slower than
    # sardine_max_speed.  Slow fish are easier to intercept and may indicate
    # injured, old, or disoriented individuals.  Normalized by max_speed^2.
    sailfish_target_speed_weight: float = 0.8

    # Edge-position score weight for individual target selection.  When a
    # baitball exists, sardines nearer the perimeter score higher than core
    # fish, nudging locks toward exposed edge fish.
    sailfish_target_edge_weight: float = 0.7

    # Hunger in target decisions.  Hunger is the empty share of the energy
    # reserve: 0 = full, 1 = empty.  It adds weight * hunger to the score of every
    # single sardine and half of that to the score of a baitball.  So it never
    # changes which sardine ranks first; a hungrier fish only leans more towards a
    # single sardine when there is also a baitball.
    sailfish_target_hunger_weight: float = 0.45

    # Shared-target penalty: score subtraction per nearby sailfish already
    # holding the same sardine as target.  Encourages target spreading across
    # edge fish when alternatives exist.  Research reference: 0 (no penalty).
    sailfish_target_shared_penalty_weight: float = 1.1

    # Quick-reach score weight.  Prefers sardines the fish can be at soon, given
    # its present speed and heading:
    #     score += weight * (1 - reach_time / 4 s)
    # reach_time is the first moment, at most 4 s ahead, at which the sardine could
    # be within sailfish_eat_radius if both kept their velocity and the fish added
    # sailfish_max_force in the best direction (_reach_times() in sim/sailfish.py).
    # It is a rule of thumb, not a forecast: sardines turn while they flee.
    # Only ranks the candidates; which sardines can be chosen, the lock, and all
    # other rules stay as they are.  Counts only when the fish may eat at once (no
    # handling time left) and no baitball is being tracked, because baitball
    # hunting compares target scores with another score.
    # 0.0 disables the mechanism and reproduces the original choices exactly.
    # Must be >= 0 and <= 5 (checked in __post_init__).  An option that stays off, also
    # in the research reference: 2.0 was tried and not followed up, and every positive
    # value is exploratory.  Live changes act on the next choice; like every live
    # change, they also release the present targets.
    sailfish_target_reach_weight: float = 0.0

    # Changing the target during a pursuit.  Without it a sailfish follows its target
    # until it is caught, lost, or the lock time is up, whatever swims past.
    # With a gain above 0, a hungry fish in TARGET_LOCK looks around again every
    # sailfish_target_check_interval seconds and switches to the sardine with the
    # shortest reach time, if that is at least this many seconds shorter than the
    # reach time of the present target (reach time: see sailfish_target_reach_weight,
    # which may be 0).  Only reach time decides, not the target score, and other
    # sailfish are not considered.
    # A switch gives the new target a full sailfish_target_lock_time, like every
    # choice.  It touches no burst, cooldown, recovery, or handling timer.  There is
    # no check during a burst, recovery, or handling, while sated, or near a baitball.
    # 0.0 disables the mechanism and reproduces the original pursuits exactly.
    # Must be >= 0 and <= 4 (checked in __post_init__).  Research reference: 1.0 s.
    # Every positive value is exploratory, not measured on sailfish.
    sailfish_target_switch_gain: float = 0.0

    # Seconds from choosing a target to the first check, and from check to check.  The
    # time also runs while no check is allowed; the fish then looks as soon as it may.
    # No effect while sailfish_target_switch_gain is 0.  Must be > 0 and <= 60.  Values
    # below one simulation step mean a check in every step.
    sailfish_target_check_interval: float = 0.5

    # Minimum score advantage required for baitball orbit/pressure to win
    # over isolated-target lock in query_hunting_target().
    sailfish_target_decision_margin: float = 0.18

    # Baitball-choice score weights used by query_hunting_target().  These
    # tune cooperative-pressure preference versus individual-lock behavior.
    sailfish_baitball_score_edge_weight: float = 1.0
    sailfish_baitball_score_density_weight: float = 1.2
    sailfish_baitball_score_radius_weight: float = 0.45
    sailfish_baitball_score_coop_weight: float = 0.9

    # ═══════════════════════════════════════════════════════════════════
    # SAILFISH STATE MACHINE — SCHOOL-PRESSURE ORBIT (non-baitball)
    # ═══════════════════════════════════════════════════════════════════
    #
    # When a sailfish is in TRACK_SCHOOL without an individual target and the
    # school is dense (≥ density_threshold sardines visible), it adds a
    # tangential orbit force around the school COM rather than diving straight
    # in.  This produces circling behavior even without a detected baitball.

    # Force weight on the tangential orbit steer around the school COM.
    # 0.0 disables orbiting entirely (sailfish always dive straight at COM).
    # Values around 0.8 give a loose circling feel without breaking pursuit.
    sailfish_school_pressure_strength: float = 0.8

    # Minimum number of visible sardines required to activate the school-
    # pressure orbit bias.  Below this threshold the sailfish dives straight
    # at the COM.  Prevents the orbit from activating on lone or sparse
    # sardines where circling would be counterproductive.
    sailfish_school_pressure_density_threshold: int = 11

    # ═══════════════════════════════════════════════════════════════════
    # SAILFISH FLOCKING (sailfish-to-sailfish interactions)
    # ═══════════════════════════════════════════════════════════════════
    #
    # Sailfish flock loosely with one another but their primary driver is
    # prey pursuit.  Separation spreads them around a school; alignment adds
    # light heading coordination; cohesion is off because pursuit already
    # groups them near prey.  These forces are applied in addition to all
    # prey-hunting forces every frame.

    # Separation weight for sailfish avoiding each other.  Deliberately
    # stronger than sardine separation (3.0 vs 2.0) to spread them apart
    # around prey rather than stacking.  Increase for more spread; decrease
    # to allow tight packs near a school (which tends to overwhelm prey too
    # quickly).
    weight_sailfish_separation: float = 3.0

    # Alignment weight for sailfish heading coordination.  Set to 0.0 by
    # default because prey pursuit already provides a shared heading signal.
    # Small non-zero values (0.2–0.5) add a subtle "pack" feeling where
    # sailfish vaguely face the same direction.
    weight_sailfish_alignment: float = 0.0

    # Cohesion weight for sailfish grouping.  Off by default — prey pursuit
    # clusters sailfish naturally near sardine schools.  A non-zero value
    # would pull all sailfish toward the group center even when hunting in
    # different directions, which can interfere with independent baitball
    # pressure zones.
    weight_sailfish_cohesion: float = 0.0

    # Separation perception radius for sailfish-to-sailfish avoidance
    # (pixels).  Roughly 2 sailfish body-lengths at size=12.  Must be smaller
    # than radius_sailfish_alignment and radius_sailfish_cohesion.
    radius_sailfish_separation: float = 52.0

    # Alignment perception radius for sailfish-to-sailfish heading matching
    # (pixels).  All sailfish within this range contribute to the average
    # heading used by alignment.
    radius_sailfish_alignment: float = 100.0

    # Cohesion perception radius for sailfish grouping (pixels).  Kept equal
    # to radius_sailfish_alignment so every cohesion neighbor is also an
    # alignment neighbor — avoids attraction to fish whose heading you cannot
    # see.
    radius_sailfish_cohesion: float = 150.0

    # Half-length of a sailfish body triangle in pixels.  At 12 px (2×
    # sardine_size) the rendered body spans ~36 px, making sailfish clearly
    # visible as the larger predator.  Does not affect any physics radius.
    sailfish_size: float = 12.0

    # Color scheme for all sailfish.  All sailfish share one color; there is
    # no per-fish color variation.  Cycle with ← / → in the SAILFISH —
    # FLOCKING config menu section.
    #   "default" — vivid orange-red (high contrast against deep-water blue)
    #   "white"   — silvery white (similar to sardines but larger)
    #   "red"     — bright red
    #   "blue"    — electric blue
    #   "black"   — near-black (still visible against the dark background)
    sailfish_color_mode: str = "white"

    # ═══════════════════════════════════════════════════════════════════
    # SARDINE FLEE / PREDATOR AWARENESS
    # ═══════════════════════════════════════════════════════════════════

    # Radius within which sardines detect and flee from sailfish (pixels).
    # This is the range for the flee force computation: each sardine queries
    # the sailfish spatial hash for predators within this radius and applies
    # a weighted escape steer away from each one.  Larger values create
    # earlier, stronger school scatter; smaller values let predators approach
    # more closely before the school reacts, making dense baitballs more
    # stable (prey don't scatter at a distance).
    # Interaction: increasing this relative to sailfish_baitball_orbit_radius
    # may cause the school to disperse before sailfish can orbit it.
    radius_flee: float = 140.0

    # What makes a sailfish within radius_flee noticeable (sim/threat.py):
    #   "distance"  — nothing else counts; every sailfish within radius_flee
    #                 is fled (original rule).
    #   "speed"     — the slower a sailfish swims, the nearer it must come:
    #                 80 px/s is noticed at 79 px, 250 px/s and more at 140 px.
    #   "approach"  — as "speed", but only the part of its motion that points at
    #                 the sardine counts. Passing and departing fish are ignored
    #                 until they are within radius_flee_near.
    # Changes only the distance, not the direction or strength of flight.
    # Research reference: "speed".  "approach" is an exploratory alternative.  Neither is
    # measured on sardines.
    # The mouse predator is not affected.  Takes effect at once when changed.
    sardine_threat_rule: str = "distance"

    # Smallest distance at which the "approach" rule notices a sailfish,
    # whatever it does (pixels).  Other rules do not use it.  It must leave a
    # sardine time to escape: more than sailfish_eat_radius.  0 = no minimum,
    # meant for tests only.  Never acts beyond radius_flee.  No menu row.
    radius_flee_near: float = 45.0

    # Which way a sardine flees (degrees).  0 = straight away from the sailfish (original
    # rule).  Above 0, the escape direction turns by this angle away from the course of the
    # sailfish, to the side on which the sardine already is, but never beyond the direction
    # opposite to that course (sim/threat.py).  With several sailfish, each escape vector
    # is turned before they are added.
    # Changes only the direction, not the distance, strength, or speed of flight.
    # Research reference: 30, published for a different model of sardines and marlin, and
    # not calibrated here.  Must be from 0 to 90.
    # The mouse predator is not affected.  Takes effect at once when changed.
    sardine_escape_angle: float = 0.0

    # Within how many degrees of a sailfish's course the sardine's own sideways motion,
    # not its position, decides the side to which it turns (degrees).  0 = off: the side
    # is decided by position unless the sardine lies within 0.06 degrees of the course
    # (original rule, bit for bit).  No memory: the side changes again once the course
    # is farther off than this.  Acts only if sardine_escape_angle is above 0; behind a
    # sailfish the wake test decides first (sim/threat.py).  Rejected for the research
    # reference, which uses 0.  The value that was tested, 12, is derived from the model's
    # aiming, not measured.  Must be from 0 to 45.
    # The mouse predator is not affected.  Takes effect at once when changed.
    sardine_escape_side_hold: float = 0.0

    # Shape of the zone in which a sardine notices a sailfish (sim/threat.py):
    #   "circle" — radius_flee around the sailfish (original rule).
    #   "egg"    — sardine_fear_ahead * radius_flee straight ahead of the fish and
    #              sardine_fear_side * radius_flee beside and behind it, so a sardine in
    #              front notices the fish from farther than one at its side.  With
    #              sardine_fear_trail, a tail along the fish's recent path is added.
    # Changes only where a sailfish is noticed: sardines still flee straight away from
    # the fish itself, with the same strength.  Acts only with sardine_threat_rule
    # "distance"; the other rules keep their own zone.  The mouse predator is not
    # affected.  The egg is an option that stays off; it was never tested for the research
    # reference, and its values are not measured on sardines.
    sardine_fear_shape: str = "circle"

    # Reach of the "egg" straight ahead of the sailfish, as a fraction of radius_flee.
    # Below sardine_fear_side it has no effect: the zone then reaches as far ahead as
    # beside the fish.  0.3 to 1.
    sardine_fear_ahead: float = 0.8

    # Reach of the "egg" beside and behind the sailfish, as a fraction of radius_flee;
    # the trail, if on, starts with this radius.  0.3 to 1.
    sardine_fear_side: float = 0.5

    # Off (default): the "egg" alone.  On: the egg also has a tail that follows the
    # path the fish swam during the last sardine_fear_trail_seconds, narrowing evenly
    # with the age of the path down to sardine_fear_trail_end * the side radius, so the
    # zone bends with the fish's course.  Only with sardine_fear_shape "egg".
    sardine_fear_trail: bool = False

    # How far back along the sailfish's path the trail reaches (seconds of swimming).
    # At 150 px/s, 1.5 s is a tail of about 225 px.  0.1 to 5.  Just after the trail
    # is switched on, or a fish appears, the tail is shorter.
    sardine_fear_trail_seconds: float = 1.5

    # Radius at the end of the trail, as a fraction of the side radius.  1 = no
    # narrowing (a sausage), 0 = the tail ends in a point.  0 to 1.
    sardine_fear_trail_end: float = 0.2

    # Force weight on the sardine flee steer.  Must substantially exceed
    # weight_separation (2.0) so flight from predators overrides normal
    # personal-space rules.  Values around 15–25 produce strong but not
    # instant escape reactions.  Too high causes the entire school to warp
    # away from any nearby sailfish, preventing baitball formation.
    weight_flee: float = 20.0

    # Cell size for the sailfish-only spatial hash used by sardine flee
    # queries and sailfish-to-sailfish flocking.  Should be ≥ radius_flee
    # for a one-ring lookup, but sailfish are few so a larger cell is
    # acceptable (fewer cells, cheaper rebuild).
    sailfish_cell_size: float = 120.0

    # ═══════════════════════════════════════════════════════════════════
    # ALGAE MOVEMENT
    # ═══════════════════════════════════════════════════════════════════

    # Starting number of algae particles spawned at simulation launch.  Algae
    # are the base food source for sardines.  More algae → more food →
    # sardines reproduce faster and starve less.  Very high counts increase
    # rendering cost (each algae is a drawn shape) more than CPU cost (algae
    # flocking is cheap due to low count and simple rules).
    num_algae: int = 800

    # Maximum drift speed for algae (pixels per second).  Algae move much
    # slower than sardines (~6×) to simulate passive phytoplankton drift.
    # Increasing this causes algae to redistribute faster across the world;
    # decreasing it makes algae stay in roughly the same regions for longer.
    algae_max_speed: float = 25.0

    # Maximum steering force for algae (pixels per second squared).
    # The force/speed ratio of 0.48 gives gentle arcs.  Keeping force low
    # prevents algae from making sharp direction changes, preserving the
    # smooth drift feel.
    algae_max_force: float = 12.0

    # ═══════════════════════════════════════════════════════════════════
    # ALGAE FLOCKING
    # ═══════════════════════════════════════════════════════════════════
    #
    # Algae use the same Reynolds rules as sardines but are tuned for loose,
    # current-like drift rather than tight schooling.

    # Algae separation weight.  Prevents individual algae from stacking on
    # top of each other.  Slightly higher than cohesion (0.3 vs 0.1) to
    # maintain a healthy spread:cohesion ratio.
    weight_algae_separation: float = 0.3

    # Algae alignment weight.  The dominant force — all nearby algae drift in
    # roughly the same direction, simulating a slow ocean current.  The high
    # relative value (1.5 vs 0.1 cohesion) is what creates the "current
    # stream" feel rather than scattered random movement.
    weight_algae_alignment: float = 1.5

    # Algae cohesion weight.  Very weak — algae form loose aggregates but do
    # not cluster tightly.  Increasing above 0.2 tends to create dense clumps
    # that sardines exhaust quickly.
    weight_algae_cohesion: float = 0.1

    # Small random noise applied to algae each frame.  Same purpose as
    # sardine weight_noise but even lower since algae drift should be smooth.
    weight_algae_noise: float = 0.05

    # ═══════════════════════════════════════════════════════════════════
    # ALGAE PERCEPTION RADII
    # ═══════════════════════════════════════════════════════════════════
    #
    # Same constraint as sardines: r_sep < r_ali ≤ r_coh ≤ algae_cell_size.

    # Algae separation radius (pixels).  The minimum personal space around
    # each algae particle.  Raised from 12 to 18 px for a healthier
    # separation:cohesion ratio (1:3) that prevents dense clumping without
    # scattering particles too far apart.
    radius_algae_separation: float = 18.0

    # Algae alignment radius (pixels).  All algae within this range
    # contribute to the average drift direction.  Kept equal to cohesion
    # radius so every cohesion neighbor also aligns — smoother current
    # patches and fewer isolated drifters.
    radius_algae_alignment: float = 55.0

    # Algae cohesion radius (pixels).  Equal to alignment radius for the
    # reason described above.  Algae cell_size is set larger than this to
    # maintain a clean 3×3-ring lookup.
    radius_algae_cohesion: float = 55.0

    # Cell size for the algae-only spatial hash (pixels).  Must be ≥
    # radius_algae_cohesion for efficient single-ring queries.  Algae are
    # few enough that a slightly larger cell size has negligible cost.
    algae_cell_size: float = 60.0

    # Visual size of each algae particle — smaller than sardines to give them
    # a background-layer feel.  Does not affect any physics radius.
    algae_size: float = 4.0

    # ═══════════════════════════════════════════════════════════════════
    # ALGAE ECOLOGY
    # ═══════════════════════════════════════════════════════════════════

    # Contact radius for sardine–algae eating (pixels).  A sardine whose
    # center is within this distance of an algae center eats it.  Must be
    # larger than algae_size (4 px) to reliably register contact at 60 fps
    # when a sardine passes through the algae in a single frame step.  Too
    # large makes eating too easy and deplete algae too fast.
    algae_eat_radius: float = 14.0

    # Steady-state algae spawn rate (algae per second).  Uses a fractional
    # accumulator so non-integer rates work without bias.  The effective
    # ecosystem carrying capacity depends on the balance between this rate
    # and the rate at which sardines consume algae.  Set to 0.0 for a
    # finite-resource scenario (no respawn — useful for isolation tests).
    algae_respawn_rate: float = 150.0

    # Soft cap on the total algae population.  Respawn is paused while
    # len(algae) ≥ algae_max_count.  Must be ≥ num_algae to allow the
    # initial population to exist.  A lower cap combined with a high
    # sardine population creates food scarcity and drives starvation dynamics.
    algae_max_count: int = 2400

    # ═══════════════════════════════════════════════════════════════════
    # SARDINE ECOLOGY — POPULATION CAP, REPRODUCTION & STARVATION
    # ═══════════════════════════════════════════════════════════════════

    # Soft cap on the total sardine population.  Reproduction is blocked while
    # len(sardines) ≥ sardine_max_count.  0 = no cap (unlimited growth).
    # Manual keyboard spawns (↑ key) bypass this cap.  Setting this below
    # num_sardines prevents reproduction from the very start.
    sardine_max_count: int = 3000

    # Number of algae a sardine must eat before it reproduces (splits into
    # two sardines).  Each eaten algae increments the sardine's food_counter
    # by 1; reaching this threshold triggers reproduction and decrements the
    # counter so leftover progress carries forward.  Set to 0 to disable
    # sardine reproduction entirely.  Lower values → faster population
    # growth; higher values → slower reproduction, more starvation pressure.
    sardine_eat_threshold: int = 2

    # How long (seconds) a sardine can go without eating before it dies.
    # Set to 0.0 to disable sardine starvation entirely.  Longer windows
    # allow sardines to survive sparse algae patches; shorter windows create
    # more dramatic starvation die-offs when algae is depleted.
    # Interaction: with sardine_initial_hunger_time set appropriately,
    # starvation_time determines the maximum chase duration a sardine can
    # survive without feeding.
    sardine_starvation_time: float = 30.0

    # Initial hunger_timer value at sardine spawn (seconds).  Represents how
    # long the newly-spawned fish can survive before needing to eat.  Must be
    # strictly less than sardine_starvation_time.  Setting this lower
    # (e.g., 5 s) creates immediate feeding urgency; setting it near
    # starvation_time gives new fish an almost-full lifetime runway.
    sardine_initial_hunger_time: float = 15.0

    # ═══════════════════════════════════════════════════════════════════
    # SAILFISH ECOLOGY — POPULATION CAP, EATING, REPRODUCTION & STARVATION
    # ═══════════════════════════════════════════════════════════════════

    # Soft cap on the total sailfish population.  Reproduction is blocked while
    # len(sailfish) ≥ sailfish_max_count.  0 = no cap.  Manual keyboard
    # spawns (→ key) bypass this cap.
    sailfish_max_count: int = 9

    # Contact radius for sailfish eating a sardine (pixels).  A sailfish whose
    # center is within this distance of a sardine center eats it (one sardine
    # per sailfish per frame, preventing mass-kill sweeps).  Must be large
    # enough to register contact reliably at full burst speed; too large makes
    # eating trivially easy and can wipe out schools too quickly.
    sailfish_eat_radius: float = 25.0

    # Capture only in front of the fish (pixels).  0 = off: any sardine within
    # sailfish_eat_radius is eaten, whatever its direction (original rule).  Above
    # 0, a sardine must also be ahead of the sailfish and at most this far to the
    # side of its course; of these, the nearest is eaten (sim/capture.py).  It need
    # not be the target.  A sardine that slips past is simply not eaten: no waiting
    # time, extra energy cost, or used-up burst follows.
    # Changes only which sardine can be eaten, not how sailfish steer or choose: a
    # fish still aims as if sailfish_eat_radius were enough in every direction.
    # Values from sailfish_eat_radius upwards only demand "ahead".
    # Research reference: 12, an assumption and not measured on sailfish.  Must be from 0
    # to 10,000.  Takes effect at once when changed.
    sailfish_capture_side_reach: float = 0.0

    # Mouth zone: touching a sardine is not yet eating it (pixels).  0 = off: the
    # two rules above alone decide what is eaten.  Above 0, a sardine that they
    # would allow is eaten only if it is also ahead of the sailfish, at most
    # sailfish_mouth_front_reach ahead and at most sailfish_mouth_side_reach
    # beside its course; of these, the nearest is eaten (sim/capture.py).  The zone
    # only takes places away, so it fits any value of the two settings above.  A
    # sardine that is touched but not eaten is unharmed and costs the sailfish
    # nothing; such touches are not counted.
    # Changes only which sardine is eaten: the sailfish still aims and chooses as if
    # sailfish_eat_radius were enough, so it does not know that its mouth is smaller.
    # Research reference: 18 ahead and 6 beside, assumptions and not measured on
    # sailfish.  Both must be from 0 to 10,000.  Take effect at once when changed.
    sailfish_mouth_front_reach: float = 0.0

    # Reach of the mouth zone to each side of the course (pixels).  Does nothing while
    # sailfish_mouth_front_reach is 0.  See there.
    sailfish_mouth_side_reach: float = 6.0

    # Capture handling time (simulated seconds).  After a sailfish is credited
    # with a sardine it cannot capture another until this time has passed.
    # Only eating is blocked: steering, targeting, bursts, recovery, and the
    # fear it causes in sardines continue unchanged (slower swimming is a separate
    # setting, sailfish_handling_speed_mult).  It is independent of
    # sailfish_recovery_duration, which follows a burst and changes movement.
    # 0.0 disables the mechanism and reproduces the original behaviour exactly.
    # The next capture is possible in the first step at which the full time has
    # passed, so the effective duration is rounded up to whole steps.
    # Must be finite and >= 0 (checked in __post_init__).  No handling time has
    # been measured for sailfish, so every positive value is exploratory.  Research
    # reference: 0.5.
    # Live changes: a longer value applies from the next capture; a shorter
    # value also shortens timers that are already running.
    # Interaction: a positive value always enforces unique capture ownership.
    sailfish_capture_handling_time: float = 0.0

    # Unique capture ownership.  In the original rule, two sailfish that reach
    # the same sardine in one step are both credited with it, although it is
    # removed once.  When True, only the first sailfish in update order is
    # credited; the other gets no food, no hunger reset, and no handling time,
    # and does not look for another sardine in that step.
    # False exists only to reproduce historical results exactly; double credit
    # is not a desired behaviour.  The setting can be used without a handling
    # time, so that the correction can be evaluated on its own.  Research reference: True.
    sailfish_unique_capture_ownership: bool = False

    # Economical swimming while handling a capture.  As long as the handling
    # timer of a sailfish runs, its speed cannot exceed
    #     max(sailfish_min_speed, sailfish_max_speed * sailfish_handling_speed_mult)
    # in any state.  Burst and baitball-strike multipliers do not raise this cap.
    # Only the cap changes: target choice, steering weights, force limits, bursts,
    # recovery, and all timers follow their normal rules.
    # 1.0 disables the mechanism and reproduces the original movement exactly; it
    # also has no effect without a handling time.
    # Must be > 0 and <= 1 (checked in __post_init__).  With cruise 250 px/s and
    # minimum 80 px/s, values below 0.32 all give 80 px/s.
    # An option that stays off, also in the research reference.  Every value below 1.0 is
    # exploratory: no swimming speed during handling has been measured for sailfish.
    # Live changes apply from the next step.
    sailfish_handling_speed_mult: float = 1.0

    # ── Energy reserve of each sailfish (sim/energy.py) ─────────────────
    # One bounded reserve per fish.  Every step of dt seconds costs
    #     dt * (1 + sailfish_energy_speed_cost * (speed / 250)^3)
    # and a credited capture adds sailfish_energy_per_capture.  One unit is the
    # cost of one second at rest.  These are simulation units, not calories; no
    # reserve, meal value, or hunger level has been measured for sailfish, so all
    # values below are exploratory.
    # The reserve is always kept, and it is the only measure of how well fed a
    # sailfish is.  A new fish starts halfway between the two marks, hungry.
    # What reads it, each with its own setting:
    #     swimming speed while sated    sailfish_sated_speed_mult (1.0 = not read)
    #     single sardine or baitball    sailfish_target_hunger_weight (0 = not read)
    #     starvation                    sailfish_starvation_enabled (False = not read)
    # Reproduction counts captures and neither reads nor spends the reserve.

    # Cost of the effort instead of the speed.  When True, speeding up costs extra,
    # coasting costs no more than rest, and braking costs energy too (a quarter of the
    # same work of pushing).  At a steady speed the cost stays the formula above.  Needs
    # a glide length above 0; otherwise it has no effect.  See sim/energy.py.
    # Research reference: True.
    sailfish_effort_cost_enabled: bool = False

    # Economical swimming while sated.  A sated fish cannot swim faster than
    #     max(sailfish_min_speed, sailfish_max_speed * sailfish_sated_speed_mult)
    # in any state, bursts included.  No other rule changes: it still picks targets,
    # bursts, scares sardines, and eats what comes within reach.  Steering aims at
    # the current limit, as in every state.  If the handling limit applies as well,
    # the lower one counts.
    # 1.0 disables the limit.  Must be > 0 and <= 1.  Research reference: 0.32.
    sailfish_sated_speed_mult: float = 1.0

    # Units added per credited capture.  Must be > 0.  A sardine feeds at most one
    # reserve.  When sailfish_unique_capture_ownership is off, the original rule also
    # gives food for a sardine that a partner took, or that starved, in the same step;
    # such food adds no energy.
    # 20 and the marks below (40, 100, 140) are an economy with abstract time: a few
    # meals fill a fish, and it is soon hungry again.  The research reference is made for
    # one visit of 150 s in real time: 14,700 units per sardine, hungry from 0, full and
    # at capacity at 602,700.
    sailfish_energy_per_capture: float = 20.0

    # Extra units per second at 250 px/s.  Must be >= 0; 0 charges time only.  The
    # reference speed is fixed and does not follow sailfish_max_speed.
    sailfish_energy_speed_cost: float = 3.0

    # A fish becomes sated when its reserve reaches sated_above, and hungry again
    # when it falls to hungry_below; in between it stays what it was.  Anything
    # above capacity is lost and counted.
    # Must satisfy 0 <= hungry_below < sated_above <= capacity.  Live changes: a
    # lower capacity cuts the reserve at once; new marks act after the next step.
    sailfish_energy_hungry_below: float = 40.0
    sailfish_energy_sated_above: float = 100.0
    sailfish_energy_capacity: float = 140.0

    # Number of sardines a sailfish must eat before reproducing (producing one
    # offspring).  Set to 0 to disable sailfish reproduction.  With the
    # default of 40 and typical kill rates of ~1 sardine per hunt cycle,
    # reproduction takes tens of minutes, keeping the sailfish population
    # growth slow and ecosystem-stable.
    sailfish_eat_threshold: int = 40

    # Sailfish starvation.  When True, a sailfish dies in the first step that its
    # energy reserve cannot pay in full, unless a capture credited in that same step
    # covers the rest.  When False, a fish with an empty reserve lives and swims on,
    # and the cost it could not pay is recorded (EnergyAccount.unmet).  Dying at
    # once is a simple population rule, not a measured property of sailfish.
    sailfish_starvation_enabled: bool = True

    # Runtime toggle for sailfish reproduction.  When False no offspring are
    # produced even when eat_threshold is reached.  Useful for studying fixed-
    # population predation dynamics.
    sailfish_reproduction_enabled: bool = True

    # ═══════════════════════════════════════════════════════════════════
    # MOUSE PREDATOR
    # ═══════════════════════════════════════════════════════════════════

    # Master toggle for the mouse-as-predator feature.  When True, holding
    # the left mouse button makes sardines treat the cursor as a predator
    # using the same flee logic as real sailfish.  Useful for interactively
    # testing flee response and manually herding sardines into groups.
    # Toggle in the config menu (MOUSE PREDATOR section).
    mouse_predator_enabled: bool = True

    # Detection radius for the mouse predator (pixels).  Sardines within this
    # distance of the cursor apply a flee force when the mouse button is held.
    # Defaults to the same value as radius_flee for a consistent feel with
    # real sailfish.
    mouse_predator_radius: float = 100.0

    # Force multiplier for mouse-predator flee force, applied on top of the
    # base weight_flee value.  1.0 = same intensity as a real sailfish.
    # Increase for more dramatic scatter effects; decrease if the mouse
    # predator feels too aggressive relative to sailfish.
    mouse_predator_flee_weight: float = 1.0

    # ═══════════════════════════════════════════════════════════════════
    # HUD / OVERLAY
    # ═══════════════════════════════════════════════════════════════════

    # Whether the HUD (heads-up diagnostic display) is visible at startup.
    # Toggle at runtime with the H key.  The HUD shows per-state sailfish
    # counts, baitball metrics, population figures, and FPS.  It is
    # rendered at 4 Hz to reduce string-formatting overhead.
    show_hud: bool = True

    # ═══════════════════════════════════════════════════════════════════
    # DEBUG VISUALIZATION — BAITBALL / HERDING OVERLAY
    # ═══════════════════════════════════════════════════════════════════
    #
    # These toggles enable optional in-world overlays for diagnosing
    # sailfish baitball / herding behavior.  All are disabled by default
    # for performance.  Toggle individually via the DEBUG menu (TAB →
    # scroll to DEBUG VISUALIZATION section) or in boids_overrides.json.
    #
    # Performance note: all overlays read data already computed by the
    # simulation (baitball list, sailfish state vars) — no extra O(n²)
    # work is performed.  When every toggle is False the draw path adds
    # zero overhead (single branch check per frame).

    # Master switch for all baitball/herding debug visuals.  When False,
    # every sub-toggle below is also suppressed regardless of its value.
    # This lets you turn off the whole overlay without changing sub-settings.
    debug_baitballs_enabled: bool = False

    # Draw a translucent filled circle and center dot for each detected
    # baitball.  Opacity varies slightly with density score so denser
    # schools appear more vivid.  Requires debug_baitballs_enabled.
    debug_baitball_shading_enabled: bool = True

    # Show a small text label near each baitball center with sardine count,
    # density score, and baitball radius.  Requires debug_baitballs_enabled.
    # Has a minor text-rendering cost per baitball; keep off in large
    # populations unless actively tuning detection parameters.
    debug_baitball_labels_enabled: bool = True

    # Draw a line from each sailfish to the baitball it is currently
    # associated with (orbiting, herding, striking toward, or targeting
    # from orbit).  Line style varies by state:
    #   orbit/herd  — thin white-blue line
    #   strike-ready — brighter cyan line
    #   active strike — bright yellow line
    # Requires debug_baitballs_enabled.
    debug_sailfish_baitball_links_enabled: bool = True

    # Draw a small cross marker at each sailfish's computed orbit slot
    # (the target position the herding force steers toward).  Also draws a
    # short line from the sailfish to its slot.  Useful for diagnosing
    # conga-line orbiting and slot spacing.  Requires debug_baitballs_enabled.
    debug_sailfish_orbit_slots_enabled: bool = True

    # Label each sailfish with its current state machine state (small text
    # above the fish body).  States shown: PATROL, TRACK, ORBIT, LOCK,
    # BURST, STRIKE, RECOVER.  Has a text-rendering cost per sailfish;
    # disable in large fleets.  Does NOT require debug_baitballs_enabled —
    # state labels are useful independent of baitball visualization.
    debug_sailfish_state_labels_enabled: bool = False

    # During a center pass-through baitball strike, draw the planned strike
    # line from the sailfish to its computed exit point.  During an edge-
    # target strike (TARGET_LOCK launched from orbit), highlight the locked
    # sardine target.  Requires debug_baitballs_enabled.
    debug_sailfish_strike_paths_enabled: bool = True

    # ═══════════════════════════════════════════════════════════════════
    # PERFORMANCE / FRAME TIMING (optional diagnostics)
    # ═══════════════════════════════════════════════════════════════════

    # Enable per-subsystem frame-timing metrics on the HUD.
    # When True, the simulation measures milliseconds spent in:
    #   sardine force computation, baitball detection, sailfish update,
    #   algae update.
    # The cost of measurement itself is negligible (one perf_counter() call
    # per subsystem boundary), but the HUD rendering cost of additional text
    # lines is non-zero — disable in performance-critical sessions.
    # Toggle in DEBUG VISUALIZATION config section or via boids_overrides.json.
    debug_frame_timing_enabled: bool = False

    # Whether to use the WebGPU (wgpu-py) compute backend for sardine flocking
    # forces (separation, alignment, cohesion, flee).  When True the GPU runs
    # pass 1 / 1b / 2 of _batch_compute_sardine_forces in a WGSL compute shader
    # and the CPU handles only pass 3 (noise) and integration.
    # Requires wgpu-py: pip install wgpu.
    # Falls back to the CPU path silently if wgpu is unavailable or device init
    # fails — no crash, just a logged warning.
    # Only active for n >= 500 sardines (small-population fast path stays on CPU).
    sardine_use_gpu: bool = False

    # ═══════════════════════════════════════════════════════════════════
    # POWER MANAGEMENT
    # ═══════════════════════════════════════════════════════════════════

    # When True, the app prevents the host computer from sleeping or dimming
    # its display while the simulation window is open.  Sleep prevention is
    # released automatically when the window closes.
    # macOS: uses a persistent ``caffeinate -d -i -m`` subprocess.
    # Windows: uses SetThreadExecutionState (ES_CONTINUOUS | ES_SYSTEM_REQUIRED
    #          | ES_DISPLAY_REQUIRED).
    # Linux: not supported (fails silently).
    # Disable this if you prefer the OS idle policy to apply normally, or if
    # you are running the simulation unattended and want the screen to sleep.
    prevent_system_sleep: bool = True

    # How many frames to stagger baitball detection across.
    # Detection runs on frame N % baitball_detect_interval == 0; between
    # detection frames the cached result is reused.
    # • 1  = detect every frame (original behavior, highest quality)
    # • 3  = detect every 3rd frame (50 ms lag at 60 fps, imperceptible)
    # • 5  = detect every 5th frame (83 ms lag, light visual stutter possible)
    # Lower values favour quality; higher values favour performance.
    # Default 3 gives ~67% reduction in baitball detection cost.
    baitball_detect_interval: int = 3

    def __post_init__(self) -> None:
        """Reject values that no code path can interpret safely.

        Runs after every construction, including ``dataclasses.replace()``, so
        the check does not depend on menu limits.  No arguments or side effects;
        returns None.

        Raises:
            ValueError: If ``sailfish_capture_handling_time`` is negative,
                infinite, or NaN, if ``sailfish_handling_speed_mult`` is not
                above 0 and at most 1, if ``sailfish_capture_side_reach``,
                ``sailfish_mouth_front_reach``, ``sailfish_mouth_side_reach`` or
                ``sailfish_glide_length`` is not between 0 and 10,000, if
                ``sailfish_target_reach_weight`` is not between 0 and 5, if
                ``sailfish_pursuit_turn_gain`` is not between 1 and 10, if a
                target-switching setting is out of range,
                if ``sardine_threat_rule`` is unknown, if
                ``radius_flee_near`` is not between 0 and 10,000, if
                ``sardine_escape_angle`` is not between 0 and 90, if
                ``sardine_escape_side_hold`` is not between 0 and 45, if
                ``sardine_fear_shape`` is unknown, if
                ``sardine_fear_trail_seconds`` is not between 0.1 and 5, if
                ``sardine_fear_trail_end`` is not between 0 and 1, if
                ``sardine_fear_side`` or ``sardine_fear_ahead`` is not between 0.3
                and 1, if an energy
                setting is out of range, or if the energy marks do not fit
                together.
            TypeError: If one of these settings has the wrong type.
        """
        validate_capture_side_reach(self.sailfish_capture_side_reach)
        for name in MOUTH_REACHES:
            validate_mouth_reach(name, getattr(self, name))
        validate_capture_handling_time(self.sailfish_capture_handling_time)
        validate_handling_speed_mult(self.sailfish_handling_speed_mult)
        validate_glide_length(self.sailfish_glide_length)
        if not isinstance(self.sailfish_effort_cost_enabled, bool):
            raise TypeError("sailfish_effort_cost_enabled must be a bool, "
                            f"got {self.sailfish_effort_cost_enabled!r}")
        validate_target_reach_weight(self.sailfish_target_reach_weight)
        validate_pursuit_turn_gain(self.sailfish_pursuit_turn_gain)
        for name in TARGET_SWITCH_RANGES:
            validate_target_switch_setting(name, getattr(self, name))
        validate_threat_rule(self.sardine_threat_rule)
        validate_flee_near_radius(self.radius_flee_near)
        validate_escape_angle(self.sardine_escape_angle)
        validate_escape_side_hold(self.sardine_escape_side_hold)
        validate_fear_shape(self.sardine_fear_shape)
        validate_fear_trail_seconds(self.sardine_fear_trail_seconds)
        validate_fear_trail_end(self.sardine_fear_trail_end)
        validate_fear_side(self.sardine_fear_side)
        validate_fear_ahead(self.sardine_fear_ahead)
        for name in ENERGY_RANGES:
            validate_energy_setting(name, getattr(self, name))
        validate_energy_marks(self.sailfish_energy_hungry_below,
                              self.sailfish_energy_sated_above,
                              self.sailfish_energy_capacity)


# Module-level default instance — import this everywhere.
CONFIG = SimConfig()
