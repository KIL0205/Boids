"""
config/config_io.py
===================
Config persistence for the sardine/sailfish boid simulation.

Provides two public functions:
    load_overrides()  ->  dict   Read the settings file and return a
                                 validated, safe-to-splat dict of overrides.
    save_config(cfg)  ->  None   Persist all SimConfig fields to disk.

Both use the file named by ``OVERRIDE_FILE``.  ``main.py --config`` points it at
another profile (see ``CONFIG_FILES`` there).

This module is intentionally free of rendering, simulation, and UI imports
so it can be exercised in unit tests or future CLI tools without a display.

Override file
-------------
``boids_overrides.json`` lives next to ``main.py`` at the project root.
Format: a flat JSON object whose keys match ``SimConfig`` field names exactly.
Only fields you want to change need to be present — defaults for the rest
come from the code.  The file is created on the first ``save_config()`` call.

Reference file
--------------
``config/reference_visit.json`` holds the final research reference (profile ``ref``).
It is tracked by Git and read only: ``save_config()`` refuses to write it.

Startup contract
----------------
``window_width`` and ``window_height`` are always set from the live window
at runtime and are never read back from the file; stale screen dimensions
from a previous session are silently dropped.  For the profile ``ref``, ``main.py``
reads the size itself and opens the window with it.

Invalid entries
---------------
Any of the following are silently skipped, so that a partial or hand-edited file
does not stop the start:
  * Absent or unreadable file          → return {}
  * Top-level JSON is not an object    → return {}
  * Unknown field name                  → skip that key
  * Value has incompatible type         → skip that key (code default is used)
  * Value outside the limits that ``SimConfig`` checks (``_RANGE_CHECKS``) -> skip that key
  * ``window_width`` / ``window_height``-> always skipped

Settings without limits, which are most of the older ones, are checked for their type
only.  A value that the simulation cannot use, such as a ``cell_size`` of 0, still stops
the start.
"""

from __future__ import annotations

import dataclasses
import json
import pathlib
import typing
from functools import partial
from typing import Any

from config.config import (
    ENERGY_RANGES,
    MOUTH_REACHES,
    TARGET_SWITCH_RANGES,
    SimConfig,
    validate_capture_handling_time,
    validate_capture_side_reach,
    validate_energy_marks,
    validate_energy_setting,
    validate_escape_angle,
    validate_escape_side_hold,
    validate_fear_ahead,
    validate_fear_shape,
    validate_fear_side,
    validate_fear_trail_end,
    validate_fear_trail_seconds,
    validate_flee_near_radius,
    validate_glide_length,
    validate_handling_speed_mult,
    validate_mouth_reach,
    validate_pursuit_turn_gain,
    validate_target_reach_weight,
    validate_target_switch_setting,
    validate_threat_rule,
)

# Override file lives at the project root (one level up from this package).
OVERRIDE_FILE = pathlib.Path(__file__).parent.parent / "boids_overrides.json"

# The final research reference.  save_config() never writes it, whatever OVERRIDE_FILE says.
REFERENCE_FILE = pathlib.Path(__file__).resolve().parent / "reference_visit.json"

# Fields that must be derived from the live window at startup.
# Loading stale values from a previous session would break world geometry.
_RUNTIME_FIELDS: frozenset[str] = frozenset({"window_width", "window_height"})

# Fields that existed in earlier versions but have been superseded.
# Handled explicitly in load_overrides() for migration; always skipped
# from the normal field-loading path.
_SUPERSEDED_FIELDS: frozenset[str] = frozenset({
    "use_velocity_coloring",   # → sardine_color_driver/palette split
    "sardine_color_mode",      # → sardine_color_driver + sardine_color_palette
    "sailfish_color",          # → sailfish_color_mode ("default")
    "sailfish_energy_enabled",       # reserves are always kept; False → sated speed 1.0
    "sailfish_starvation_time",      # sailfish starve by reserve; 0 → starvation off
    "sailfish_initial_hunger_time",  # never had an effect
})

# Valid string option sets for sardine color driver/palette fields.
_VALID_SARDINE_DRIVERS: frozenset[str] = frozenset({
    "velocity", "age",
})
_VALID_SARDINE_PALETTES: frozenset[str] = frozenset({
    "white", "rainbow", "cool", "warm", "ocean", "sunset", "mono",
})
_VALID_SAILFISH_MODES: frozenset[str] = frozenset({
    "default", "white", "red", "blue", "black",
})

# Fields whose value SimConfig checks, with the function that checks each one.
_RANGE_CHECKS: dict[str, Any] = {
    "radius_flee_near": validate_flee_near_radius,
    "sardine_escape_angle": validate_escape_angle,
    "sardine_escape_side_hold": validate_escape_side_hold,
    "sardine_fear_shape": validate_fear_shape,
    "sardine_fear_trail_seconds": validate_fear_trail_seconds,
    "sardine_fear_trail_end": validate_fear_trail_end,
    "sardine_fear_side": validate_fear_side,
    "sardine_fear_ahead": validate_fear_ahead,
    "sardine_threat_rule": validate_threat_rule,
    "sailfish_capture_handling_time": validate_capture_handling_time,
    "sailfish_capture_side_reach": validate_capture_side_reach,
    "sailfish_glide_length": validate_glide_length,
    "sailfish_handling_speed_mult": validate_handling_speed_mult,
    "sailfish_pursuit_turn_gain": validate_pursuit_turn_gain,
    "sailfish_target_reach_weight": validate_target_reach_weight,
    **{name: partial(validate_mouth_reach, name) for name in MOUTH_REACHES},
    **{name: partial(validate_energy_setting, name) for name in ENERGY_RANGES},
    **{name: partial(validate_target_switch_setting, name) for name in TARGET_SWITCH_RANGES},
}

# Reserve marks that must fit together, in the order of validate_energy_marks().
_ENERGY_MARKS: tuple[str, ...] = (
    "sailfish_energy_hungry_below",
    "sailfish_energy_sated_above",
    "sailfish_energy_capacity",
)


# ---------------------------------------------------------------------------
# Internal helpers
# ---------------------------------------------------------------------------

def _type_hints() -> dict[str, Any]:
    """Return fully resolved type hints for all ``SimConfig`` fields."""
    return typing.get_type_hints(SimConfig)


def _coerce(field_name: str, value: Any, hint: Any) -> Any:
    """Coerce *value* to the type described by *hint*.

    Raises ``ValueError`` or ``TypeError`` for incompatible inputs; the
    caller catches these and skips the entry rather than crashing.
    """
    origin = getattr(hint, "__origin__", None)

    # bool must come before int because bool is a subclass of int in Python.
    if hint is bool:
        if not isinstance(value, bool):
            raise TypeError(
                f"'{field_name}': expected bool, got {type(value).__name__}"
            )
        return value

    if hint is int:
        if isinstance(value, bool):
            raise TypeError(f"'{field_name}': bool not acceptable for int field")
        # JSON makes no distinction between 1 and 1.0; accept whole-number floats.
        if isinstance(value, float) and not value.is_integer():
            raise ValueError(
                f"'{field_name}': non-integer float {value!r} for int field"
            )
        return int(value)

    if hint is float:
        if isinstance(value, bool):
            raise TypeError(f"'{field_name}': bool not acceptable for float field")
        # int literals from JSON (e.g. "radius_separation": 40) are fine.
        return float(value)

    if hint is str:
        if not isinstance(value, str):
            raise TypeError(
                f"'{field_name}': expected str, got {type(value).__name__}"
            )
        return value

    # Handles tuple[int, int, int, int] (RGBA colour fields).
    if origin is tuple:
        if not isinstance(value, (list, tuple)):
            raise TypeError(
                f"'{field_name}': expected list, got {type(value).__name__}"
            )
        args = hint.__args__  # e.g. (int, int, int, int)
        if len(value) != len(args):
            raise ValueError(
                f"'{field_name}': expected {len(args)}-element tuple, "
                f"got {len(value)}"
            )
        return tuple(t(v) for t, v in zip(args, value))

    # Unknown annotation type — pass through unchanged (future-proof).
    return value


# ---------------------------------------------------------------------------
# Public API
# ---------------------------------------------------------------------------

def load_overrides() -> dict[str, Any]:
    """Read saved overrides from ``OVERRIDE_FILE``.

    Returns a ``dict`` of ``{field_name: value}`` pairs that are safe to
    splat directly into ``SimConfig(**overrides)``.

    The file is optional — an empty dict is returned when it is absent,
    unreadable, or empty.  Invalid or unrecognised entries are silently
    dropped (see "Invalid entries" above).
    """
    if not OVERRIDE_FILE.exists():
        return {}

    try:
        raw = json.loads(OVERRIDE_FILE.read_text(encoding="utf-8"))
    except (json.JSONDecodeError, OSError):
        # Corrupt or unreadable file — run with code defaults.
        return {}

    if not isinstance(raw, dict):
        # Top-level value is not an object (e.g. someone saved a JSON array).
        return {}

    hints = _type_hints()
    result: dict[str, Any] = {}

    # ── Migration pass ────────────────────────────────────────────────
    # Handle fields that existed in previous versions but have been renamed
    # or replaced.  Run this before the main field loop so:
    #   (a) superseded keys don't trigger "unknown field" skip
    #   (b) if the new key is ALSO present in the file, the explicit value wins
    if raw.get("use_velocity_coloring") is True:
        # Old boolean toggle → split driver/palette fields.
        # Only set defaults when the new keys are not already present.
        if "sardine_color_driver" not in raw:
            result["sardine_color_driver"] = "velocity"
        if "sardine_color_palette" not in raw and "sardine_color_mode" not in raw:
            result["sardine_color_palette"] = "rainbow"

    # Old combined mode field → split driver + palette.
    old_mode = raw.get("sardine_color_mode")
    if isinstance(old_mode, str):
        if "sardine_color_driver" not in raw:
            result["sardine_color_driver"] = "age" if old_mode == "age" else "velocity"
        if "sardine_color_palette" not in raw:
            if old_mode in _VALID_SARDINE_PALETTES:
                result["sardine_color_palette"] = old_mode
            elif old_mode == "age":
                # Legacy age theme had its own gradient; choose a neutral dynamic
                # palette for migration while keeping the age driver active.
                result["sardine_color_palette"] = "rainbow"
    # "sailfish_color" was a tuple field; "sailfish_color_mode" is its string
    # replacement.  If only the old key is present, the default ("default") is
    # used automatically — no explicit migration needed.

    # Sailfish energy reserves used to have an on/off switch, and starvation used
    # to count seconds since the last capture.  Whatever such a file had switched
    # off stays off.
    if raw.get("sailfish_energy_enabled") is False:
        result["sailfish_sated_speed_mult"] = 1.0
    old_time = raw.get("sailfish_starvation_time")
    if isinstance(old_time, (int, float)) and not isinstance(old_time, bool) and old_time <= 0:
        result["sailfish_starvation_enabled"] = False

    for key, value in raw.items():
        if key in _RUNTIME_FIELDS or key in _SUPERSEDED_FIELDS:
            continue
        if key not in hints:
            # Field was removed or renamed since the file was saved.
            continue
        try:
            coerced = _coerce(key, value, hints[key])
        except (ValueError, TypeError, OverflowError):
            # Type mismatch, or an integer too large for a float — fall back to the
            # code default for this field.
            continue

        # ── String-field validation ───────────────────────────────────
        # For color-driver/palette enums, reject values outside known sets.
        if key == "sardine_color_driver" and coerced not in _VALID_SARDINE_DRIVERS:
            continue
        if key == "sardine_color_palette" and coerced not in _VALID_SARDINE_PALETTES:
            continue
        if key == "sailfish_color_mode" and coerced not in _VALID_SAILFISH_MODES:
            continue

        # SimConfig raises on these values when they are out of range.  Drop them
        # here so that a hand-edited file still starts with the default (disabled).
        if key in _RANGE_CHECKS:
            try:
                _RANGE_CHECKS[key](coerced)
            except ValueError:
                continue

        # Don't overwrite an already-migrated value with a stale one.
        if key not in result:
            result[key] = coerced

    # The reserve marks are valid only as a set.  If the saved ones contradict
    # each other or the defaults, all three fall back to the defaults.
    try:
        validate_energy_marks(*(
            result.get(name, getattr(SimConfig, name)) for name in _ENERGY_MARKS
        ))
    except ValueError:
        for name in _ENERGY_MARKS:
            result.pop(name, None)

    return result


def save_config(config: SimConfig) -> None:
    """Persist all ``SimConfig`` fields to ``OVERRIDE_FILE``.

    The file is a flat, human-readable JSON object.  Colour tuples are
    written as JSON arrays (``[R, G, B, A]``).  The write is performed via
    a temporary file that is then renamed, which is atomic on POSIX systems
    (macOS / Linux) so a crash mid-write never corrupts the saved config.

    ``window_width`` and ``window_height`` *are* written so that the file
    records a full snapshot; they are simply ignored on the next load (see
    ``_RUNTIME_FIELDS``).

    Raises:
        PermissionError: If ``OVERRIDE_FILE`` is the research reference.  Nothing is
            written then, not even the temporary file.  It is an ``OSError``, so the
            menu shows its usual message for a failed save.
        OSError: If writing fails.
    """
    if OVERRIDE_FILE.resolve() == REFERENCE_FILE.resolve():
        raise PermissionError(f"the research reference is read only: {OVERRIDE_FILE}")
    data = dataclasses.asdict(config)
    text = json.dumps(data, indent=2)
    # Atomic replace: write to sibling temp file, then rename over target.
    tmp = OVERRIDE_FILE.with_suffix(".json.tmp")
    try:
        tmp.write_text(text, encoding="utf-8")
        tmp.replace(OVERRIDE_FILE)
    except OSError:
        # If the rename fails for any reason, clean up and re-raise so the
        # caller (menu save button) can surface a visible error.
        tmp.unlink(missing_ok=True)
        raise
