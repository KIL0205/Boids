"""
main.py
=======
Entry point for the sardine/sailfish boid simulation.

Run with:
    python main.py                 # same as --config exp
    python main.py --config exp    # the owner's own saved settings
    python main.py --config sim    # the earlier everyday settings (backup of 2026-12-17)
    python main.py --config ref    # the final research reference, cannot be saved

``--config`` picks the settings file that is loaded at start and written by the
menu's "Save to file", so saving under one profile never changes the other.  The
file of ``ref`` is never written: saving shows an error there.

Wires together Config → Simulation → Renderer and hands control to
the pyglet event loop.  All simulation logic lives in simulation.py;
all drawing lives in renderer.py.

Dependencies:
    pip install -r requirements.txt
"""

from __future__ import annotations

import argparse
import json
import pathlib
import sys
import time

import pyglet

import config.config_io as config_io
from config.config import SimConfig
from config.config_io import load_overrides
from config.config_menu import ConfigMenu
from sim.simulation import Simulation
from rendering.renderer import Renderer
from utils import sleep_prevention


_REPO = pathlib.Path(__file__).resolve().parent

# Settings file of each --config profile.
#   exp — boids_overrides.json: the owner's own settings.  They use many values from the
#         research but are not its reference (other threat rule and side reach, no mouth
#         zone, a much larger world).
#   sim — the earlier everyday settings, saved on 2026-12-17.
#   ref — the final research reference for short visits, as close as the app can show it
#         (PROJECT_LOG.md, section 3).  save_config() refuses to write this file.
CONFIG_FILES: dict[str, pathlib.Path] = {
    "exp": _REPO / "boids_overrides.json",
    "sim": _REPO / "boids_overrides_backup_2026-12-17.json",
    "ref": config_io.REFERENCE_FILE,
}


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    """Read the command line.

    Args:
        argv: Arguments without the program name; ``None`` reads ``sys.argv``.

    Returns:
        The parsed arguments, with ``config`` one of ``CONFIG_FILES``.  Exits with
        a usage message on an unknown option or profile.
    """
    parser = argparse.ArgumentParser(
        description="Sardine schooling and sailfish hunt simulation.")
    parser.add_argument(
        "--config", choices=tuple(CONFIG_FILES), default="exp",
        help="settings profile: exp = your own saved settings (default), "
             "sim = the earlier everyday settings, "
             "ref = the final research reference (cannot be saved)")
    return parser.parse_args(argv)


def select_config(profile: str) -> pathlib.Path:
    """Point loading and saving of settings at the file of *profile*.

    Args:
        profile: A key of ``CONFIG_FILES``.

    Returns:
        The file now used by ``load_overrides()`` and ``save_config()``.

    Raises:
        SystemExit: If the "sim" or "ref" file does not exist (without it the
            profile would silently run the code defaults).  A missing "exp" file
            means the code defaults, as before.
    """
    path = CONFIG_FILES[profile]
    if profile != "exp" and not path.exists():
        raise SystemExit(f"--config {profile}: settings file not found: {path}")
    config_io.OVERRIDE_FILE = path
    return path


def saved_window_size(path: pathlib.Path) -> tuple[int, int]:
    """Read the world size from a settings file.

    ``load_overrides()`` leaves the size out on purpose, because the other profiles
    take it from the live window.  The ``ref`` profile needs it: the number of animals
    belongs to a world of this size.

    Args:
        path: A settings file that holds ``window_width`` and ``window_height``.

    Returns:
        Width and height in world pixels.
    """
    saved = json.loads(path.read_text(encoding="utf-8"))
    return int(saved["window_width"]), int(saved["window_height"])


def main(argv: list[str] | None = None) -> None:
    """Bootstrap the simulation and start the pyglet event loop.

    Args:
        argv: Command-line arguments without the program name; ``None`` reads
            ``sys.argv``.
    """
    args = parse_args(argv)
    settings_file = select_config(args.config)
    print(f"Settings: --config {args.config} ({settings_file.name})", file=sys.stderr)

    if args.config == "ref":
        # The world keeps the size in the file on every screen.  By default pyglet
        # counts physical pixels, which would double both sides on a Retina screen and
        # leave a quarter of the density.  "stretch" enlarges only the picture.
        pyglet.options.dpi_scaling = "stretch"
        W, H = saved_window_size(settings_file)
    else:
        # Detect screen dimensions; fall back to safe defaults if unavailable.
        try:
            screen = pyglet.canvas.get_display().get_default_screen()
            W, H = screen.width, screen.height
        except Exception:
            W, H = 1400, 700

    # Create the window FIRST — on macOS the OS may adjust dims for the menu
    # bar / dock, so we read back window.width/height as the true client area.
    # resizable=True enables the on_resize handler below.
    window = pyglet.window.Window(
        width=W,
        height=H,
        caption=f"Sardine Schooling & Sailfish Hunt [{args.config}]",
        resizable=True,
    )
    if args.config == "ref" and (window.width, window.height) != (W, H):
        print(f"Warning: the world is {window.width} x {window.height} px, not {W} x {H}; "
              "this is not the research reference.", file=sys.stderr)

    config = SimConfig(
        window_width=window.width,
        window_height=window.height,
        **load_overrides(),   # saved user prefs layered over code defaults
    )

    # Prevent the host from sleeping while the simulation window is open.
    # Released in on_close and in the finally block below.
    if config.prevent_system_sleep:
        sleep_prevention.enable_sleep_prevention()

    simulation = Simulation(config)

    # Renderer must be created after the window so the GL context is active.
    renderer = Renderer(config, window)
    renderer.reset(simulation.sardines, simulation.sailfish, simulation.algae)
    menu = ConfigMenu(window, simulation)

    # Mutable cell shared between closures to pass update timing to on_draw.
    _update_ms: list[float] = [0.0]
    # Guard: ignore on_resize events that fire before everything is ready.
    _ready: list[bool] = [False]

    @window.event
    def on_draw() -> None:
        window.clear()
        renderer.draw(simulation, update_ms=_update_ms[0])
        menu.draw()   # no-op when menu is not visible

    def update(dt: float) -> None:
        t0 = time.perf_counter()
        simulation.update(dt)
        _update_ms[0] = (time.perf_counter() - t0) * 1000.0

    @window.event
    def on_resize(width: int, height: int) -> None:
        if not _ready[0]:
            return
        # Enforce sensible minimum to avoid degenerate spatial hash / rendering.
        if width < 200 or height < 150:
            return
        simulation.resize(width, height)
        renderer.on_resize(width, height)
        menu.on_resize(width, height)
        # Full renderer resync after every geometry change.  Resize/fullscreen
        # events are rare (not 60 fps), so the O(N) shape rebuild is acceptable.
        # This guarantees that _algae_shape_map, _sardine_shape_map, and
        # _sailfish_shape_map are perfectly consistent with simulation state
        # regardless of any reentrant idle() calls that macOS may fire during
        # the transition (see PROJECT_LOG.md renderer crash-fix notes).
        renderer.reset(simulation.sardines, simulation.sailfish, simulation.algae)

    @window.event
    def on_key_press(symbol: int, modifiers: int) -> None:
        # Menu gets first crack at every key when open (modal guard).
        # handle_key() returns True if the key was consumed — skip all other
        # handlers in that case so e.g. ESC closes the menu rather than quitting.
        if menu.handle_key(symbol, modifiers):
            return
        # TAB opens the menu when it is closed (handle_key returned False above).
        if symbol == pyglet.window.key.TAB:
            menu.toggle()
            return
        if symbol == pyglet.window.key.ESCAPE:
            window.close()
        elif symbol == pyglet.window.key.H:
            renderer.toggle_hud()
        elif symbol == pyglet.window.key.D:
            renderer.toggle_pop_graph()
        elif symbol == pyglet.window.key.F:
            # Toggle fullscreen; pyglet fires on_resize automatically afterwards.
            window.set_fullscreen(not window.fullscreen)
        elif symbol == pyglet.window.key.V:
            import dataclasses
            _SARDINE_PALETTES = ("white", "rainbow", "cool", "warm", "ocean", "sunset", "mono")
            cur  = simulation.config.sardine_color_palette
            idx  = _SARDINE_PALETTES.index(cur) if cur in _SARDINE_PALETTES else 0
            next_palette = _SARDINE_PALETTES[(idx + 1) % len(_SARDINE_PALETTES)]
            simulation.apply_config(
                dataclasses.replace(
                    simulation.config,
                    sardine_color_palette=next_palette,
                )
            )
        # ── Dynamic population controls ───────────────────────────────
        # ↑/↓ : add/remove 50 sardines   ←/→ : remove/add 1 sailfish
        elif symbol == pyglet.window.key.UP:
            simulation.add_sardines(50)
            renderer.reset(simulation.sardines, simulation.sailfish, simulation.algae)
        elif symbol == pyglet.window.key.DOWN:
            simulation.remove_sardines(50)
            renderer.reset(simulation.sardines, simulation.sailfish, simulation.algae)
        elif symbol == pyglet.window.key.RIGHT:
            simulation.add_sailfish(1)
            renderer.reset(simulation.sardines, simulation.sailfish, simulation.algae)
        elif symbol == pyglet.window.key.LEFT:
            simulation.remove_sailfish(1)
            renderer.reset(simulation.sardines, simulation.sailfish, simulation.algae)

    # Mark as ready only after all closures are registered, so on_resize
    # won't fire on any initial geometry event before the simulation exists.
    _ready[0] = True

    # ── Mouse predator event handlers ─────────────────────────────────
    # Left button press/drag → activate mouse predator at cursor position.
    # Left button release   → deactivate.
    # on_mouse_motion is intentionally not hooked: the predator is only
    # active while the button is held (see spec).

    @window.event
    def on_mouse_press(x: int, y: int, button: int, modifiers: int) -> None:
        if button == pyglet.window.mouse.LEFT:
            simulation.set_mouse_predator(float(x), float(y))

    @window.event
    def on_mouse_release(x: int, y: int, button: int, modifiers: int) -> None:
        if button == pyglet.window.mouse.LEFT:
            simulation.clear_mouse_predator()

    @window.event
    def on_mouse_drag(
        x: int, y: int, dx: int, dy: int, buttons: int, modifiers: int
    ) -> None:
        if buttons & pyglet.window.mouse.LEFT:
            simulation.set_mouse_predator(float(x), float(y))

    # Advance simulation at the target frame rate; pyglet redraws via on_draw.
    pyglet.clock.schedule_interval(update, 1.0 / config.target_fps)

    @window.event
    def on_close() -> None:
        sleep_prevention.disable_sleep_prevention()
        window.close()

    try:
        pyglet.app.run()
    finally:
        # Belt-and-suspenders: release even if pyglet exits via an exception
        # or signal rather than a normal on_close event.
        sleep_prevention.disable_sleep_prevention()


if __name__ == "__main__":
    main()
