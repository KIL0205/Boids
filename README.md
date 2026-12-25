# Sardine Schooling & Sailfish Hunt

A real-time 2D simulation of a sardine school, the sailfish that hunt it, and the
algae the sardines feed on.

- **Sardines** flock by boid rules (separation, alignment, cohesion), flee sailfish
  and the mouse, eat algae, breed and starve.
- **Sailfish** patrol, track the school, circle bait balls, lock on to a sardine and
  burst in. They live on an energy reserve that catches refill; they breed and can
  starve.
- **Algae** drift and regrow.

Every setting can be changed while it runs, from a menu in the window, and saved.

Built with Python, NumPy and pyglet. Sardine forces can optionally run on the
graphics card through WebGPU ([wgpu-py](https://github.com/pygfx/wgpu-py)).

## Requirements

- Python with the packages in [requirements.txt](requirements.txt): numpy, pyglet,
  transitions. Tested with Python 3.14, NumPy 2.4 and pyglet 2.1.14.
- Optional: `wgpu` (tested with 0.31) for sardine forces on the graphics card.
- Developed on macOS (Apple Silicon); other systems are untested. Keeping the
  computer awake while the window is open works on macOS and Windows.

## Install

```sh
python -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
pip install wgpu            # optional
```

## Run

```sh
python main.py                 # everyday settings (profile sim)
python main.py --config exp    # your own experimental settings
python main.py --config ref    # the research reference, read only
```

A profile decides which settings file is loaded at start and written by the menu's
Save. Saving in one profile never changes another.

| Profile | Loads | Save writes |
| --- | --- | --- |
| `sim` (default) | `boids_overrides_backup_2026-12-17.json`. If that file doesn't exist yet, the first start creates it as a copy of [config/sim_settings.json](config/sim_settings.json). | that file |
| `exp` | `boids_overrides.json`. Without it the code defaults are used. | that file (the first save creates it) |
| `ref` | [config/reference_visit.json](config/reference_visit.json), with [config/reference_view.json](config/reference_view.json) laid over it | nothing: saving is refused |

- The two local files sit next to `main.py` and are ignored by Git, so your tuning
  stays on your computer. To start `sim` over from the tracked settings, delete its
  local file.
- The window title shows the profile, and the terminal shows which file was loaded.
- The world is the window. It opens at 1400 × 700 points (twice that in pixels on a
  Retina screen); resizing it or going full screen (F) changes the size of the world.

## Controls

| Key | Action |
| --- | --- |
| TAB | open or close the settings menu |
| H | show or hide the HUD (counts, hunting states, timings) |
| D | show or hide the population graph |
| F | full screen on or off |
| V | next sardine color palette |
| ↑ / ↓ | add or remove 50 sardines |
| → / ← | add or remove one sailfish |
| Left mouse button (hold) | a predator at the cursor that sardines flee |
| ESC | close the menu, or quit |

In the menu, ↑ and ↓ select a row, ← and → change its value (larger steps with
Shift), Enter switches or cycles a choice, S saves to the profile's file, and TAB or
ESC closes the menu. Changes apply at once. Without a save they last until you quit.
Many rows show an explanation below the panel while they are selected.

With the `sim` profile in a screen-sized window (about 5,000 sardines, 20 sailfish and 400 algae),
a frame takes about 15 ms on an Apple M5 with the graphics card in use: 12 ms for the
simulation and 3 ms for drawing, so the window runs at about 60 frames per second. The
school then grows to the profile's limit of 10,000 sardines in a minute or two, and a
frame takes about 31 ms (about 32 frames per second). For a faster window, lower
"Sardine max" (menu section ECOLOGY), remove sardines with ↓, or turn on "GPU sardine
forces" (menu section PERFORMANCE).

## Settings

- Every setting, with its default, unit and meaning, is documented in
  [config/config.py](config/config.py) (`SimConfig`). A settings file only needs to
  name the settings it changes; the others keep their defaults.
- Values are checked when loaded. A value that fails the check is skipped and the
  default is used instead.
- A few settings have no menu row; set them in the profile's file.
  [PROJECT_LOG.md](PROJECT_LOG.md), section 5, lists them.

## The research reference (`ref`)

The repository also holds the result of rules-based research on whether sailfish
hunting together catch more per fish than one sailfish alone. Its final reference,
"candidate K", is [config/reference_visit.json](config/reference_visit.json): eight
sailfish and 600 sardines in a 1400 × 700 px world, on visits of 150 s.

- **What it found:** in those worlds eight fish caught more sardines per fish than
  one did, because sardines fleeing one fish came within reach of the others. No
  fish responded to a partner itself, and the lead held only under stated
  conditions.
- **What it is not:** a calibrated model. No value in it was measured on real fish.

`--config ref` runs K's hunting and escape rules in a fuller world.
[config/reference_view.json](config/reference_view.json) sets 5,000 sardines,
15 sailfish (at most 20), algae with sardine births, and sailfish that starve and
breed. So the app shows K's rules, not the world in which they were validated.
[PROJECT_LOG.md](PROJECT_LOG.md), section 3, lists every research setting, its
state, and how the app differs from the research worlds.

## Project layout

| Path | Contents |
| --- | --- |
| [main.py](main.py) | Entry point: profiles, window, keys, main loop |
| [config/](config/) | `config.py` (all settings and defaults), `config_io.py` (load, check, save), `config_menu.py` (the menu), the profiles' tracked settings files |
| [sim/](sim/) | `simulation.py` (world, update loop, feeding and life cycle), `sardine.py`, `sailfish.py`, `algae.py`, `boid.py` (shared base), `threat.py` (when and how sardines flee), `capture.py`, `energy.py`, `swimming.py`, `spatial_hash.py`, `sardine_gpu.py` (WebGPU sardine forces) |
| [rendering/](rendering/) | `renderer.py` (batched drawing, HUD, population graph), `debug_overlay.py` |
| [utils/](utils/) | `vec2.py`, `sleep_prevention.py` |
| [tests/](tests/) | `tests.py` (unit tests), `bench.py` (headless benchmarks) |
| [PROJECT_LOG.md](PROJECT_LOG.md) | How the program works and behaves now (authoritative) |
| [memory/](memory/) | Engineering notes (`DEV_NOTES.md`), conventions (`MEMORY.md`), history (`ARCHIVE.md`) |

## Development

```sh
python -m unittest tests.tests    # full suite, about 40 s; GPU tests skip without wgpu
python -m tests.bench             # headless benchmarks; --test checks the limits
```

1. **Branch.** Work on a branch off `main`, one change at a time.
2. **Off by default.** A new rule comes with a setting whose default leaves the
   simulation as it was. At that default, show that the simulation still matches the
   parent commit step by step (for example by hashing the state each step on both
   commits), on every path the change touches: one by one, the NumPy batch, and the
   graphics card.
3. **A new setting** needs:
   - a documented field in `config/config.py`, with any limits in `__post_init__`;
   - the same limits in `_RANGE_CHECKS` of `config/config_io.py`;
   - a menu row with an explanation in `config/config_menu.py`;
   - tests in `tests/tests.py`;
   - its default value in `config/reference_visit.json`, then a new `REFERENCE_SHA`
     in the tests. The reference otherwise never changes; a new reference gets a new
     file.
4. **Sardine flight rules** exist three times: `sim/sardine.py`, the batch in
   `sim/simulation.py`, and `sim/sardine_gpu.py`. Change them together; the tests
   compare them.
5. **Test.** The full suite passes before every commit.
6. **Record.** Update the sections of [PROJECT_LOG.md](PROJECT_LOG.md) that the
   change makes untrue, and keep the file to how the program works now: the history
   lives in the commit messages. Engineering detail goes in
   [memory/DEV_NOTES.md](memory/DEV_NOTES.md).
7. **Commit.** Use a short subject in the imperative. The body says, in plain words,
   what changed, why, and how it was checked. Local settings files stay out of Git.
8. **Merge.** Merge to `main` when the branch is complete and the suite passes.
