# PROJECT_LOG.md — Sardine Schooling & Sailfish Hunt

How the program works and behaves now; this file is authoritative for current behavior.
Setup and use are in [README.md](README.md), engineering notes in
[memory/DEV_NOTES.md](memory/DEV_NOTES.md), and the history of changes in `git log`.
When a change alters behavior, settings or constraints, update the section it touches.

---

## 1) Overview

Real-time 2D simulation of a sardine school, the sailfish that hunt it, and the algae the sardines eat.

- Sardines flock (separation, alignment, cohesion, noise) and flee sailfish and the mouse.
- Sailfish hunt with a state machine: they track the school, circle bait balls, lock on to a sardine and burst.
- Three-level ecology: algae → sardines → sailfish, with feeding, starvation, births and population caps.
- A live settings menu that saves per profile; HUD and population graph.

---

## 2) Architecture

Modules:
- [main.py](main.py): app wiring, input bindings, update/draw loop.
- [config/config.py](config/config.py): authoritative `SimConfig` dataclass.
- [config/config_io.py](config/config_io.py): overrides load/save + migrations.
- [config/config_menu.py](config/config_menu.py): runtime config UI.
- [sim/simulation.py](sim/simulation.py): world owner, update loop, ecology passes.
- [sim/sardine.py](sim/sardine.py), [sim/sailfish.py](sim/sailfish.py), [sim/algae.py](sim/algae.py): entity behavior.
- [sim/energy.py](sim/energy.py): energy account of one sailfish, and what a step costs.
- [sim/swimming.py](sim/swimming.py): how the speed of a sailfish follows the speed it wants.
- [sim/capture.py](sim/capture.py): which sardine a sailfish can eat when it must be in front of it.
- [sim/threat.py](sim/threat.py): how near a sailfish must come before a sardine notices it, and which way the sardine flees.
- [sim/spatial_hash.py](sim/spatial_hash.py): neighbor partitioning.
- [sim/sardine_gpu.py](sim/sardine_gpu.py): sardine forces on the graphics card (WebGPU), used with `sardine_use_gpu`.
- [rendering/renderer.py](rendering/renderer.py): batch rendering, HUD, graph, sardine color pipeline.
- [rendering/debug_overlay.py](rendering/debug_overlay.py): optional bait-ball and herding overlay.

One-frame data flow:
1. Rebuild species grids.
2. Compute/update agent state.
3. Run ecology passes (feeding, starvation, reproduction, respawn).
4. Render from simulation state through batched draw path.

Grid model:
- sardine grid: sardine flocking + sailfish prey query
- sailfish grid: sardine flee query
- algae grid: algae flocking + sardine food query

---

## 3) Current Behavior

Sardines:
- Flock with Reynolds rules.
- Flee sailfish and active mouse predator.
- `sardine_threat_rule` decides how near a sailfish must come: a fixed distance (default), or less for slow or for passing ones ([sim/threat.py](sim/threat.py)).
- `sardine_escape_angle` (default 0 = straight away) turns the flight aside, away from the course of the sailfish.
- `sardine_fear_shape` (default "circle"; option "egg", only with the threat rule "distance") makes the zone in which a sailfish is noticed farthest ahead and narrower beside it (`sardine_fear_ahead`, `sardine_fear_side`); `sardine_fear_trail` (default off) adds a tail along its recent path that narrows with age.
- `sardine_escape_side_hold` (default 0 = off; rejected for the research reference) makes a sardine within that many degrees of the sailfish's course keep the side toward which it is swimming.
- Eat algae, reproduce by `sardine_eat_threshold`, starve by `sardine_starvation_time`.
- Track `hunger_timer`, `food_counter`, and `age` (seconds).

Sailfish:
- Seven-state machine (PATROL → TRACK_SCHOOL → ORBIT_BAITBALL → TARGET_LOCK or BAITBALL_STRIKE → BURST_ATTACK/RECOVER) managed by `transitions.Machine` on each instance.
- PATROL: wander + sailfish flocking until sardines appear within awareness radius.
- TRACK_SCHOOL: COM pursuit + vulnerability-scored target acquisition; transitions into ORBIT_BAITBALL when a useful dense baitball exists.
- ORBIT_BAITBALL: each sailfish accumulates its own orbit angle at its own speed and direction (per-fish `_orbit_speed_mult`, `_orbit_dir`, `_orbit_radius_mult` set at spawn), so fish naturally spread out around the perimeter instead of rotating together in a conga line. Stable per-fish lateralization (`attack_side` ±1, `lateralization_bias`) biases edge-target selection toward a preferred flank. Inward pressure tapers to zero inside the falloff radius and is capped per-frame. Drift damping counteracts detected baitball movement. Inter-sailfish spacing force breaks conga-line following. Deliberate strikes are patience/cooldown gated AND limited by `sailfish_max_simultaneous_baitball_strikes` and per-fish `_individual_strike_cooldown`.
- TARGET_LOCK: stable single-target lock with predictive interception (`prediction_time` cap). Near active baitballs, lock is suppressed unless the target is on the outer edge.
- Quick-reach preference (`sailfish_target_reach_weight`, default 0 = off): adds to a sardine's target score the sooner this fish could have it within eating range, given both velocities. Counts only while the fish may eat and no baitball is tracked. It reads no other sailfish.
- Faster course correction (`sailfish_pursuit_turn_gain`, default 1 = off): during TARGET_LOCK and BURST_ATTACK a fish that is not sated steers as if its course error to the target were this many times as large, at most 90 degrees. Its greatest strength stays the same.
- Change of target (`sailfish_target_switch_gain`, default 0 = off): during TARGET_LOCK a hungry fish looks every `sailfish_target_check_interval` (0.5 s) and changes to the sardine with the shortest reach time if that is shorter by at least this many seconds. Not while handling or sated, in a burst or recovery, or near a baitball.
- BURST_ATTACK: same interception at burst speed/force multipliers. Transitions to RECOVER when burst timer expires.
- BAITBALL_STRIKE: high-speed center pass-through across baitball. Used as one deliberate strike mode after orbit patience.
- RECOVER: post-burst/strike recovery; exits to ORBIT_BAITBALL when baitball context remains valid, otherwise to TRACK_SCHOOL/TARGET_LOCK.
- Capture handling time (`sailfish_capture_handling_time`, default 0 = off): after a credited capture the fish cannot capture again for this long. It keeps swimming, targeting, bursting, and scaring sardines. It is independent of RECOVER, which follows a burst and changes movement.
- Handling speed (`sailfish_handling_speed_mult`, default 1.0 = off): while the handling timer runs, limits the fish's speed to this share of cruise speed in every state, bursts included, but never below `sailfish_min_speed`. It reads only the fish's own timer.
- Swimming with momentum (`sailfish_glide_length`, default 0 = off; [sim/swimming.py](sim/swimming.py)): the limits of state, handling, and being sated set the wanted speed; drag, braking, and limited strength set the actual one. `sailfish_effort_cost_enabled` (default off) then charges effort instead of speed.
- Energy reserve (always on; [sim/energy.py](sim/energy.py)): swimming drains a reserve, captures fill it. It is the only hunger mechanism of sailfish. A fish is sated from reaching `sailfish_energy_sated_above` until it falls to `sailfish_energy_hungry_below`. With `sailfish_sated_speed_mult` below 1.0 (default 1.0 = off) a sated fish swims slower, as with Handling speed. A sated fish still eats what it reaches. No fish knows another fish's reserve.
- Starvation (`sailfish_starvation_enabled`, default on): a sailfish dies when its reserve cannot pay for the step and no meal in that step covers the rest. Births count captures (`sailfish_eat_threshold`) and do not touch the reserve.
- Capture in front (`sailfish_capture_side_reach`, default 0 = off): a sardine within eating range must also be ahead of the fish and at most this many pixels to the side of its course ([sim/capture.py](sim/capture.py)).
- Mouth zone (`sailfish_mouth_front_reach`, default 0 = off; `sailfish_mouth_side_reach`): a sardine that could be eaten is only touched, not eaten, unless it is at most this many pixels ahead of the fish and at most `sailfish_mouth_side_reach` beside its course ([sim/capture.py](sim/capture.py)).
- Capture ownership (`sailfish_unique_capture_ownership`, default off): when on, or when a handling time is set, a sardine reached by two sailfish in one step feeds only the first in update order. When off, both are credited (original rule).
- Cooperative herding: each frame `simulation.py` detects dense sardine clusters (`_detect_baitballs`) and pushes `_BaitballInfo` to each sailfish. Sailfish in ORBIT_BAITBALL use stable slot assignment + orbit rotation to maintain distributed pressure.
- HUD shows per-state counts `[P# T# O# L# B# X# R#]` and baitball/orbit/strike debug counters at 4 Hz.

Algae:
- Slow alignment-dominant drift in own grid.
- Respawn through accumulator up to `algae_max_count`.

Rendering:
- Single batch for fish/algae shapes.
- Each frame the vertices and colours of all sardine triangles are computed with NumPy and written into the batch's vertex buffers in one pass. The triangles, their shape maps and the handling of births and deaths are unchanged; shape by shape is the fallback.
- HUD + optional population graph overlays.
- Sardine color transition resets are handled to avoid stale-color carryover.
- Renderer reconciliation safety-net detects and prunes stale cached shapes on count mismatch (no normal-path cost).
- On macOS, `update()` can run twice before `draw()` during full-screen and resize transitions. The renderer skips shapes it already holds, and [main.py](main.py) rebuilds all shapes after every resize.

### The research reference (K)

`python main.py --config ref` starts the final reference of the rules-based research, K: [config/reference_visit.json](config/reference_visit.json), all settings, read only. K was validated with eight sailfish and 600 sardines in a world of 1400 × 700 px, on visits of 150 s. It is a reference for experiments, not a calibrated model: no value below is measured on sailfish or sardines. The program defaults and the other profiles differ from it on purpose.

Result: in those worlds eight fish got more sardines per fish than one, because sardines fleeing one fish came within reach of the others. The lead was shown if sardines notice a fast fish from 140 px, fear near and far fish alike, and a stomach holds 41 sardines; it was not shown if sardines fear the nearer fish more, notice fish only from 100 px, or, per minute, with a stomach of 23 sardines. No fish responds to a partner itself.

The app shows K's hunting and escape rules, not its validated world. At start it lays [config/reference_view.json](config/reference_view.json) over K and prints each changed value next to the validated one:
- 5000 sardines, 15 sailfish (at most 20) and 800 algae, in a world the size of the window. A resized or full-screen window is another world, with another density.
- Algae regrow and sardines are born from them, so the school stays near its cap. In the research, eaten sardines were not replaced.
- Sailfish starve and breed, with the default energy economy (capacity 140, 20 per sardine, hungry below 40, full above 100). Under K's own economy a full fish practically never gets hungry again.

Other differences from the research worlds:
- Every fish starts half full, not at 0 to 40%.
- The rules for wounds, for fear weighted by distance, and for fish that ignore each other were tested only in research programs that are not part of this repository, so the validation cannot be repeated with the app.
- The app always starts from the same places, follows real time (steps of at most 1/20 s instead of exactly 1/60 s), and does not end after 150 s.

State of every setting that the research added or changed ("reference": the value in K is in the final reference):

| Setting | Meaning | Default | K | State |
| --- | --- | --- | --- | --- |
| `sailfish_glide_length` | Coasting distance (px) over which a too fast fish slows down | 0 (off) | 500 | reference |
| `sailfish_pursuit_turn_gain` | How strongly a fish corrects its course in a chase | 1 (off) | 3 | reference, with the mouth zone |
| `sailfish_target_switch_gain` | Changes to a sardine it can reach this many seconds sooner | 0 (off) | 1 | reference |
| `sailfish_target_check_interval` | Seconds between two such looks | 0.5 | 0.5 | reference |
| `sailfish_target_reach_weight` | Prefers sardines within quick reach | 0 (off) | 0 | option, stays off |
| `sailfish_target_shared_penalty_weight` | Avoids sardines that partners chase (older than the research) | 1.1 | 0 | reference: no penalty |
| `sailfish_capture_handling_time` | Seconds after a catch without another catch | 0 (off) | 0.5 | reference |
| `sailfish_unique_capture_ownership` | One sardine feeds one fish | off | on | reference |
| `sailfish_handling_speed_mult` | Speed limit while handling a catch | 1 (off) | 1 | option, stays off |
| `sailfish_capture_side_reach` | Eats only ahead, at most this far beside the course (px) | 0 (off) | 12 | reference |
| `sailfish_mouth_front_reach` | Mouth zone: at most this far ahead (px) | 0 (off) | 18 | reference |
| `sailfish_mouth_side_reach` | Mouth zone: at most this far beside (px) | 6 | 6 | reference |
| `sailfish_effort_cost_enabled` | Energy is charged for effort, not for speed | off | on | reference |
| `sailfish_sated_speed_mult` | Speed limit of a full fish | 1 (off) | 0.32 | reference |
| `sailfish_energy_per_capture` | Energy from one sardine | 20 | 14,700 | reference |
| `sailfish_energy_speed_cost` | Extra cost of swimming at 250 px/s | 3 | 3 | reference |
| `sailfish_energy_hungry_below` | Reserve at which a full fish is hungry again | 40 | 0 | reference |
| `sailfish_energy_sated_above` | Reserve from which a fish is full | 100 | 602,700 | reference |
| `sailfish_energy_capacity` | Largest reserve | 140 | 602,700 | reference |
| `sardine_threat_rule` | What makes a sailfish noticeable | `distance` | `speed` | reference; `approach` is exploratory |
| `radius_flee_near` | Smallest notice distance under `approach` (px) | 45 | 45 | option; no effect in K |
| `sardine_escape_angle` | Flight turned away from the fish's course (degrees) | 0 (off) | 30 | reference |
| `sardine_escape_side_hold` | Keeps the side of flight close to that course (degrees) | 0 (off) | 0 | rejected |
| `sardine_fear_shape` | Notice zone: circle or egg | `circle` | `circle` | egg: option, stays off |
| `sardine_fear_ahead` | Reach of the egg ahead | 0.8 | 0.8 | belongs to the egg |
| `sardine_fear_side` | Reach of the egg beside | 0.5 | 0.5 | belongs to the egg |
| `sardine_fear_trail` | Tail of the egg along the fish's path | off | off | belongs to the egg |
| `sardine_fear_trail_seconds` | Length of the tail (s) | 1.5 | 1.5 | belongs to the egg |
| `sardine_fear_trail_end` | Width at the end of the tail | 0.2 | 0.2 | belongs to the egg |

The program defaults plus the 29 values of this table do not give K. K differs from the defaults in 34 more settings; in 25 of them the original hunters already had K's value (for example sprints of 1.4 s instead of 0.6 s), and the other nine set numbers, algae, starvation, births and one radius without effect. Use the complete file [config/reference_visit.json](config/reference_visit.json).

---

## 4) Sardine Color Pipeline

Configuration split:
- `sardine_color_driver`
  - `velocity`: scalar from heading/speed/turn channels.
  - `age`: scalar from `min(age / sardine_age_gradient_seconds, 1.0)`.
- `sardine_color_palette`
  - `white`, `rainbow`, `cool`, `warm`, `ocean`, `sunset`, `mono`.

Pipeline contract:
1. Compute normalized driver scalar.
2. Apply selected palette mapping to that scalar.

Behavior notes:
- `white` bypasses dynamic color writes.
- Restricted palettes use cyclic mapping to avoid wrap flicker.
- `mono` maps scalar intensity to brightness.

Migration behavior:
- Old `use_velocity_coloring: true` -> velocity driver + rainbow palette.
- Old `sardine_color_mode` -> best-effort mapping into driver/palette fields.

---

## 5) Config and UI

Runtime menu:
- Data rows across 10 sections + Save row.
- Sections: SARDINES, MOUSE PREDATOR, SAILFISH — FLOCKING, SAILFISH — HUNTING, SAILFISH — BURST, ALGAE, ECOLOGY, DEBUG VISUALIZATION, PERFORMANCE, POWER MANAGEMENT.
- SAILFISH — HUNTING: all pursuit, targeting, baitball detection/orbit/strike scoring, lateralization, orbit variation, proto-collaboration, anchor, attack suppression, and inter-sailfish spacing fields.
- SAILFISH — BURST: burst trigger/duration/cooldown, speed/force multipliers, recovery duration.
- DEBUG VISUALIZATION: master toggle + per-layer sub-toggles for all debug overlays.
- PERFORMANCE: frame timing HUD toggle, baitball detect interval, GPU sardine forces toggle.
- POWER MANAGEMENT: prevent system sleep toggle.
- Visible rows: 16, with scrolling indicators.
- A row can carry an explanation (`help_text` of `_MenuItem`, `_ToggleItem` and `_CycleItem`), shown below the panel while it is selected. Every menu row of a research setting (section 3) has one, and so has SF starvation. It names the value of the research reference where that differs from "off". The box holds about five lines.
- Research settings without a menu row: the energy values other than the sated speed, `sailfish_effort_cost_enabled`, `sailfish_unique_capture_ownership`, `sailfish_target_check_interval` and `radius_flee_near`. Set them in the settings file of the profile.

Sardine color controls in menu:
- Color driver (velocity/age)
- Color palette (7 palettes)
- Velocity channel weights
- Age gradient seconds

Profiles: `sim` (default), `exp` and `ref`; files and saving are described in [README.md](README.md), the code is `CONFIG_FILES` and `select_config()` in [main.py](main.py). `save_config()` refuses to write the file of `ref`. A missing `sim` file is first copied from [config/sim_settings.json](config/sim_settings.json); a missing `exp` file means the code defaults; a missing `ref` file stops the start.

Persistence:
- Save to the file of the profile via atomic write.
- Load with type coercion, enum and range checks, and migration. Values that fail are skipped and the default counts. Settings with limits are checked by the same functions in `SimConfig`.

Keyboard and mouse controls: [README.md](README.md).

---

## 6) Known Constraints

- Menu still does not expose direct editable rows for `num_sardines` / `num_sailfish`.
- Cross-field radius constraints are not hard-enforced in menu logic.
- `cell_size` is not auto-adjusted when radii are changed live.
- No in-app undo/reset-to-defaults flow.
- No profile reads the size of the screen: `pyglet.canvas` does not exist in pyglet 2.1, so `main.py` falls back to a window of 1400 × 700 points. Where pyglet counts physical pixels (Retina), the world is then twice as wide and high until the window is enlarged.
- Below 500 sardines their forces are computed one by one, from 500 on as arrays or, with `sardine_use_gpu`, on the graphics card. The first two agree to rounding. The card works with 32-bit numbers, so a sardine almost exactly on a limit of a rule can be treated differently for one step.
- With the `sim` profile in a screen-sized world (3024 × 1718 px: about 5,000 sardines, 20 sailfish and 400 algae) a frame takes about 15 ms on an Apple M5 with the graphics card on: 12 ms for the simulation, 3 ms for drawing. So the app runs at about its 60 frames per second there, a NumPy-only run (no graphics card) at about 15. The school reaches the profile's limit of 10,000 sardines in a minute or two; then a frame takes about 31 ms (32 frames per second). The research reference in its validated world (600 sardines) needs about 6 ms, and a little more once fewer than 500 sardines are left.
- A settings file with energy marks that contradict each other loses all three; in code they raise an error.
- Most older settings have no limits. A hand-edited file with, for example, `cell_size` or `target_fps` 0 or a negative number of animals still stops the start.
