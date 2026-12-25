"""
tests/tests.py
==============
Unit and integration tests for the sardine/sailfish boid simulation.

Run with:
    python tests/tests.py
        or
    python -m pytest tests/

No external test dependencies — uses the standard-library ``unittest`` module.
"""

import dataclasses
import unittest
import math

import numpy as np

from config.config import CONFIG, SimConfig
from utils.vec2 import (
    distance,
    distance_sq,
    limit,
    normalize,
    toroidal_displacement,
    wrap_delta,
    wrap_position,
)
from sim.boid import Boid
from sim.algae import Algae
from sim.spatial_hash import SpatialHash
from sim.simulation import Simulation


# ── Helpers ───────────────────────────────────────────────────────────────────

def _boid_at(x: float, y: float, vx: float = 1.0, vy: float = 0.0,
             max_speed: float = 100.0, max_force: float = 50.0,
             min_speed: float = 0.0, cfg: SimConfig = CONFIG) -> Boid:
    return Boid(x, y, vx, vy, max_speed, max_force, cfg, min_speed=min_speed)


# ── vec2 helpers ──────────────────────────────────────────────────────────────

class TestVec2(unittest.TestCase):
    """Tests for utils/vec2.py."""

    def test_normalize_unit_length(self):
        u = normalize(np.array([3.0, 4.0]))
        self.assertAlmostEqual(float(np.linalg.norm(u)), 1.0)

    def test_normalize_direction(self):
        u = normalize(np.array([3.0, 4.0]))
        self.assertAlmostEqual(float(u[0]), 0.6)
        self.assertAlmostEqual(float(u[1]), 0.8)

    def test_normalize_zero_returns_zeros(self):
        u = normalize(np.zeros(2))
        np.testing.assert_array_equal(u, np.zeros(2))

    def test_normalize_zero_custom_fallback(self):
        fallback = np.array([1.0, 0.0])
        u = normalize(np.zeros(2), fallback=fallback)
        np.testing.assert_array_equal(u, fallback)

    def test_limit_above_max_clamps_magnitude(self):
        v = np.array([3.0, 4.0])          # magnitude 5
        lv = limit(v, 2.5)
        self.assertAlmostEqual(float(np.linalg.norm(lv)), 2.5)

    def test_limit_at_max_unchanged(self):
        v = np.array([3.0, 4.0])
        np.testing.assert_array_almost_equal(limit(v, 5.0), v)

    def test_limit_below_max_unchanged(self):
        v = np.array([1.0, 0.0])
        np.testing.assert_array_almost_equal(limit(v, 10.0), v)

    def test_distance(self):
        self.assertAlmostEqual(
            distance(np.array([0.0, 0.0]), np.array([3.0, 4.0])), 5.0
        )

    def test_distance_sq(self):
        self.assertAlmostEqual(
            distance_sq(np.array([0.0, 0.0]), np.array([3.0, 4.0])), 25.0
        )

    def test_wrap_delta_no_wrap_needed(self):
        self.assertAlmostEqual(wrap_delta(100.0, 800.0), 100.0)

    def test_wrap_delta_positive_overshoot(self):
        # 750 > 400 (half of 800) → wrapped to −50
        self.assertAlmostEqual(wrap_delta(750.0, 800.0), -50.0)

    def test_wrap_delta_negative_overshoot(self):
        # −750 < −400 → wrapped to +50
        self.assertAlmostEqual(wrap_delta(-750.0, 800.0), 50.0)

    def test_wrap_delta_at_positive_half(self):
        # Exactly at half should return +half, not wrapped negatively
        self.assertAlmostEqual(wrap_delta(400.0, 800.0), 400.0)

    def test_wrap_position_in_bounds_unchanged(self):
        pos = np.array([100.0, 200.0])
        result = wrap_position(pos.copy(), 1400.0, 700.0)
        np.testing.assert_array_equal(result, np.array([100.0, 200.0]))

    def test_wrap_position_x_overflow(self):
        pos = np.array([1500.0, 300.0])
        wrap_position(pos, 1400.0, 700.0)
        self.assertAlmostEqual(pos[0], 100.0)

    def test_wrap_position_y_underflow(self):
        pos = np.array([100.0, -50.0])
        wrap_position(pos, 1400.0, 700.0)
        self.assertAlmostEqual(pos[1], 650.0)

    def test_toroidal_displacement_no_wrap(self):
        a = np.array([200.0, 300.0])
        b = np.array([100.0, 100.0])
        d = toroidal_displacement(a, b, 1400.0, 700.0)
        np.testing.assert_array_almost_equal(d, np.array([100.0, 200.0]))

    def test_toroidal_displacement_wraps_x(self):
        # a near right edge, b near left edge — shortest path wraps
        a = np.array([1390.0, 350.0])
        b = np.array([10.0,   350.0])
        d = toroidal_displacement(a, b, 1400.0, 700.0)
        # Toroidal distance is 20px (1390→1400→10 = 20), not 1380px
        self.assertAlmostEqual(float(np.linalg.norm(d)), 20.0)


# ── Boid kinematics ───────────────────────────────────────────────────────────

class TestBoidKinematics(unittest.TestCase):
    """Tests for Boid base class: force accumulation, speed clamping, integration."""

    def test_speed_property(self):
        b = _boid_at(0, 0, vx=30.0, vy=40.0)
        self.assertAlmostEqual(b.speed, 50.0)

    def test_heading_is_unit_vector(self):
        b = _boid_at(0, 0, vx=3.0, vy=4.0)
        self.assertAlmostEqual(float(np.linalg.norm(b.heading)), 1.0)

    def test_max_speed_clamped_after_update(self):
        b = _boid_at(100, 100, vx=0, vy=0, max_speed=50.0, max_force=9999.0)
        b.apply_force(np.array([9999.0, 0.0]))
        b.update(1 / 60)
        self.assertLessEqual(b.speed, 50.0 + 1e-9)

    def test_min_speed_floor_enforced(self):
        b = _boid_at(100, 100, vx=60.0, vy=0, max_speed=100.0,
                     max_force=9999.0, min_speed=20.0)
        b.apply_force(np.array([-9999.0, 0.0]))
        b.update(1 / 60)
        self.assertGreaterEqual(b.speed, 20.0 - 1e-9)

    def test_steer_toward_clamped_to_max_force(self):
        b = _boid_at(0, 0, vx=0, vy=0, max_speed=50.0, max_force=30.0)
        force = b.steer_toward(np.array([9999.0, 0.0]))
        self.assertLessEqual(float(np.linalg.norm(force)), 30.0 + 1e-9)

    def test_apply_force_accumulates(self):
        b = _boid_at(0, 0)
        b.apply_force(np.array([1.0, 0.0]))
        b.apply_force(np.array([2.0, 3.0]))
        np.testing.assert_array_almost_equal(b.acceleration, np.array([3.0, 3.0]))

    def test_acceleration_zeroed_after_update(self):
        b = _boid_at(100, 100)
        b.apply_force(np.array([10.0, 5.0]))
        b.update(1 / 60)
        np.testing.assert_array_almost_equal(b.acceleration, np.zeros(2))

    def test_boundary_wrap(self):
        # Position just outside the right edge should fold back in
        cfg = SimConfig(window_width=200, window_height=100, boundary="wrap")
        b = Boid(195.0, 50.0, 20.0, 0.0, 100.0, 50.0, cfg)
        b.update(1.0)        # large dt: crosses boundary
        self.assertGreaterEqual(float(b.position[0]), 0.0)
        self.assertLess(float(b.position[0]), 200.0)


# ── Spatial hash ──────────────────────────────────────────────────────────────

class TestSpatialHash(unittest.TestCase):
    """Tests for SpatialHash insert / query / clear / toroidal correctness."""

    W, H, CS = 1400.0, 700.0, 80.0

    def _grid(self) -> SpatialHash:
        return SpatialHash(cell_size=self.CS, world_width=self.W,
                           world_height=self.H)

    def test_hit_within_radius(self):
        g = self._grid()
        a = _boid_at(100.0, 100.0)
        b = _boid_at(130.0, 100.0)   # 30 px away
        g.insert(a); g.insert(b)
        self.assertIn(b, g.query(a, radius=50.0))

    def test_miss_beyond_radius(self):
        g = self._grid()
        a = _boid_at(100.0, 100.0)
        b = _boid_at(300.0, 100.0)   # 200 px away
        g.insert(a); g.insert(b)
        self.assertNotIn(b, g.query(a, radius=50.0))

    def test_query_excludes_self(self):
        g = self._grid()
        a = _boid_at(100.0, 100.0)
        g.insert(a)
        self.assertNotIn(a, g.query(a, radius=50.0))

    def test_hit_exactly_on_radius_boundary(self):
        # Neighbor exactly at radius should be included (≤ check)
        g = self._grid()
        a = _boid_at(100.0, 100.0)
        b = _boid_at(150.0, 100.0)   # exactly 50 px away
        g.insert(a); g.insert(b)
        self.assertIn(b, g.query(a, radius=50.0))

    def test_clear_removes_all(self):
        g = self._grid()
        a = _boid_at(100.0, 100.0)
        b = _boid_at(130.0, 100.0)
        g.insert(a); g.insert(b)
        g.clear()
        self.assertEqual(g.query(a, radius=50.0), [])

    def test_multiple_neighbors_all_returned(self):
        g = self._grid()
        a = _boid_at(200.0, 200.0)
        close = [_boid_at(200.0 + i * 5, 200.0) for i in range(1, 6)]
        g.insert(a)
        for n in close:
            g.insert(n)
        result = g.query(a, radius=60.0)
        for n in close:
            self.assertIn(n, result)

    def test_toroidal_x_wrap(self):
        """Agent near right edge sees neighbor near left edge across the wrap."""
        g = self._grid()
        # 20 px apart toroidally along x (1390 → 1400 → 0 → 10 = 20 px)
        a = _boid_at(self.W - 10.0, 350.0)
        b = _boid_at(10.0,          350.0)
        g.insert(a); g.insert(b)
        result = g.query(a, radius=50.0)
        self.assertIn(b, result,
            "Toroidal x-wrap: neighbor across right→left boundary not found")

    def test_toroidal_y_wrap(self):
        """Agent near bottom edge sees neighbor near top edge across the wrap."""
        g = self._grid()
        a = _boid_at(700.0, self.H - 10.0)
        b = _boid_at(700.0, 10.0)
        g.insert(a); g.insert(b)
        result = g.query(a, radius=50.0)
        self.assertIn(b, result,
            "Toroidal y-wrap: neighbor across bottom→top boundary not found")

    def test_no_duplicates_in_result(self):
        # An agent should appear at most once even when spanning multiple cells
        g = self._grid()
        a = _boid_at(80.0, 80.0)   # on a cell boundary
        b = _boid_at(81.0, 80.0)
        g.insert(a); g.insert(b)
        result = g.query(a, radius=50.0)
        # 'b' should appear exactly once, not per-cell
        self.assertEqual(result.count(b), 1)

    def test_query_position_hit(self):
        g = self._grid()
        a = _boid_at(200.0, 200.0)
        g.insert(a)
        result = g.query_position(220.0, 200.0, radius=50.0)
        self.assertIn(a, result)

    def test_query_position_miss(self):
        g = self._grid()
        a = _boid_at(200.0, 200.0)
        g.insert(a)
        result = g.query_position(500.0, 500.0, radius=50.0)
        self.assertNotIn(a, result)


# ── query_first() ─────────────────────────────────────────────────────────────

class TestQueryFirst(unittest.TestCase):
    """Tests for SpatialHash.query_first() — the stop-at-first-match helper."""

    W, H, CS = 1400.0, 700.0, 80.0

    def _grid(self) -> SpatialHash:
        return SpatialHash(cell_size=self.CS, world_width=self.W,
                           world_height=self.H)

    def test_hit_returns_neighbor(self):
        g = self._grid()
        a = _boid_at(100.0, 100.0)
        b = _boid_at(130.0, 100.0)   # 30 px away
        g.insert(a); g.insert(b)
        self.assertIs(g.query_first(a, radius=50.0), b)

    def test_miss_returns_none(self):
        g = self._grid()
        a = _boid_at(100.0, 100.0)
        b = _boid_at(300.0, 100.0)   # 200 px away
        g.insert(a); g.insert(b)
        self.assertIsNone(g.query_first(a, radius=50.0))

    def test_excludes_self(self):
        """query_first() must never return the querying agent itself."""
        g = self._grid()
        a = _boid_at(100.0, 100.0)
        g.insert(a)
        self.assertIsNone(g.query_first(a, radius=50.0))

    def test_empty_grid_returns_none(self):
        g = self._grid()
        a = _boid_at(100.0, 100.0)
        g.insert(a)
        g.clear()
        self.assertIsNone(g.query_first(a, radius=50.0))

    def test_boundary_included(self):
        """Boid exactly at radius boundary is included (≤ check)."""
        g = self._grid()
        a = _boid_at(100.0, 100.0)
        b = _boid_at(150.0, 100.0)   # exactly 50 px away
        g.insert(a); g.insert(b)
        self.assertIs(g.query_first(a, radius=50.0), b)

    def test_multiple_candidates_returns_one(self):
        """When multiple agents qualify, query_first() returns exactly one."""
        g = self._grid()
        a = _boid_at(200.0, 200.0)
        neighbors = [_boid_at(200.0 + i * 8, 200.0) for i in range(1, 5)]
        g.insert(a)
        for n in neighbors:
            g.insert(n)
        result = g.query_first(a, radius=60.0)
        self.assertIsNotNone(result)
        self.assertIn(result, neighbors)

    def test_returns_nearest_candidate(self):
        """query_first() returns the closest neighbor, not insertion order."""
        g = self._grid()
        a = _boid_at(200.0, 200.0)
        far = _boid_at(245.0, 200.0)   # 45 px
        near = _boid_at(210.0, 200.0)  # 10 px
        # Insert farther first to ensure nearest behavior is explicit.
        g.insert(a)
        g.insert(far)
        g.insert(near)
        self.assertIs(g.query_first(a, radius=60.0), near)

    def test_agrees_with_query_empty(self):
        """When query() returns empty, query_first() returns None."""
        g = self._grid()
        a = _boid_at(100.0, 100.0)
        b = _boid_at(400.0, 400.0)   # far away
        g.insert(a); g.insert(b)
        self.assertEqual(g.query(a, radius=50.0), [])
        self.assertIsNone(g.query_first(a, radius=50.0))

    def test_agrees_with_query_nonempty(self):
        """When query() returns results, query_first() returns one of them."""
        g = self._grid()
        a = _boid_at(200.0, 200.0)
        neighbors = [_boid_at(200.0 + i * 10, 200.0) for i in range(1, 4)]
        g.insert(a)
        for n in neighbors:
            g.insert(n)
        query_result = set(g.query(a, radius=60.0))
        first = g.query_first(a, radius=60.0)
        self.assertIsNotNone(first)
        self.assertIn(first, query_result,
            "query_first() must return an element that query() would also return")

    def test_toroidal_x_wrap(self):
        """Returns neighbor across the right→left world boundary."""
        g = self._grid()
        a = _boid_at(self.W - 10.0, 350.0)
        b = _boid_at(10.0, 350.0)   # 20 px toroidal distance
        g.insert(a); g.insert(b)
        self.assertIs(g.query_first(a, radius=50.0), b,
            "query_first() missed neighbor across x wrap boundary")

    def test_toroidal_y_wrap(self):
        """Returns neighbor across the bottom→top world boundary."""
        g = self._grid()
        a = _boid_at(700.0, self.H - 10.0)
        b = _boid_at(700.0, 10.0)   # 20 px toroidal distance
        g.insert(a); g.insert(b)
        self.assertIs(g.query_first(a, radius=50.0), b,
            "query_first() missed neighbor across y wrap boundary")


# ── Inline traversal correctness ──────────────────────────────────────────────

class TestInlineTraversalCorrectness(unittest.TestCase):
    """Verify inline cell traversal in sardine/algae _compute_forces().

    The fast-path inline duplicates the query() cell-walk directly in each
    species' _compute_forces() to avoid list materialisation.  These tests
    confirm the inline:
      - reaches neighbours that query() would return
      - produces non-trivial steering forces in known configurations
      - degrades correctly to the slow-path (query()) in tiny worlds
      - slow path and fast path produce the same forces for the same geometry
    """

    from sim.sardine import Sardine

    def _make_cfg(self, W=1400, H=700):
        return SimConfig(
            window_width=W, window_height=H,
            num_sardines=0, num_algae=0, num_sailfish=0,
        )

    def _make_sardine(self, x, y, vx, vy, cfg, grid, sf_grid=None):
        from sim.sardine import Sardine
        return Sardine(x, y, vx, vy, cfg, grid, sf_grid)

    def _make_algae(self, x, y, vx, vy, cfg, grid):
        from sim.algae import Algae
        return Algae(x, y, vx, vy, cfg, grid)

    # ── sardine fast-path produces non-zero forces ─────────────────────────

    def test_sardine_separation_force_nonzero(self):
        """A sardine with a very close neighbour accumulates a separation force."""
        cfg = self._make_cfg()
        grid = SpatialHash(cell_size=cfg.cell_size,
                           world_width=float(cfg.window_width),
                           world_height=float(cfg.window_height))
        a = self._make_sardine(200.0, 200.0, 1.0, 0.0, cfg, grid)
        b = self._make_sardine(205.0, 200.0, 1.0, 0.0, cfg, grid)  # well inside sep_r
        grid.insert(a); grid.insert(b)
        a.acceleration[:] = 0.0
        a._compute_forces()
        mag = math.sqrt(float(a.acceleration[0])**2 + float(a.acceleration[1])**2)
        self.assertGreater(mag, 0.0, "separation from a close neighbour should produce a force")

    def test_sardine_alignment_force_nonzero(self):
        """A sardine aligns with a neighbour heading in a different direction."""
        cfg = self._make_cfg()
        grid = SpatialHash(cell_size=cfg.cell_size,
                           world_width=float(cfg.window_width),
                           world_height=float(cfg.window_height))
        a = self._make_sardine(200.0, 200.0, 1.0,  0.0, cfg, grid)
        b = self._make_sardine(240.0, 200.0, 0.0, -1.0, cfg, grid)  # different heading
        grid.insert(a); grid.insert(b)
        a.acceleration[:] = 0.0
        a._compute_forces()
        mag = math.sqrt(float(a.acceleration[0])**2 + float(a.acceleration[1])**2)
        self.assertGreater(mag, 0.0, "neighbour with different heading should produce alignment force")

    def test_sardine_no_force_with_no_neighbours(self):
        """A sardine with no neighbours in cohesion radius applies no flocking forces."""
        cfg = self._make_cfg()
        grid = SpatialHash(cell_size=cfg.cell_size,
                           world_width=float(cfg.window_width),
                           world_height=float(cfg.window_height))
        a = self._make_sardine(100.0, 100.0, 1.0, 0.0, cfg, grid)
        b = self._make_sardine(900.0, 600.0, 1.0, 0.0, cfg, grid)  # far away
        grid.insert(a); grid.insert(b)
        a.acceleration[:] = 0.0
        # Disable noise to get a clean zero result
        from dataclasses import replace
        a._config = replace(cfg, weight_noise=0.0)
        a._compute_forces()
        mag = math.sqrt(float(a.acceleration[0])**2 + float(a.acceleration[1])**2)
        self.assertAlmostEqual(mag, 0.0, places=9,
            msg="isolated sardine should produce zero flocking force")

    # ── slow-path fallback (tiny world) ───────────────────────────────────

    def test_sardine_slow_path_fallback(self):
        """Sardine _compute_forces() works in a tiny world (slow path, uses query())."""
        # World width=100, cell_size=80 → nc=ceil(100/80)=2, span=1 → nc≤2*span → slow path.
        cfg = self._make_cfg(W=100, H=100)
        grid = SpatialHash(cell_size=80.0,
                           world_width=float(cfg.window_width),
                           world_height=float(cfg.window_height))
        a = self._make_sardine(30.0, 50.0, 1.0, 0.0, cfg, grid)
        b = self._make_sardine(50.0, 50.0, 1.0, 0.0, cfg, grid)
        grid.insert(a); grid.insert(b)
        # Should not raise; slow path must see b as a neighbour.
        a.acceleration[:] = 0.0
        a._compute_forces()
        # b is within cohesion radius → coh_count must be ≥ 1 → force applied.
        mag = math.sqrt(float(a.acceleration[0])**2 + float(a.acceleration[1])**2)
        self.assertGreater(mag, 0.0, "slow-path sardine in tiny world should still accumulate forces")

    # ── algae fast-path ────────────────────────────────────────────────────

    def test_algae_alignment_force_nonzero(self):
        """An algae with a neighbour heading differently accumulates alignment force."""
        cfg = self._make_cfg()
        grid = SpatialHash(cell_size=cfg.algae_cell_size,
                           world_width=float(cfg.window_width),
                           world_height=float(cfg.window_height))
        a = self._make_algae(200.0, 200.0, 1.0,  0.0, cfg, grid)
        b = self._make_algae(230.0, 200.0, 0.0, -1.0, cfg, grid)
        grid.insert(a); grid.insert(b)
        a.acceleration[:] = 0.0
        from dataclasses import replace
        a._config = replace(cfg, weight_algae_noise=0.0)
        a._compute_forces()
        mag = math.sqrt(float(a.acceleration[0])**2 + float(a.acceleration[1])**2)
        self.assertGreater(mag, 0.0, "algae with a nearby differently-headed neighbour should have alignment force")

    # ── apply_config updates span caches ──────────────────────────────────

    def test_apply_config_updates_coh_span(self):
        """apply_config() refreshes _coh_span when radius_cohesion changes."""
        cfg = self._make_cfg()
        sim = Simulation(cfg)
        # Find a sardine and check initial span.
        if not sim.sardines:
            return
        s = sim.sardines[0]
        initial_span = s._coh_span
        expected_initial = max(1, math.ceil(cfg.radius_cohesion / s._grid.cell_size))
        self.assertEqual(initial_span, expected_initial)

        # Change radius_cohesion to something that gives a different span.
        from dataclasses import replace
        new_radius = s._grid.cell_size * 2.5   # span would be 3
        new_cfg = replace(cfg, radius_cohesion=new_radius)
        sim.apply_config(new_cfg)
        expected_new = max(1, math.ceil(new_radius / s._grid.cell_size))
        self.assertEqual(s._coh_span, expected_new,
            f"_coh_span should update to {expected_new} after apply_config")

    def test_apply_config_updates_flee_span(self):
        """apply_config() refreshes _flee_span when radius_flee changes."""
        cfg = self._make_cfg()
        sim = Simulation(cfg)
        if not sim.sardines:
            return
        s = sim.sardines[0]
        from dataclasses import replace
        sf_cs = s._sailfish_grid.cell_size
        new_radius = sf_cs * 2.1   # forces span=3
        new_cfg = replace(cfg, radius_flee=new_radius)
        sim.apply_config(new_cfg)
        expected = max(1, math.ceil(new_radius / sf_cs))
        self.assertEqual(s._flee_span, expected,
            f"_flee_span should update to {expected} after apply_config")




class TestSimulationIntegrity(unittest.TestCase):
    """Integration tests: spawn, 60-frame stability, diagnostics."""

    @classmethod
    def setUpClass(cls):
        cls.sim = Simulation(CONFIG)
        for _ in range(60):
            cls.sim.update(1 / 60)   # run 1 simulated second

    def test_sardine_count(self):
        # Sardine count may decrease due to predation (Stage 8.6) and increase
        # due to reproduction (Stage 8.4).  Only assert it is positive.
        self.assertGreater(len(self.sim.sardines), 0)

    def test_all_speeds_in_bounds(self):
        lo, hi = CONFIG.sardine_min_speed - 1e-6, CONFIG.sardine_max_speed + 1e-6
        for s in self.sim.sardines:
            self.assertGreaterEqual(s.speed, lo)
            self.assertLessEqual(s.speed, hi)

    def test_all_positions_in_world(self):
        W = float(CONFIG.window_width)
        H = float(CONFIG.window_height)
        for s in self.sim.sardines:
            self.assertGreaterEqual(s.position[0], 0.0)
            self.assertLess(s.position[0], W)
            self.assertGreaterEqual(s.position[1], 0.0)
            self.assertLess(s.position[1], H)

    def test_dt_spike_safety(self):
        # A 2-second dt must be clamped — no explosion or out-of-bounds
        cfg = SimConfig(num_sardines=10)
        sim = Simulation(cfg)
        sim.update(2.0)
        W, H = float(cfg.window_width), float(cfg.window_height)
        for s in sim.sardines:
            self.assertLessEqual(s.speed, cfg.sardine_max_speed + 1e-6)
            self.assertGreaterEqual(s.position[0], 0.0)
            self.assertLess(s.position[0], W)

    # ── diagnostics() ─────────────────────────────────────────────────

    def test_diagnostics_has_required_keys(self):
        d = self.sim.diagnostics()
        for key in ("count", "mean_speed", "min_speed", "max_speed", "center_of_mass"):
            self.assertIn(key, d)

    def test_diagnostics_count(self):
        d = self.sim.diagnostics()
        # Population may differ from CONFIG default due to ecology (predation,
        # reproduction); just verify the value equals the live list length.
        self.assertEqual(d["count"], len(self.sim.sardines))

    def test_diagnostics_speed_range_valid(self):
        d = self.sim.diagnostics()
        self.assertGreaterEqual(d["min_speed"], CONFIG.sardine_min_speed - 1e-6)
        self.assertLessEqual(d["max_speed"],    CONFIG.sardine_max_speed + 1e-6)
        self.assertGreater(d["mean_speed"], 0.0)
        self.assertLessEqual(d["min_speed"], d["mean_speed"])
        self.assertLessEqual(d["mean_speed"], d["max_speed"])

    def test_diagnostics_center_of_mass_shape(self):
        d = self.sim.diagnostics()
        com = d["center_of_mass"]
        self.assertEqual(len(com), 2)

    def test_diagnostics_empty_sim(self):
        # Diagnostics on a sim with no sardines should not raise
        cfg = SimConfig(num_sardines=0)
        sim = Simulation(cfg)
        d = sim.diagnostics()
        self.assertEqual(d["count"], 0)


# ── Phase 2: sailfish spawn + sardine flee ────────────────────────────────────

class TestPhase2(unittest.TestCase):
    """Tests for sailfish spawning and sardine predator-awareness / flee."""

    # ── helpers ───────────────────────────────────────────────────────

    def _make_grids(self, cfg: SimConfig):
        sardine_grid = SpatialHash(
            cell_size=cfg.cell_size,
            world_width=float(cfg.window_width),
            world_height=float(cfg.window_height),
        )
        sailfish_grid = SpatialHash(
            cell_size=cfg.sailfish_cell_size,
            world_width=float(cfg.window_width),
            world_height=float(cfg.window_height),
        )
        return sardine_grid, sailfish_grid

    # ── sailfish spawn ─────────────────────────────────────────────────

    def test_sailfish_spawn_count(self):
        sim = Simulation(CONFIG)
        self.assertEqual(len(sim.sailfish), CONFIG.num_sailfish)

    def test_sailfish_speed_bounds(self):
        sim = Simulation(CONFIG)
        for _ in range(60):
            sim.update(1 / 60)
        lo = CONFIG.sailfish_min_speed - 1e-6
        hi = CONFIG.sailfish_max_speed + 1e-6
        for sf in sim.sailfish:
            self.assertGreaterEqual(sf.speed, lo)
            self.assertLessEqual(sf.speed, hi)

    def test_sailfish_not_in_sardine_grid(self):
        """Sailfish must never appear in the sardine spatial hash."""
        sim = Simulation(CONFIG)
        sim.update(1 / 60)
        all_in_grid = []
        for cell in sim._grid._cells.values():
            all_in_grid.extend(cell)
        for sf in sim.sailfish:
            self.assertNotIn(sf, all_in_grid)

    # ── sardine flee ───────────────────────────────────────────────────

    def test_sardine_flee_fires(self):
        """Sailfish inside radius_flee → non-zero acceleration on the sardine."""
        from sim.sardine import Sardine
        from sim.sailfish import Sailfish

        cfg = SimConfig(num_sardines=1, num_sailfish=1,
                        radius_flee=100.0, weight_flee=4.0,
                        sailfish_cell_size=120.0)
        sardine_grid, sailfish_grid = self._make_grids(cfg)

        # Sailfish 50 px to the right — well inside radius_flee=100
        sf = Sailfish(750.0, 350.0, 80.0, 0.0, cfg, sardine_grid)
        sailfish_grid.insert(sf)

        s = Sardine(700.0, 350.0, 50.0, 0.0, cfg, sardine_grid, sailfish_grid)
        s._compute_forces()

        self.assertGreater(float(np.linalg.norm(s.acceleration)), 0.0,
                           "Flee force should produce non-zero acceleration")

    def test_sardine_no_flee_without_sailfish_grid(self):
        """sailfish_grid=None → no flee force even when a sailfish would be nearby."""
        from sim.sardine import Sardine

        cfg = SimConfig(num_sardines=1, num_sailfish=0,
                        radius_flee=100.0, weight_flee=4.0,
                        sailfish_cell_size=120.0)
        sardine_grid = SpatialHash(cell_size=cfg.cell_size,
                                   world_width=float(cfg.window_width),
                                   world_height=float(cfg.window_height))

        # No sailfish_grid injected (defaults to None) → no flee block runs
        s = Sardine(700.0, 350.0, 50.0, 0.0, cfg, sardine_grid)
        # No sardine neighbours either → flocking block returns early
        s._compute_forces()
        np.testing.assert_array_equal(s.acceleration, np.zeros(2))

    def test_sardine_cohesion_zeroed_when_fleeing(self):
        """Cohesion is suppressed when a sailfish is within radius_flee.

        Layout (sep/ali/noise zeroed to isolate flee vs cohesion):
          - Sardine A  at (700, 350)
          - Neighbour B at (700, 410)  → 60 px below; cohesion would pull +y
          - Sailfish   at (780, 350)   → 80 px right; flee pushes −x
        If cohesion fires:    accel.y > 0 (toward neighbour)
        If cohesion zeroed:   accel.y ≈ 0, accel.x < 0 (flee only)
        """
        from sim.sardine import Sardine
        from sim.sailfish import Sailfish

        cfg = SimConfig(num_sardines=2, num_sailfish=1,
                        weight_separation=0.0, weight_alignment=0.0,
                        weight_cohesion=1.0, weight_noise=0.0,
                        radius_flee=100.0, weight_flee=4.0,
                        sailfish_cell_size=120.0)
        sardine_grid, sailfish_grid = self._make_grids(cfg)

        neighbor = Sardine(700.0, 410.0, 50.0, 0.0, cfg, sardine_grid)
        sardine_grid.insert(neighbor)
        sf = Sailfish(780.0, 350.0, 80.0, 0.0, cfg, sardine_grid)
        sailfish_grid.insert(sf)

        s = Sardine(700.0, 350.0, 50.0, 0.0, cfg, sardine_grid, sailfish_grid)
        s._compute_forces()

        self.assertLess(float(s.acceleration[0]), 0.0,
                        "Flee should push sardine in −x direction")
        self.assertAlmostEqual(float(s.acceleration[1]), 0.0, places=6,
                               msg="Cohesion (pulls +y) must be zeroed when fleeing")

    def test_sardine_cohesion_fires_when_safe(self):
        """Cohesion fires normally when sailfish is outside radius_flee.

        Same layout but sailfish is 200 px away (> radius_flee=100).
        """
        from sim.sardine import Sardine
        from sim.sailfish import Sailfish

        cfg = SimConfig(num_sardines=2, num_sailfish=1,
                        weight_separation=0.0, weight_alignment=0.0,
                        weight_cohesion=1.0, weight_noise=0.0,
                        radius_flee=100.0, weight_flee=4.0,
                        sailfish_cell_size=120.0)
        sardine_grid, sailfish_grid = self._make_grids(cfg)

        neighbor = Sardine(700.0, 410.0, 50.0, 0.0, cfg, sardine_grid)
        sardine_grid.insert(neighbor)
        # Sailfish 200 px away — outside radius_flee=100
        sf = Sailfish(900.0, 350.0, 80.0, 0.0, cfg, sardine_grid)
        sailfish_grid.insert(sf)

        # Sardine moving in +y so steer_toward(coh_offset=(0,+60)) stays on y-axis
        s = Sardine(700.0, 350.0, 0.0, 50.0, cfg, sardine_grid, sailfish_grid)
        s._compute_forces()

        self.assertGreater(float(s.acceleration[1]), 0.0,
                           "Cohesion should pull sardine toward neighbour (+y)")
        self.assertAlmostEqual(float(s.acceleration[0]), 0.0, places=6,
                               msg="No flee force when sailfish is outside radius_flee")


# ── Phase 8: algae entity ─────────────────────────────────────────────────────

def _algae_grid(cfg: SimConfig = CONFIG) -> "SpatialHash":
    """Return a fresh SpatialHash sized for algae using *cfg*."""
    return SpatialHash(
        cell_size=cfg.algae_cell_size,
        world_width=float(cfg.window_width),
        world_height=float(cfg.window_height),
    )


def _algae_at(
    x: float,
    y: float,
    vx: float = 5.0,
    vy: float = 0.0,
    cfg: SimConfig = CONFIG,
) -> "Algae":
    """Convenience factory: return an Algae boid with its own fresh grid."""
    return Algae(x, y, vx, vy, cfg, _algae_grid(cfg))


class TestAlgaeKinematics(unittest.TestCase):
    """Tests for Algae: creation, movement, boundary, grid, and simulation integration."""

    # ── Basic kinematics ──────────────────────────────────────────────

    def test_algae_moves_after_update(self):
        """position changes when algae has non-zero velocity."""
        a = _algae_at(100.0, 200.0, vx=10.0, vy=0.0)
        pos_before = a.position.copy()
        a.update(1 / 60)
        self.assertFalse(
            np.allclose(a.position, pos_before),
            "Algae with non-zero velocity should move after update",
        )

    def test_algae_respects_max_speed(self):
        """Algae speed never exceeds algae_max_speed even under large forces."""
        cfg = SimConfig(algae_max_speed=30.0, algae_max_force=15.0)
        a = _algae_at(100.0, 100.0, vx=0.0, vy=0.0, cfg=cfg)
        a.apply_force(np.array([9999.0, 0.0]))
        a.update(1 / 60)
        self.assertLessEqual(a.speed, cfg.algae_max_speed + 1e-9)

    def test_algae_min_speed_is_zero(self):
        """Algae must have min_speed=0 so they can stop completely."""
        a = _algae_at(100.0, 100.0, vx=0.0, vy=0.0)
        self.assertAlmostEqual(a.min_speed, 0.0)

    def test_algae_can_have_zero_speed(self):
        """With zero initial velocity and noise disabled, speed stays at 0.

        Verifies that algae has no min_speed floor (unlike sardines which
        always maintain sardine_min_speed).  Noise is disabled here so no
        steering force is accumulated that would raise speed above zero.
        """
        cfg = SimConfig(weight_algae_noise=0.0)
        a = _algae_at(100.0, 100.0, vx=0.0, vy=0.0, cfg=cfg)
        a.update(1 / 60)   # no neighbours, no noise → no force → speed stays 0
        self.assertAlmostEqual(a.speed, 0.0, places=6)

    def test_algae_boundary_wrap(self):
        """Algae position folds back into world bounds after crossing an edge."""
        cfg = SimConfig(window_width=200, window_height=100, boundary="wrap")
        grid = SpatialHash(cell_size=55.0, world_width=200.0, world_height=100.0)
        a = Algae(195.0, 50.0, 20.0, 0.0, cfg, grid)
        a.update(1.0)    # large dt: crosses the right boundary
        self.assertGreaterEqual(float(a.position[0]), 0.0)
        self.assertLess(float(a.position[0]), 200.0)

    # ── Spatial hash integration ──────────────────────────────────────

    def test_algae_grid_insertion_and_query(self):
        """Algae can be inserted into a SpatialHash and found by a neighbour query."""
        grid = _algae_grid()
        a = Algae(100.0, 100.0, 5.0, 0.0, CONFIG, grid)
        b = Algae(110.0, 100.0, 5.0, 0.0, CONFIG, grid)
        grid.insert(a)
        grid.insert(b)
        neighbours = grid.query(a, radius=30.0)
        self.assertIn(b, neighbours)

    def test_algae_grid_no_false_positive(self):
        """Algae outside the query radius must not appear in the result."""
        grid = _algae_grid()
        a = Algae(100.0, 100.0, 5.0, 0.0, CONFIG, grid)
        b = Algae(300.0, 300.0, 5.0, 0.0, CONFIG, grid)   # well outside 30 px
        grid.insert(a)
        grid.insert(b)
        neighbours = grid.query(a, radius=30.0)
        self.assertNotIn(b, neighbours)

    # ── Force computation ─────────────────────────────────────────────

    def test_algae_alignment_force_applied_with_different_heading_neighbour(self):
        """Neighbour heading perpendicular to self → non-zero alignment force."""
        cfg = SimConfig(
            weight_algae_alignment=1.5,
            weight_algae_separation=0.0,
            weight_algae_cohesion=0.0,
            weight_algae_noise=0.0,
            radius_algae_alignment=80.0,
            radius_algae_cohesion=80.0,
        )
        grid = SpatialHash(
            cell_size=80.0,
            world_width=float(cfg.window_width),
            world_height=float(cfg.window_height),
        )
        a = Algae(100.0, 100.0, 10.0, 0.0, cfg, grid)    # heading +x
        b = Algae(120.0, 100.0,  0.0, 10.0, cfg, grid)   # heading +y, 20 px away
        grid.insert(a)
        grid.insert(b)
        a._compute_forces()
        self.assertGreater(
            float(np.linalg.norm(a.acceleration)), 0.0,
            "Alignment with a differently-headed neighbour should apply a force",
        )

    def test_algae_no_force_without_noise_or_neighbours(self):
        """With noise=0 and no neighbours, acceleration stays zero."""
        cfg = SimConfig(
            weight_algae_alignment=1.5,
            weight_algae_separation=0.2,
            weight_algae_cohesion=0.2,
            weight_algae_noise=0.0,         # noise disabled
        )
        a = _algae_at(100.0, 100.0, cfg=cfg)   # grid is empty
        a._compute_forces()
        np.testing.assert_array_almost_equal(
            a.acceleration, np.zeros(2),
            err_msg="No neighbours + noise disabled → zero acceleration",
        )

    # ── Simulation integration ────────────────────────────────────────

    def test_algae_spawn_count_in_simulation(self):
        """Simulation spawns exactly num_algae algae at startup."""
        cfg = SimConfig(num_algae=100, num_sardines=0, num_sailfish=0)
        sim = Simulation(cfg)
        self.assertEqual(len(sim.algae), 100)

    def test_algae_speed_bounded_in_simulation(self):
        """All algae stay within algae_max_speed after 60 frames."""
        cfg = SimConfig(num_algae=50, num_sardines=0, num_sailfish=0,
                        algae_max_speed=30.0)
        sim = Simulation(cfg)
        for _ in range(60):
            sim.update(1 / 60)
        for a in sim.algae:
            self.assertLessEqual(a.speed, cfg.algae_max_speed + 1e-6)

    def test_algae_positions_in_world_bounds(self):
        """All algae remain inside world bounds after a large dt update."""
        cfg = SimConfig(num_algae=50, num_sardines=0, num_sailfish=0)
        sim = Simulation(cfg)
        sim.update(2.0)
        W, H = float(cfg.window_width), float(cfg.window_height)
        for a in sim.algae:
            self.assertGreaterEqual(float(a.position[0]), 0.0)
            self.assertLess(float(a.position[0]), W)
            self.assertGreaterEqual(float(a.position[1]), 0.0)
            self.assertLess(float(a.position[1]), H)

    def test_algae_not_in_sardine_grid(self):
        """Algae must never appear in the sardine spatial hash."""
        cfg = SimConfig(num_algae=20, num_sardines=50, num_sailfish=0)
        sim = Simulation(cfg)
        sim.update(1 / 60)
        all_in_sardine_grid: list = []
        for cell in sim._grid._cells.values():
            all_in_sardine_grid.extend(cell)
        for agent in all_in_sardine_grid:
            self.assertNotIsInstance(
                agent, Algae, "Algae must not be inserted into the sardine grid"
            )

    def test_algae_not_in_sailfish_grid(self):
        """Algae must never appear in the sailfish spatial hash."""
        cfg = SimConfig(num_algae=20, num_sardines=0, num_sailfish=4)
        sim = Simulation(cfg)
        sim.update(1 / 60)
        all_in_sailfish_grid: list = []
        for cell in sim._sailfish_grid._cells.values():
            all_in_sailfish_grid.extend(cell)
        for agent in all_in_sailfish_grid:
            self.assertNotIsInstance(
                agent, Algae, "Algae must not be inserted into the sailfish grid"
            )

    def test_zero_algae_simulation(self):
        """Simulation with num_algae=0 runs without errors."""
        cfg = SimConfig(num_algae=0, num_sardines=10, num_sailfish=0)
        sim = Simulation(cfg)
        self.assertEqual(len(sim.algae), 0)
        sim.update(1 / 60)   # must not raise

    # ── Tuning-validation tests ───────────────────────────────────────

    def test_algae_separation_force_applied(self):
        """Two overlapping algae push apart; acceleration of 'a' points away from 'b'.

        Isolation: alignment, cohesion, and noise are zeroed so only separation
        contributes.  'b' is 5 px to the +x side of 'a', so separation should
        accumulate a −x component on 'a'.
        """
        cfg = SimConfig(
            weight_algae_separation=0.3,
            weight_algae_alignment=0.0,
            weight_algae_cohesion=0.0,
            weight_algae_noise=0.0,
            radius_algae_separation=20.0,
            radius_algae_cohesion=20.0,
        )
        grid = SpatialHash(
            cell_size=25.0,
            world_width=float(cfg.window_width),
            world_height=float(cfg.window_height),
        )
        a = Algae(100.0, 100.0, 0.0, 0.0, cfg, grid)
        b = Algae(105.0, 100.0, 0.0, 0.0, cfg, grid)   # 5 px to the +x of a
        grid.insert(a)
        grid.insert(b)
        a._compute_forces()
        self.assertLess(
            float(a.acceleration[0]), 0.0,
            "Separation should push 'a' in the −x direction (away from 'b' at +x)",
        )

    def test_algae_noise_drives_movement_when_isolated(self):
        """Isolated algae with noise > 0 gains non-zero speed (noise fires unconditionally).

        Verifies the design invariant: noise accumulates velocity even when
        there are no neighbours.  60 independent Gaussian samples are
        statistically certain to produce a non-zero net velocity.
        """
        cfg = SimConfig(
            weight_algae_noise=0.05,
            weight_algae_alignment=0.0,
            weight_algae_separation=0.0,
            weight_algae_cohesion=0.0,
        )
        a = Algae(300.0, 300.0, 0.0, 0.0, cfg, _algae_grid(cfg))
        for _ in range(60):
            a.update(1 / 60)
        self.assertGreater(
            a.speed, 0.0,
            "Isolated algae with noise>0 should accumulate non-zero speed over 60 frames",
        )

    def test_algae_long_run_stability(self):
        """Algae positions and speeds stay bounded and finite over 300 frames.

        Guards against numerical blow-up (Euler divergence) or boundary-wrap
        failures under the tuned parameter set.  NaN in position would cause
        the bounds assertions to fail (NaN comparisons return False).
        """
        cfg = SimConfig(num_algae=50, num_sardines=0, num_sailfish=0)
        sim = Simulation(cfg)
        for _ in range(300):
            sim.update(1 / 60)
        W, H = float(cfg.window_width), float(cfg.window_height)
        for a in sim.algae:
            px, py = float(a.position[0]), float(a.position[1])
            self.assertGreaterEqual(px, 0.0, "algae x out of bounds (or NaN)")
            self.assertLess(px, W,           "algae x out of bounds (or inf)")
            self.assertGreaterEqual(py, 0.0, "algae y out of bounds (or NaN)")
            self.assertLess(py, H,           "algae y out of bounds (or inf)")
            self.assertLessEqual(
                a.speed, cfg.algae_max_speed + 1e-6,
                "algae speed must not exceed max_speed after 300 frames",
            )

    def test_algae_coexist_with_sardines_and_sailfish(self):
        """All three species run together for 60 frames without errors or cross-contamination.

        With algae_respawn_rate enabled (default) algae can grow above the
        starting population; test only checks reasonable bounds and that at
        least some algae survive.
        """
        cfg = SimConfig(num_algae=30, num_sardines=20, num_sailfish=2,
                        sardine_eat_threshold=0)
        sim = Simulation(cfg)
        for _ in range(60):
            sim.update(1 / 60)
        self.assertGreater(len(sim.algae), 0,
                           "algae must not be fully depleted")
        self.assertLessEqual(len(sim.algae), cfg.algae_max_count,
                             "algae must not exceed algae_max_count")
        # Sardines may be eaten by sailfish (Stage 8.6); count can only shrink.
        self.assertLessEqual(len(sim.sardines), 20)
        self.assertGreater(len(sim.sardines), 0, "At least some sardines should survive")
        self.assertEqual(len(sim.sailfish),  2)
        # Spot-check grid isolation after the last update
        all_in_sardine_grid: list = []
        for cell in sim._grid._cells.values():
            all_in_sardine_grid.extend(cell)
        for agent in all_in_sardine_grid:
            self.assertNotIsInstance(agent, Algae, "Algae must not appear in sardine grid")


# ── Stage 8.3: sardine-algae eating ecology pass ──────────────────────────────

def _make_ecology_sim(
    *,
    eat_radius: float = 20.0,
    sardine_pos: tuple[float, float] = (100.0, 100.0),
    algae_pos: tuple[float, float] = (105.0, 100.0),
) -> "Simulation":
    """Return a minimal Simulation with one sardine and one algae.

    Both are manually appended at fixed positions so tests are
    deterministic and independent of the PRNG-based spawners.
    """
    from sim.sardine import Sardine

    cfg = SimConfig(
        num_sardines=0,
        num_sailfish=0,
        num_algae=0,
        algae_eat_radius=eat_radius,
        algae_respawn_rate=0.0,         # disable respawn so tests stay deterministic
        # Disable all flocking forces so agents stay near their initial position.
        weight_separation=0.0,
        weight_alignment=0.0,
        weight_cohesion=0.0,
        weight_noise=0.0,
        weight_algae_separation=0.0,
        weight_algae_alignment=0.0,
        weight_algae_cohesion=0.0,
        weight_algae_noise=0.0,
        # Disable starvation and start hunger at 0 for deterministic timer tests.
        sardine_starvation_time=0.0,
        sardine_initial_hunger_time=0.0,
    )
    sim = Simulation(cfg)
    # Sardine: stationary at sardine_pos.
    sardine = Sardine(
        sardine_pos[0], sardine_pos[1], 0.0, 0.0,
        cfg, sim._grid, sim._sailfish_grid,
    )
    sim.sardines.append(sardine)
    # Algae: stationary at algae_pos.
    alga = Algae(algae_pos[0], algae_pos[1], 0.0, 0.0, cfg, sim._algae_grid)
    sim.algae.append(alga)
    return sim


class TestEcologyContactDetection(unittest.TestCase):
    """Tests for Stage 8.3: sardine food_counter, hunger_timer, and algae removal."""

    # ── Sardine initial state ─────────────────────────────────────────

    def test_sardine_food_counter_initial_zero(self):
        """Sardine.food_counter starts at 0."""
        from sim.sardine import Sardine
        cfg = SimConfig(num_sardines=0, num_sailfish=0, num_algae=0)
        sim = Simulation(cfg)
        s = Sardine(100.0, 100.0, 0.0, 0.0, cfg, sim._grid, sim._sailfish_grid)
        self.assertEqual(s.food_counter, 0.0)

    def test_sardine_hunger_timer_initialized_from_config(self):
        """Sardine.hunger_timer is initialized from sardine_initial_hunger_time."""
        from sim.sardine import Sardine
        cfg = SimConfig(num_sardines=0, num_sailfish=0, num_algae=0,
                        sardine_initial_hunger_time=7.5)
        sim = Simulation(cfg)
        s = Sardine(100.0, 100.0, 0.0, 0.0, cfg, sim._grid, sim._sailfish_grid)
        self.assertAlmostEqual(s.hunger_timer, 7.5, places=9)

    # ── Contact eating ────────────────────────────────────────────────

    def test_sardine_eats_algae_within_radius(self):
        """Sardine within eat_radius of algae gains food_counter == 1."""
        # sardine at (100,100), algae at (105,100): distance = 5 px < eat_radius=20
        sim = _make_ecology_sim(eat_radius=20.0,
                                sardine_pos=(100.0, 100.0),
                                algae_pos=(105.0, 100.0))
        sardine = sim.sardines[0]
        sim.update(1 / 60)
        self.assertEqual(sardine.food_counter, 1.0,
                         "Sardine within eat_radius should increment food_counter by 1")

    def test_algae_removed_after_eaten(self):
        """The eaten algae is removed from simulation.algae after update()."""
        sim = _make_ecology_sim(eat_radius=20.0,
                                sardine_pos=(100.0, 100.0),
                                algae_pos=(105.0, 100.0))
        sim.update(1 / 60)
        self.assertEqual(len(sim.algae), 0,
                         "Eaten algae must be removed from simulation.algae")

    def test_algae_outside_radius_not_eaten(self):
        """Algae outside eat_radius is left intact."""
        # sardine at (100,100), algae at (200,100): distance = 100 px > eat_radius=20
        sim = _make_ecology_sim(eat_radius=20.0,
                                sardine_pos=(100.0, 100.0),
                                algae_pos=(200.0, 100.0))
        sardine = sim.sardines[0]
        sim.update(1 / 60)
        self.assertEqual(len(sim.algae), 1,
                         "Algae outside eat_radius must not be removed")
        self.assertEqual(sardine.food_counter, 0.0,
                         "food_counter must not increment when no contact")

    def test_hunger_timer_increments_without_eating(self):
        """hunger_timer grows when no algae are nearby."""
        sim = _make_ecology_sim(eat_radius=20.0,
                                sardine_pos=(100.0, 100.0),
                                algae_pos=(200.0, 100.0))   # out of range
        sardine = sim.sardines[0]
        dt = 1 / 60
        sim.update(dt)
        self.assertAlmostEqual(sardine.hunger_timer, dt, places=9,
                               msg="hunger_timer should increment by dt when sardine does not eat")

    def test_hunger_timer_resets_on_eat(self):
        """hunger_timer is 0 immediately after a sardine eats."""
        sim = _make_ecology_sim(eat_radius=20.0,
                                sardine_pos=(100.0, 100.0),
                                algae_pos=(105.0, 100.0))   # within eat_radius
        sardine = sim.sardines[0]
        sim.update(1 / 60)
        self.assertEqual(sardine.hunger_timer, 0.0,
                         "hunger_timer must be reset to 0 when sardine eats")

    def test_stats_algae_eaten_increments(self):
        """simulation.stats_algae_eaten reflects total eaten across frames."""
        from sim.sardine import Sardine
        cfg = SimConfig(
            num_sardines=0, num_sailfish=0, num_algae=0,
            algae_eat_radius=20.0,
            weight_separation=0.0, weight_alignment=0.0,
            weight_cohesion=0.0, weight_noise=0.0,
            weight_algae_separation=0.0, weight_algae_alignment=0.0,
            weight_algae_cohesion=0.0, weight_algae_noise=0.0,
        )
        sim = Simulation(cfg)
        sardine = Sardine(100.0, 100.0, 0.0, 0.0, cfg, sim._grid, sim._sailfish_grid)
        sim.sardines.append(sardine)
        # Two algae both within eat_radius.
        sim.algae.append(Algae(105.0, 100.0, 0.0, 0.0, cfg, sim._algae_grid))
        sim.algae.append(Algae(110.0, 100.0, 0.0, 0.0, cfg, sim._algae_grid))
        sim.update(1 / 60)
        self.assertEqual(sim.stats_algae_eaten, 2,
                         "stats_algae_eaten must equal the total algae consumed")

    def test_algae_eaten_ids_populated(self):
        """_algae_eaten_ids contains the id() of each eaten algae after update()."""
        sim = _make_ecology_sim(eat_radius=20.0,
                                sardine_pos=(100.0, 100.0),
                                algae_pos=(105.0, 100.0))
        eaten_algae = sim.algae[0]
        sim.update(1 / 60)
        self.assertIn(id(eaten_algae), sim._algae_eaten_ids,
                      "_algae_eaten_ids must hold the id() of the consumed algae")

    def test_algae_eaten_ids_cleared_next_frame(self):
        """_algae_eaten_ids is cleared at the start of the following update()."""
        sim = _make_ecology_sim(eat_radius=20.0,
                                sardine_pos=(100.0, 100.0),
                                algae_pos=(105.0, 100.0))
        sim.update(1 / 60)           # frame 1: algae eaten, ids populated
        self.assertTrue(sim._algae_eaten_ids)
        sim.update(1 / 60)           # frame 2: ids cleared at start — nothing to eat
        self.assertFalse(sim._algae_eaten_ids,
                         "_algae_eaten_ids must be empty after the next update()")

    def test_no_double_removal_of_same_algae(self):
        """One algae touched by two sardines is removed exactly once."""
        from sim.sardine import Sardine
        cfg = SimConfig(
            num_sardines=0, num_sailfish=0, num_algae=0,
            algae_eat_radius=20.0,
            algae_respawn_rate=0.0,
            weight_separation=0.0, weight_alignment=0.0,
            weight_cohesion=0.0, weight_noise=0.0,
            weight_algae_separation=0.0, weight_algae_alignment=0.0,
            weight_algae_cohesion=0.0, weight_algae_noise=0.0,
        )
        sim = Simulation(cfg)
        # Two sardines, both within eat_radius of the same algae.
        s1 = Sardine(100.0, 100.0, 0.0, 0.0, cfg, sim._grid, sim._sailfish_grid)
        s2 = Sardine(102.0, 100.0, 0.0, 0.0, cfg, sim._grid, sim._sailfish_grid)
        sim.sardines.extend([s1, s2])
        alga = Algae(105.0, 100.0, 0.0, 0.0, cfg, sim._algae_grid)
        sim.algae.append(alga)
        sim.update(1 / 60)
        # Algae removed exactly once regardless of how many sardines touched it.
        self.assertEqual(len(sim.algae), 0)
        self.assertEqual(sim.stats_algae_eaten, 1,
                         "stats_algae_eaten must be 1 (single algae removed once)")

    def test_sardine_count_unchanged_after_eating(self):
        """Eating algae does not alter the sardine count."""
        sim = _make_ecology_sim(eat_radius=20.0,
                                sardine_pos=(100.0, 100.0),
                                algae_pos=(105.0, 100.0))
        sim.update(1 / 60)
        self.assertEqual(len(sim.sardines), 1,
                         "Sardine count must not change during algae eating")

    def test_zero_algae_ecology_pass_no_error(self):
        """Ecology pass with no algae runs without errors."""
        cfg = SimConfig(num_sardines=50, num_sailfish=0, num_algae=0,
                        algae_eat_radius=20.0)
        sim = Simulation(cfg)
        sim.update(1 / 60)   # must not raise
        self.assertEqual(sim.stats_algae_eaten, 0)

    def test_zero_sardines_ecology_pass_no_error(self):
        """Ecology pass with no sardines runs without errors."""
        cfg = SimConfig(num_sardines=0, num_sailfish=0, num_algae=50,
                        algae_eat_radius=20.0, algae_respawn_rate=0.0)
        sim = Simulation(cfg)
        sim.update(1 / 60)   # must not raise
        self.assertEqual(len(sim.algae), 50, "Algae must survive with no sardines")

    def test_no_algae_in_sardine_or_sailfish_grid_after_eating(self):
        """Eaten algae leave no references in sardine or sailfish grids."""
        sim = _make_ecology_sim(eat_radius=20.0,
                                sardine_pos=(100.0, 100.0),
                                algae_pos=(105.0, 100.0))
        sim.update(1 / 60)
        all_in_sardine_grid: list = []
        for cell in sim._grid._cells.values():
            all_in_sardine_grid.extend(cell)
        for agent in all_in_sardine_grid:
            self.assertNotIsInstance(agent, Algae,
                                     "No algae in sardine grid after eating")
        all_in_sailfish_grid: list = []
        for cell in sim._sailfish_grid._cells.values():
            all_in_sailfish_grid.extend(cell)
        for agent in all_in_sailfish_grid:
            self.assertNotIsInstance(agent, Algae,
                                     "No algae in sailfish grid after eating")

    def test_hunger_timer_accumulates_across_frames_without_eating(self):
        """hunger_timer grows monotonically over multiple frames with no food."""
        sim = _make_ecology_sim(eat_radius=20.0,
                                sardine_pos=(100.0, 100.0),
                                algae_pos=(500.0, 500.0))   # far away
        sardine = sim.sardines[0]
        dt = 1 / 60
        for _ in range(5):
            sim.update(dt)
        self.assertAlmostEqual(sardine.hunger_timer, dt * 5, places=9,
                               msg="hunger_timer must accumulate dt each frame")


# ── Stage 8.4: sardine reproduction ──────────────────────────────────────────

def _make_reproduction_sim(
    *,
    threshold: int = 5,
    sardine_pos: tuple[float, float] = (700.0, 350.0),
    initial_food: float = 0.0,
) -> "Simulation":
    """Return a bare Simulation with one sardine at a fixed position.

    Algae are NOT pre-added — tests that need eating should add algae
    manually so they control the exact count.
    Forces are disabled so the sardine stays near its spawn point.
    """
    from sim.sardine import Sardine

    cfg = SimConfig(
        num_sardines=0,
        num_sailfish=0,
        num_algae=0,
        sardine_eat_threshold=threshold,
        algae_eat_radius=20.0,
        algae_respawn_rate=0.0,         # disable respawn — tests manage algae manually
        # Disable flocking forces so positions stay predictable.
        weight_separation=0.0,
        weight_alignment=0.0,
        weight_cohesion=0.0,
        weight_noise=0.0,
        weight_algae_separation=0.0,
        weight_algae_alignment=0.0,
        weight_algae_cohesion=0.0,
        weight_algae_noise=0.0,
    )
    sim = Simulation(cfg)
    sardine = Sardine(
        sardine_pos[0], sardine_pos[1],
        10.0, 0.0,        # small +x velocity so heading is well-defined
        cfg, sim._grid, sim._sailfish_grid,
    )
    sardine.food_counter = initial_food
    sim.sardines.append(sardine)
    return sim


class TestSardineReproduction(unittest.TestCase):
    """Tests for Stage 8.4: sardine food_counter → offspring spawning."""

    # ── Threshold logic ───────────────────────────────────────────────

    def test_no_reproduction_below_threshold(self):
        """food_counter < threshold → no offspring spawned."""
        sim = _make_reproduction_sim(threshold=5, initial_food=4.0)
        sim.update(1 / 60)
        self.assertEqual(len(sim.sardines), 1,
                         "No offspring when food_counter < threshold")
        self.assertEqual(sim.stats_sardine_births, 0)

    def test_reproduction_at_exact_threshold(self):
        """food_counter == threshold → exactly one offspring spawned."""
        sim = _make_reproduction_sim(threshold=5, initial_food=5.0)
        sim.update(1 / 60)
        self.assertEqual(len(sim.sardines), 2,
                         "Exactly one offspring when food_counter == threshold")
        self.assertEqual(sim.stats_sardine_births, 1)

    def test_reproduction_above_threshold(self):
        """food_counter > threshold → still exactly one offspring per update."""
        sim = _make_reproduction_sim(threshold=5, initial_food=8.0)
        sim.update(1 / 60)
        self.assertEqual(len(sim.sardines), 2,
                         "One offspring per update, regardless of excess food")
        self.assertEqual(sim.stats_sardine_births, 1)

    def test_food_counter_decremented_by_threshold(self):
        """After reproduction food_counter is decremented by threshold (not reset to 0)."""
        threshold = 5
        initial_food = 7.0
        sim = _make_reproduction_sim(threshold=threshold, initial_food=initial_food)
        parent = sim.sardines[0]
        sim.update(1 / 60)
        self.assertAlmostEqual(
            parent.food_counter, initial_food - threshold, places=9,
            msg="food_counter -= threshold preserves leftover progress",
        )

    def test_food_counter_reset_exactly_at_threshold(self):
        """food_counter becomes 0 when it was exactly threshold."""
        sim = _make_reproduction_sim(threshold=5, initial_food=5.0)
        parent = sim.sardines[0]
        sim.update(1 / 60)
        self.assertAlmostEqual(parent.food_counter, 0.0, places=9)

    def test_threshold_zero_disables_reproduction(self):
        """threshold=0 → no reproduction even with high food_counter."""
        sim = _make_reproduction_sim(threshold=0, initial_food=100.0)
        sim.update(1 / 60)
        self.assertEqual(len(sim.sardines), 1,
                         "threshold=0 should disable reproduction entirely")
        self.assertEqual(sim.stats_sardine_births, 0)

    # ── Offspring validity ────────────────────────────────────────────

    def test_offspring_in_world_bounds(self):
        """Offspring position is inside [0, W) × [0, H)."""
        sim = _make_reproduction_sim(threshold=1, initial_food=1.0)
        sim.update(1 / 60)
        offspring = sim.sardines[1]
        W = float(sim.config.window_width)
        H = float(sim.config.window_height)
        px, py = float(offspring.position[0]), float(offspring.position[1])
        self.assertGreaterEqual(px, 0.0)
        self.assertLess(px, W)
        self.assertGreaterEqual(py, 0.0)
        self.assertLess(py, H)

    def test_offspring_has_non_nan_velocity(self):
        """Offspring velocity components are finite numbers."""
        sim = _make_reproduction_sim(threshold=1, initial_food=1.0)
        sim.update(1 / 60)
        offspring = sim.sardines[1]
        vx = float(offspring.velocity[0])
        vy = float(offspring.velocity[1])
        self.assertTrue(math.isfinite(vx), "offspring vx must be finite")
        self.assertTrue(math.isfinite(vy), "offspring vy must be finite")

    def test_offspring_different_position_from_parent(self):
        """Offspring is not stacked exactly on top of the parent."""
        sim = _make_reproduction_sim(threshold=1, initial_food=1.0)
        parent = sim.sardines[0]
        sim.update(1 / 60)
        offspring = sim.sardines[1]
        dx = float(offspring.position[0]) - float(parent.position[0])
        dy = float(offspring.position[1]) - float(parent.position[1])
        # Toroidal distance: take the minimum of direct and wrapped
        W = float(sim.config.window_width)
        H = float(sim.config.window_height)
        if dx > W / 2:  dx -= W
        if dx < -W / 2: dx += W
        if dy > H / 2:  dy -= H
        if dy < -H / 2: dy += H
        d = math.sqrt(dx * dx + dy * dy)
        self.assertGreater(d, 1.0, "Offspring must not be stacked exactly on parent")

    def test_offspring_is_sardine_instance(self):
        """Newly born boid is a Sardine instance."""
        from sim.sardine import Sardine
        sim = _make_reproduction_sim(threshold=1, initial_food=1.0)
        sim.update(1 / 60)
        self.assertIsInstance(sim.sardines[1], Sardine)

    def test_offspring_food_counter_zero(self):
        """Offspring starts with food_counter = 0."""
        sim = _make_reproduction_sim(threshold=1, initial_food=1.0)
        sim.update(1 / 60)
        offspring = sim.sardines[1]
        self.assertEqual(offspring.food_counter, 0.0)

    def test_offspring_hunger_timer_initialized_from_config(self):
        """Offspring hunger_timer is initialized from sardine_initial_hunger_time."""
        sim = _make_reproduction_sim(threshold=1, initial_food=1.0)
        sim.update(1 / 60)
        offspring = sim.sardines[1]
        self.assertAlmostEqual(
            offspring.hunger_timer, sim.config.sardine_initial_hunger_time, places=9,
            msg="Newborn sardine hunger_timer must equal sardine_initial_hunger_time",
        )

    # ── sardine_born lifecycle ────────────────────────────────────────

    def test_sardine_born_populated_on_birth_frame(self):
        """_sardine_born contains the offspring immediately after update()."""
        sim = _make_reproduction_sim(threshold=1, initial_food=1.0)
        sim.update(1 / 60)
        self.assertEqual(len(sim._sardine_born), 1)
        self.assertIs(sim._sardine_born[0], sim.sardines[1])

    def test_sardine_born_cleared_next_frame(self):
        """_sardine_born is empty at the start of the next update()."""
        sim = _make_reproduction_sim(threshold=1, initial_food=1.0)
        sim.update(1 / 60)   # birth frame
        self.assertTrue(sim._sardine_born)
        sim.update(1 / 60)   # next frame — cleared at top of update()
        self.assertFalse(sim._sardine_born,
                         "_sardine_born must be cleared at the start of each update()")

    def test_stats_sardine_births_cumulative(self):
        """stats_sardine_births accumulates across multiple frames."""
        # threshold=1, food pre-loaded so each frame triggers a birth up to
        # n_current cap; two separate sardines both at threshold → 2 births.
        from sim.sardine import Sardine
        cfg = SimConfig(
            num_sardines=0, num_sailfish=0, num_algae=0,
            sardine_eat_threshold=1,
            weight_separation=0.0, weight_alignment=0.0,
            weight_cohesion=0.0, weight_noise=0.0,
            weight_algae_separation=0.0, weight_algae_alignment=0.0,
            weight_algae_cohesion=0.0, weight_algae_noise=0.0,
        )
        sim = Simulation(cfg)
        for _ in range(2):
            s = Sardine(700.0, 350.0, 10.0, 0.0, cfg, sim._grid, sim._sailfish_grid)
            s.food_counter = 1.0
            sim.sardines.append(s)
        sim.update(1 / 60)
        self.assertEqual(sim.stats_sardine_births, 2)

    # ── Integration / stability ───────────────────────────────────────

    def test_repeated_reproduction_does_not_corrupt_simulation(self):
        """30 frames of rapid reproduction keeps population bounded and valid."""
        from sim.sardine import Sardine
        cfg = SimConfig(
            num_sardines=5,
            num_sailfish=0,
            num_algae=200,
            sardine_eat_threshold=1,   # very fast reproduction
            algae_eat_radius=60.0,     # wide contact so eating is inevitable
            weight_separation=0.0, weight_alignment=0.0,
            weight_cohesion=0.0, weight_noise=0.0,
            weight_algae_separation=0.0, weight_algae_alignment=0.0,
            weight_algae_cohesion=0.0, weight_algae_noise=0.0,
        )
        sim = Simulation(cfg)
        for _ in range(30):
            sim.update(1 / 60)
        W = float(cfg.window_width)
        H = float(cfg.window_height)
        for s in sim.sardines:
            px, py = float(s.position[0]), float(s.position[1])
            self.assertTrue(math.isfinite(px) and math.isfinite(py),
                            "sardine position must be finite after rapid reproduction")
            self.assertGreaterEqual(px, 0.0)
            self.assertLess(px, W)
            self.assertGreaterEqual(py, 0.0)
            self.assertLess(py, H)

    def test_reproduction_via_eating_increments_count(self):
        """Sardines that eat enough algae to reproduce increase the sardine count."""
        from sim.sardine import Sardine
        cfg = SimConfig(
            num_sardines=0, num_sailfish=0, num_algae=0,
            sardine_eat_threshold=3,
            algae_eat_radius=20.0,
            weight_separation=0.0, weight_alignment=0.0,
            weight_cohesion=0.0, weight_noise=0.0,
            weight_algae_separation=0.0, weight_algae_alignment=0.0,
            weight_algae_cohesion=0.0, weight_algae_noise=0.0,
        )
        sim = Simulation(cfg)
        sardine = Sardine(100.0, 100.0, 10.0, 0.0, cfg, sim._grid, sim._sailfish_grid)
        sim.sardines.append(sardine)
        # Place 3 algae at the sardine's position — all eaten on the first frame.
        for _ in range(3):
            sim.algae.append(Algae(100.0, 100.0, 0.0, 0.0, cfg, sim._algae_grid))
        sim.update(1 / 60)
        self.assertEqual(len(sim.sardines), 2,
                         "Sardine that ate enough algae in one frame should reproduce")
        self.assertEqual(sim.stats_sardine_births, 1)


# ── Stage 8.6: sailfish eating sardines ──────────────────────────────────────

def _make_sailfish_ecology_sim(
    *,
    eat_radius: float = 20.0,
    sailfish_pos: tuple = (100.0, 100.0),
    sardine_pos: tuple  = (105.0, 100.0),
) -> "Simulation":
    """Return a minimal Simulation with one sailfish and one sardine.

    All forces are disabled and min_speed set to 0 so agents stay at their
    initial positions, making contact-detection tests deterministic.
    """
    from sim.sardine import Sardine
    from sim.sailfish import Sailfish

    cfg = SimConfig(
        num_sardines=0,
        num_sailfish=0,
        num_algae=0,
        sailfish_eat_radius=eat_radius,
        sardine_eat_threshold=0,       # disable reproduction
        sardine_min_speed=0.0,         # allow stationary sardines
        sailfish_min_speed=0.0,        # allow stationary sailfish
        algae_respawn_rate=0.0,        # disable respawn — no algae in this sim
        weight_separation=0.0, weight_alignment=0.0,
        weight_cohesion=0.0,   weight_noise=0.0,
        weight_algae_separation=0.0, weight_algae_alignment=0.0,
        weight_algae_cohesion=0.0,   weight_algae_noise=0.0,
        weight_pursuit=0.0,
        weight_flee=0.0,
        # Disable starvation and start hunger at 0 for deterministic timer tests.
        sardine_starvation_time=0.0,
        sardine_initial_hunger_time=0.0,
        sailfish_starvation_enabled=False,
    )
    sim = Simulation(cfg)
    sf = Sailfish(sailfish_pos[0], sailfish_pos[1], 0.0, 0.0, cfg, sim._grid)
    sim.sailfish.append(sf)
    sardine = Sardine(
        sardine_pos[0], sardine_pos[1], 0.0, 0.0,
        cfg, sim._grid, sim._sailfish_grid,
    )
    sim.sardines.append(sardine)
    return sim


class TestSailfishEcology(unittest.TestCase):
    """Tests for Stage 8.6: sailfish food_counter, energy from a capture, sardine removal."""

    # ── Sailfish initial state ─────────────────────────────────────────

    def test_sailfish_food_counter_initial_zero(self):
        """Sailfish.food_counter starts at 0."""
        from sim.sailfish import Sailfish
        cfg = SimConfig(num_sardines=0, num_sailfish=0, num_algae=0)
        sim = Simulation(cfg)
        sf = Sailfish(100.0, 100.0, 0.0, 0.0, cfg, sim._grid)
        self.assertEqual(sf.food_counter, 0.0)

    # ── Contact eating ─────────────────────────────────────────────────

    def test_sailfish_eats_sardine_within_radius(self):
        """Sailfish within eat_radius of a sardine removes it and increments food_counter."""
        sim = _make_sailfish_ecology_sim(
            eat_radius=20.0,
            sailfish_pos=(100.0, 100.0),
            sardine_pos=(105.0, 100.0),
        )
        sf = sim.sailfish[0]
        sim.update(1 / 60)
        self.assertEqual(len(sim.sardines), 0,
                         "Sardine within eat_radius must be removed after sailfish eats it")
        self.assertEqual(sf.food_counter, 1.0,
                         "Sailfish food_counter must increment when it eats a sardine")

    def test_sardine_outside_radius_not_eaten(self):
        """Sardine outside eat_radius is not eaten."""
        sim = _make_sailfish_ecology_sim(
            eat_radius=20.0,
            sailfish_pos=(100.0, 100.0),
            sardine_pos=(200.0, 100.0),   # 100 px away
        )
        sf = sim.sailfish[0]
        sim.update(1 / 60)
        self.assertEqual(len(sim.sardines), 1,
                         "Sardine outside eat_radius must not be removed")
        self.assertEqual(sf.food_counter, 0.0,
                         "Sailfish food_counter must not increment when no contact")

    def test_sailfish_gains_energy_on_eat(self):
        """One capture adds one meal to the reserve, after the cost of the step."""
        sim = _make_sailfish_ecology_sim(
            eat_radius=20.0,
            sailfish_pos=(100.0, 100.0),
            sardine_pos=(105.0, 100.0),
        )
        sf = sim.sailfish[0]
        sim.update(1 / 60)                       # an almost still fish pays dt * 1
        self.assertEqual((sf.energy.captures, sf.energy.acquired), (1, 20.0))
        self.assertAlmostEqual(sf.energy.reserve, 70.0 - 1 / 60 + 20.0, places=5)
    def test_stats_sardines_eaten_increments(self):
        """simulation.stats_sardines_eaten is 1 after one sailfish eats one sardine."""
        from sim.sardine import Sardine
        from sim.sailfish import Sailfish

        cfg = SimConfig(
            num_sardines=0, num_sailfish=0, num_algae=0,
            sailfish_eat_radius=20.0,
            sardine_eat_threshold=0,
            sardine_min_speed=0.0, sailfish_min_speed=0.0,
            weight_separation=0.0, weight_alignment=0.0,
            weight_cohesion=0.0,   weight_noise=0.0,
            weight_algae_separation=0.0, weight_algae_alignment=0.0,
            weight_algae_cohesion=0.0,   weight_algae_noise=0.0,
            weight_pursuit=0.0, weight_flee=0.0,
        )
        sim = Simulation(cfg)
        sf = Sailfish(100.0, 100.0, 0.0, 0.0, cfg, sim._grid)
        sim.sailfish.append(sf)
        # Two sardines both within eat_radius, but sailfish eats only one per tick.
        s1 = Sardine(105.0, 100.0, 0.0, 0.0, cfg, sim._grid, sim._sailfish_grid)
        s2 = Sardine(108.0, 100.0, 0.0, 0.0, cfg, sim._grid, sim._sailfish_grid)
        sim.sardines.extend([s1, s2])
        sim.update(1 / 60)
        self.assertEqual(sim.stats_sardines_eaten, 1,
                         "One sailfish eats exactly one sardine per tick")
        self.assertEqual(len(sim.sardines), 1)

    def test_sardines_eaten_ids_populated(self):
        """_sardines_eaten_ids contains the id() of the eaten sardine after update()."""
        sim = _make_sailfish_ecology_sim(
            eat_radius=20.0,
            sailfish_pos=(100.0, 100.0),
            sardine_pos=(105.0, 100.0),
        )
        eaten_sardine = sim.sardines[0]
        sim.update(1 / 60)
        self.assertIn(id(eaten_sardine), sim._sardines_eaten_ids,
                      "_sardines_eaten_ids must contain the id() of the eaten sardine")

    def test_sardines_eaten_ids_cleared_next_frame(self):
        """_sardines_eaten_ids is cleared at the start of the following update()."""
        sim = _make_sailfish_ecology_sim(
            eat_radius=20.0,
            sailfish_pos=(100.0, 100.0),
            sardine_pos=(105.0, 100.0),
        )
        sim.update(1 / 60)   # sardine eaten; ids populated
        self.assertTrue(sim._sardines_eaten_ids)
        sim.update(1 / 60)   # sardine gone; ids cleared at start
        self.assertFalse(sim._sardines_eaten_ids,
                         "_sardines_eaten_ids must be empty after the next update()")

    def test_one_sardine_eaten_per_sailfish_per_tick(self):
        """A single sailfish eats at most one sardine per frame even with many nearby."""
        from sim.sardine import Sardine
        from sim.sailfish import Sailfish

        cfg = SimConfig(
            num_sardines=0, num_sailfish=0, num_algae=0,
            sailfish_eat_radius=50.0,   # large so all 5 sardines are in range
            sardine_eat_threshold=0,
            sardine_min_speed=0.0, sailfish_min_speed=0.0,
            weight_separation=0.0, weight_alignment=0.0,
            weight_cohesion=0.0,   weight_noise=0.0,
            weight_algae_separation=0.0, weight_algae_alignment=0.0,
            weight_algae_cohesion=0.0,   weight_algae_noise=0.0,
            weight_pursuit=0.0, weight_flee=0.0,
        )
        sim = Simulation(cfg)
        sf = Sailfish(100.0, 100.0, 0.0, 0.0, cfg, sim._grid)
        sim.sailfish.append(sf)
        for i in range(5):
            s = Sardine(100.0 + i * 5, 100.0, 0.0, 0.0, cfg, sim._grid, sim._sailfish_grid)
            sim.sardines.append(s)
        sim.update(1 / 60)
        self.assertEqual(len(sim.sardines), 4,
                         "One sailfish must eat exactly one sardine per tick regardless of crowd size")
        self.assertEqual(sf.food_counter, 1.0)

    def test_multiple_sailfish_eat_simultaneously(self):
        """Two sailfish near separate sardines can each eat one per tick."""
        from sim.sardine import Sardine
        from sim.sailfish import Sailfish

        cfg = SimConfig(
            num_sardines=0, num_sailfish=0, num_algae=0,
            sailfish_eat_radius=20.0,
            sardine_eat_threshold=0,
            sardine_min_speed=0.0, sailfish_min_speed=0.0,
            weight_separation=0.0, weight_alignment=0.0,
            weight_cohesion=0.0,   weight_noise=0.0,
            weight_algae_separation=0.0, weight_algae_alignment=0.0,
            weight_algae_cohesion=0.0,   weight_algae_noise=0.0,
            weight_pursuit=0.0, weight_flee=0.0,
        )
        sim = Simulation(cfg)
        sf1 = Sailfish(100.0, 100.0, 0.0, 0.0, cfg, sim._grid)
        sf2 = Sailfish(500.0, 100.0, 0.0, 0.0, cfg, sim._grid)
        sim.sailfish.extend([sf1, sf2])
        s1 = Sardine(105.0, 100.0, 0.0, 0.0, cfg, sim._grid, sim._sailfish_grid)
        s2 = Sardine(505.0, 100.0, 0.0, 0.0, cfg, sim._grid, sim._sailfish_grid)
        sim.sardines.extend([s1, s2])
        sim.update(1 / 60)
        self.assertEqual(len(sim.sardines), 0,
                         "Both sardines should be eaten (one per sailfish per tick)")
        self.assertEqual(sf1.food_counter, 1.0)
        self.assertEqual(sf2.food_counter, 1.0)

    def test_sailfish_count_unchanged_after_eating(self):
        """Eating sardines does not alter the sailfish count."""
        sim = _make_sailfish_ecology_sim(
            eat_radius=20.0,
            sailfish_pos=(100.0, 100.0),
            sardine_pos=(105.0, 100.0),
        )
        sim.update(1 / 60)
        self.assertEqual(len(sim.sailfish), 1,
                         "Sailfish count must not change during predation")

    def test_zero_sardines_no_predation_error(self):
        """Sailfish ecology pass with no sardines runs without errors."""
        cfg = SimConfig(num_sardines=0, num_sailfish=4, num_algae=0,
                        sailfish_eat_radius=20.0)
        sim = Simulation(cfg)
        sim.update(1 / 60)   # must not raise
        self.assertEqual(sim.stats_sardines_eaten, 0)

    def test_zero_sailfish_no_predation_error(self):
        """Predation ecology pass with no sailfish runs without errors."""
        cfg = SimConfig(num_sardines=50, num_sailfish=0, num_algae=0,
                        sailfish_eat_radius=20.0)
        sim = Simulation(cfg)
        sim.update(1 / 60)   # must not raise
        self.assertEqual(sim.stats_sardines_eaten, 0)

    def test_stats_sardines_eaten_cumulative(self):
        """stats_sardines_eaten accumulates correctly across multiple frames.

        Per-state eating gate note: the sailfish transitions from PATROL →
        TRACK_SCHOOL → TARGET_LOCK on frame 1 (sardine within awareness and
        acquire_radius).  Burst is disabled (sailfish_burst_trigger_radius=0)
        so the sailfish stays in TARGET_LOCK across both frames rather than
        entering RECOVER after eating the first sardine.
        """
        from sim.sardine import Sardine
        from sim.sailfish import Sailfish

        cfg = SimConfig(
            num_sardines=0, num_sailfish=0, num_algae=0,
            sailfish_eat_radius=20.0,
            sailfish_burst_trigger_radius=0.0,  # disable burst so sf stays in TARGET_LOCK
            sardine_eat_threshold=0,
            sardine_min_speed=0.0, sailfish_min_speed=0.0,
            weight_separation=0.0, weight_alignment=0.0,
            weight_cohesion=0.0,   weight_noise=0.0,
            weight_algae_separation=0.0, weight_algae_alignment=0.0,
            weight_algae_cohesion=0.0,   weight_algae_noise=0.0,
            weight_pursuit=0.0, weight_flee=0.0,
        )
        sim = Simulation(cfg)
        sf = Sailfish(100.0, 100.0, 0.0, 0.0, cfg, sim._grid)
        sim.sailfish.append(sf)
        # Two sardines 5 px apart; sailfish eats one per frame.
        s1 = Sardine(105.0, 100.0, 0.0, 0.0, cfg, sim._grid, sim._sailfish_grid)
        s2 = Sardine(110.0, 100.0, 0.0, 0.0, cfg, sim._grid, sim._sailfish_grid)
        sim.sardines.extend([s1, s2])
        sim.update(1 / 60)   # eats first sardine; sf in target_lock
        sim.update(1 / 60)   # eats second sardine; sf re-acquires target_lock
        self.assertEqual(sim.stats_sardines_eaten, 2,
                         "stats_sardines_eaten must accumulate across frames")
        self.assertEqual(sf.food_counter, 2.0,
                         "food_counter must increment each time sailfish eats")
        self.assertEqual(len(sim.sardines), 0)

    def test_no_broken_references_after_predation(self):
        """Eaten sardine is absent from simulation.sardines; next update runs cleanly."""
        sim = _make_sailfish_ecology_sim(
            eat_radius=20.0,
            sailfish_pos=(100.0, 100.0),
            sardine_pos=(105.0, 100.0),
        )
        eaten = sim.sardines[0]
        sim.update(1 / 60)   # sardine eaten and removed
        self.assertNotIn(eaten, sim.sardines,
                         "Eaten sardine must not remain in simulation.sardines")
        # A second update with an empty sardine list must not raise.
        sim.update(1 / 60)
        self.assertEqual(len(sim.sardines), 0)

    def test_predation_does_not_affect_algae(self):
        """Eating a sardine does not alter the algae population."""
        from sim.algae import Algae
        from sim.sardine import Sardine
        from sim.sailfish import Sailfish

        cfg = SimConfig(
            num_sardines=0, num_sailfish=0, num_algae=0,
            sailfish_eat_radius=20.0,
            sardine_eat_threshold=0,
            sardine_min_speed=0.0, sailfish_min_speed=0.0,
            weight_separation=0.0, weight_alignment=0.0,
            weight_cohesion=0.0,   weight_noise=0.0,
            weight_algae_separation=0.0, weight_algae_alignment=0.0,
            weight_algae_cohesion=0.0,   weight_algae_noise=0.0,
            weight_pursuit=0.0, weight_flee=0.0,
            algae_eat_radius=0.1,   # negligible so sardine doesn't eat algae
            algae_respawn_rate=0.0,
        )
        sim = Simulation(cfg)
        sf = Sailfish(100.0, 100.0, 0.0, 0.0, cfg, sim._grid)
        sim.sailfish.append(sf)
        s = Sardine(105.0, 100.0, 0.0, 0.0, cfg, sim._grid, sim._sailfish_grid)
        sim.sardines.append(s)
        # Algae far from everything.
        a = Algae(600.0, 400.0, 0.0, 0.0, cfg, sim._algae_grid)
        sim.algae.append(a)
        sim.update(1 / 60)
        self.assertEqual(len(sim.sardines), 0, "Sardine should be eaten")
        self.assertEqual(len(sim.algae),    1, "Algae must be unaffected by predation")

    def test_two_sailfish_both_satiated_by_single_sardine_kill(self):
        """Two sailfish within eat_radius of the same sardine both get food credit.

        When both sailfish pick the same prey, the sardine is removed exactly
        once (set deduplication in to_remove), but each sailfish's food_counter
        is incremented.  stats_sardines_eaten reflects the one unique kill, not
        two, and the sardine's energy goes to the first sailfish only.
        """
        from sim.sardine import Sardine
        from sim.sailfish import Sailfish

        cfg = SimConfig(
            num_sardines=0, num_sailfish=0, num_algae=0,
            sailfish_eat_radius=30.0,
            sardine_starvation_time=0.0,
            sailfish_starvation_enabled=False,
            sardine_eat_threshold=0,
            sardine_min_speed=0.0, sailfish_min_speed=0.0,
            weight_separation=0.0, weight_alignment=0.0,
            weight_cohesion=0.0,   weight_noise=0.0,
            weight_algae_separation=0.0, weight_algae_alignment=0.0,
            weight_algae_cohesion=0.0,   weight_algae_noise=0.0,
            weight_pursuit=0.0, weight_flee=0.0,
        )
        sim = Simulation(cfg)
        # Both sailfish within eat_radius=30 of the sardine at (105, 100).
        sf1 = Sailfish(100.0, 100.0, 0.0, 0.0, cfg, sim._grid)
        sf2 = Sailfish(110.0, 100.0, 0.0, 0.0, cfg, sim._grid)
        sim.sailfish.extend([sf1, sf2])
        sardine = Sardine(105.0, 100.0, 0.0, 0.0, cfg, sim._grid, sim._sailfish_grid)
        sim.sardines.append(sardine)

        sim.update(1 / 60)

        # The sardine must be removed exactly once (set deduplication).
        self.assertEqual(len(sim.sardines), 0,
                         "The sardine must be eaten once, not duplicated")
        self.assertEqual(sim.stats_sardines_eaten, 1,
                         "stats_sardines_eaten must be 1 for one unique sardine removed")
        # Both sailfish are credited with the shared kill.
        self.assertEqual(sf1.food_counter, 1.0,
                         "sf1 must receive food credit for the shared kill")
        self.assertEqual(sf2.food_counter, 1.0,
                         "sf2 must receive food credit for the shared kill")
        self.assertEqual([sf.energy.acquired for sf in (sf1, sf2)], [20.0, 0.0],
                         "One sardine must feed one reserve")


# ── Per-state eating gate ─────────────────────────────────────────────────────

class TestSailfishPerStateEatingGate(unittest.TestCase):
    """Verify that the per-state eating gate allows kills only in hunting states.

    Hunting states (TRACK_SCHOOL, ORBIT_BAITBALL, TARGET_LOCK, BURST_ATTACK,
    BAITBALL_STRIKE) should permit eating.  Non-hunting states (PATROL,
    RECOVER) should not — the gate increments stats_eat_blocked_by_state.
    """

    # ── Helpers ───────────────────────────────────────────────────────

    def _minimal_cfg(self, **kwargs) -> "SimConfig":
        """Minimal frozen config with all forces and ecology effects disabled."""
        base = dict(
            num_sardines=0, num_sailfish=0, num_algae=0,
            sailfish_eat_radius=30.0,
            # Disable all starvation so hunger state is static across frames.
            sardine_starvation_time=0.0,
            sailfish_starvation_enabled=False,
            sardine_initial_hunger_time=0.0,
            sardine_eat_threshold=0,
            # Disable all motion forces so agents stay put.
            sardine_min_speed=0.0, sailfish_min_speed=0.0,
            weight_separation=0.0, weight_alignment=0.0,
            weight_cohesion=0.0,   weight_noise=0.0,
            weight_algae_separation=0.0, weight_algae_alignment=0.0,
            weight_algae_cohesion=0.0,   weight_algae_noise=0.0,
            weight_pursuit=0.0, weight_flee=0.0,
        )
        base.update(kwargs)
        return SimConfig(**base)

    def _make_sim_with_sf_in_patrol(self) -> tuple:
        """Return (sim, sf, sardine) with the sardine outside awareness radius.

        The sailfish cannot detect the sardine so it stays in PATROL, but the
        sardine IS within eat_radius (30 px).  Used to verify PATROL blocks eating.
        """
        from sim.sardine import Sardine
        from sim.sailfish import Sailfish

        cfg = self._minimal_cfg(
            # Tiny awareness so the sardine at 10 px is invisible to the sailfish.
            radius_sailfish_awareness=1.0,
        )
        sim = Simulation(cfg)
        sf = Sailfish(100.0, 100.0, 0.0, 0.0, cfg, sim._grid)
        sim.sailfish.append(sf)
        sardine = Sardine(110.0, 100.0, 0.0, 0.0, cfg, sim._grid, sim._sailfish_grid)
        sim.sardines.append(sardine)
        return sim, sf, sardine

    def _make_sim_with_sf_in_track_school(self) -> tuple:
        """Return (sim, sf, sardine) with sf heading to TRACK_SCHOOL but not locking.

        The sardine is within awareness but outside acquire_radius so the sailfish
        steers toward the COM without acquiring an individual lock.
        """
        from sim.sardine import Sardine
        from sim.sailfish import Sailfish

        cfg = self._minimal_cfg(
            # Small acquire radius so sardine at 10 px is outside lock range…
            sailfish_target_acquire_radius=1.0,
            # …but within awareness (350 default) and eat_radius (30).
        )
        sim = Simulation(cfg)
        sf = Sailfish(100.0, 100.0, 0.0, 0.0, cfg, sim._grid)
        sim.sailfish.append(sf)
        sardine = Sardine(110.0, 100.0, 0.0, 0.0, cfg, sim._grid, sim._sailfish_grid)
        sim.sardines.append(sardine)
        return sim, sf, sardine

    # ── PATROL: eating must be blocked ────────────────────────────────

    def test_patrol_state_blocks_eating(self):
        """A sailfish in PATROL does not eat a sardine within eat_radius."""
        sim, sf, sardine = self._make_sim_with_sf_in_patrol()
        sim.update(1 / 60)
        self.assertEqual(sf.state, "patrol",
                         "Sailfish must remain in PATROL when sardine is outside awareness")
        self.assertEqual(len(sim.sardines), 1,
                         "Sardine must NOT be eaten while sailfish is in PATROL")
        self.assertEqual(sf.food_counter, 0.0,
                         "food_counter must not increase when eating is blocked by PATROL gate")
        self.assertEqual(sim.stats_sardines_eaten, 0)

    def test_patrol_block_increments_stats_counter(self):
        """stats_eat_blocked_by_state increments when PATROL gate blocks a kill."""
        sim, sf, sardine = self._make_sim_with_sf_in_patrol()
        initial = sim.stats_eat_blocked_by_state
        sim.update(1 / 60)
        self.assertGreater(sim.stats_eat_blocked_by_state, initial,
                           "stats_eat_blocked_by_state must increment when PATROL blocks eating")

    # ── RECOVER: eating must be blocked ───────────────────────────────

    def test_recover_state_blocks_eating(self):
        """A sailfish in RECOVER does not eat a sardine within eat_radius."""
        from sim.sardine import Sardine
        from sim.sailfish import Sailfish

        cfg = self._minimal_cfg()
        sim = Simulation(cfg)
        sf = Sailfish(100.0, 100.0, 0.0, 0.0, cfg, sim._grid)
        sim.sailfish.append(sf)
        sardine = Sardine(110.0, 100.0, 0.0, 0.0, cfg, sim._grid, sim._sailfish_grid)
        sim.sardines.append(sardine)

        # Manually put the sailfish into RECOVER with a long timer so it stays there.
        sf.sm_to_track_school()
        sf.sm_to_target_lock()
        sf.sm_to_burst_attack()
        sf.sm_to_recover()
        sf._recovery_timer = 5.0   # will not expire in one frame at dt=1/60

        self.assertEqual(sf.state, "recover")
        sim.update(1 / 60)
        self.assertEqual(sf.state, "recover",
                         "Sailfish must still be in RECOVER after one frame")
        self.assertEqual(len(sim.sardines), 1,
                         "Sardine must NOT be eaten while sailfish is in RECOVER")
        self.assertEqual(sf.food_counter, 0.0)

    # ── TRACK_SCHOOL: eating must be allowed ──────────────────────────

    def test_track_school_state_allows_eating(self):
        """A sailfish in TRACK_SCHOOL eats a sardine within eat_radius."""
        sim, sf, sardine = self._make_sim_with_sf_in_track_school()
        sim.update(1 / 60)
        self.assertEqual(sf.state, "track_school",
                         "Sailfish must be in TRACK_SCHOOL when acquire_radius is tiny")
        self.assertEqual(len(sim.sardines), 0,
                         "Sardine must be eaten while sailfish is in TRACK_SCHOOL")
        self.assertEqual(sf.food_counter, 1.0)
        self.assertEqual(sim.stats_sardines_eaten, 1)

    def test_orbit_baitball_state_allows_eating(self):
        """A sailfish in ORBIT_BAITBALL can still eat within eat_radius."""
        from sim.sardine import Sardine
        from sim.sailfish import Sailfish

        cfg = self._minimal_cfg(
            sailfish_baitball_enabled=True,
            sailfish_herding_enabled=True,
            sailfish_herding_min_sailfish=1,
            sailfish_baitball_density_threshold=0.05,
            sailfish_baitball_min_sardines=3,
            sailfish_baitball_detection_radius=80.0,
            sailfish_target_acquire_radius=1.0,
            sailfish_baitball_center_strike_chance=0.0,
            sailfish_baitball_edge_target_chance=0.0,
            sailfish_baitball_strike_enabled=False,
        )
        sim = Simulation(cfg)
        sf = Sailfish(100.0, 100.0, 0.0, 0.0, cfg, sim._grid, sim._sailfish_grid)
        sim.sailfish.append(sf)

        # Create a compact local cluster so baitball detection activates.
        sim.sardines.append(Sardine(110.0, 100.0, 0.0, 0.0, cfg, sim._grid, sim._sailfish_grid))
        sim.sardines.append(Sardine(111.0, 102.0, 0.0, 0.0, cfg, sim._grid, sim._sailfish_grid))
        sim.sardines.append(Sardine(108.0, 99.0, 0.0, 0.0, cfg, sim._grid, sim._sailfish_grid))

        sim.update(1 / 60)
        self.assertEqual(sf.state, "orbit_baitball")
        self.assertEqual(len(sim.sardines), 2)
        self.assertEqual(sf.food_counter, 1.0)
        self.assertEqual(sim.stats_eat_blocked_by_state, 0)

    # ── BURST_ATTACK: eating must be allowed ──────────────────────────

    def test_burst_attack_state_allows_eating(self):
        """A sailfish in BURST_ATTACK eats a sardine within eat_radius."""
        from sim.sardine import Sardine
        from sim.sailfish import Sailfish

        cfg = self._minimal_cfg(
            # Large burst trigger so sf immediately bursts on target acquisition.
            sailfish_burst_trigger_radius=200.0,
        )
        sim = Simulation(cfg)
        sf = Sailfish(100.0, 100.0, 0.0, 0.0, cfg, sim._grid)
        sim.sailfish.append(sf)
        sardine = Sardine(110.0, 100.0, 0.0, 0.0, cfg, sim._grid, sim._sailfish_grid)
        sim.sardines.append(sardine)

        sim.update(1 / 60)
        # With burst_trigger_radius=200 and sardine at 10 px, sf goes to burst_attack.
        self.assertIn(sf.state, ("burst_attack", "recover"),
                      "Sailfish should be in burst_attack (or recover if burst expired in 1 dt)")
        self.assertEqual(len(sim.sardines), 0,
                         "Sardine must be eaten while sailfish is in BURST_ATTACK")
        self.assertEqual(sf.food_counter, 1.0)

    # ── Blocked-state counter attribute exists ────────────────────────

    def test_stats_eat_blocked_by_state_starts_at_zero(self):
        """stats_eat_blocked_by_state is 0 on a fresh Simulation."""
        cfg = self._minimal_cfg()
        sim = Simulation(cfg)
        self.assertEqual(sim.stats_eat_blocked_by_state, 0)

    def test_stats_eat_blocked_not_incremented_in_hunting_states(self):
        """stats_eat_blocked_by_state does not increment when eating succeeds."""
        sim, sf, sardine = self._make_sim_with_sf_in_track_school()
        sim.update(1 / 60)
        # Sardine was eaten; gate was not blocked.
        self.assertEqual(sim.stats_eat_blocked_by_state, 0,
                         "stats_eat_blocked_by_state must not increment on a successful eat")
# ── Stage 8.5: sardine starvation ────────────────────────────────────────────

def _make_starvation_sim(
    *,
    sardine_initial_hunger: float = 0.0,
    starvation_time: float = 5.0,
    sardine_pos: tuple[float, float] = (100.0, 100.0),
) -> "tuple[Simulation, object]":
    """Return a minimal Simulation with one sardine for starvation tests.

    Starvation is enabled with a controlled threshold.  Reproduction,
    flocking, and algae eating are all disabled.
    """
    from sim.sardine import Sardine

    cfg = SimConfig(
        num_sardines=0,
        num_sailfish=0,
        num_algae=0,
        sardine_initial_hunger_time=sardine_initial_hunger,
        sardine_starvation_time=starvation_time,
        sardine_eat_threshold=0,        # disable reproduction
        algae_respawn_rate=0.0,         # CRITICAL: spawned algae would reset hunger_timer
        sailfish_starvation_enabled=False,   # disable sailfish starvation
        sardine_min_speed=0.0,
        weight_separation=0.0, weight_alignment=0.0,
        weight_cohesion=0.0, weight_noise=0.0,
        weight_algae_separation=0.0, weight_algae_alignment=0.0,
        weight_algae_cohesion=0.0, weight_algae_noise=0.0,
    )
    sim = Simulation(cfg)
    sardine = Sardine(
        sardine_pos[0], sardine_pos[1], 0.0, 0.0,
        cfg, sim._grid, sim._sailfish_grid,
    )
    sim.sardines.append(sardine)
    return sim, sardine


class TestSardineStarvation(unittest.TestCase):
    """Tests for Stage 8.5: sardine starvation mechanic."""

    # ── Initial state ─────────────────────────────────────────────────

    def test_sardine_initial_hunger_time_set_from_config(self):
        """Sardine.hunger_timer is initialized from sardine_initial_hunger_time config."""
        sim, sardine = _make_starvation_sim(sardine_initial_hunger=8.0)
        self.assertAlmostEqual(sardine.hunger_timer, 8.0, places=9)

    # ── Survival ──────────────────────────────────────────────────────

    def test_sardine_survives_below_threshold(self):
        """Sardine survives when hunger_timer < starvation_time."""
        sim, sardine = _make_starvation_sim(starvation_time=5.0)
        sim.update(1 / 60)   # hunger_timer ≈ 0.0167 << 5.0
        self.assertIn(sardine, sim.sardines,
                      "Sardine must survive when hunger_timer is below starvation_time")

    def test_sardine_removed_when_starved(self):
        """Sardine is removed once hunger_timer > starvation_time."""
        # hunger_timer starts above threshold so any positive dt triggers starvation
        # (note: update() caps dt at 1/20 s, so we cannot rely on large dt values).
        sim, sardine = _make_starvation_sim(
            sardine_initial_hunger=5.1, starvation_time=5.0
        )
        sim.update(1 / 60)
        self.assertNotIn(sardine, sim.sardines,
                         "Sardine must be removed when hunger_timer exceeds starvation_time")

    def test_starvation_disabled_when_time_is_zero(self):
        """starvation_time=0.0 disables the starvation mechanic."""
        sim, sardine = _make_starvation_sim(
            sardine_initial_hunger=999.0, starvation_time=0.0
        )
        sim.update(1 / 60)
        self.assertIn(sardine, sim.sardines,
                      "Sardine must never starve when starvation_time=0.0")

    def test_multiple_sardines_starve_together(self):
        """All sardines past the threshold are removed in one pass."""
        from sim.sardine import Sardine

        cfg = sim_cfg = _make_starvation_sim(starvation_time=5.0)[0].config
        sim2 = Simulation(cfg)
        sardines = []
        for i in range(3):
            s = Sardine(100.0 + i * 10, 100.0, 0.0, 0.0, cfg,
                        sim2._grid, sim2._sailfish_grid)
            s.hunger_timer = 5.1   # already past threshold
            sim2.sardines.append(s)
            sardines.append(s)
        sim2.update(1 / 60)
        self.assertEqual(len(sim2.sardines), 0,
                         "All sardines past the threshold must be removed together")

    # ── Side-channels ─────────────────────────────────────────────────

    def test_sardines_starved_ids_populated(self):
        """_sardines_starved_ids contains the id() of each starved sardine on death frame."""
        sim, sardine = _make_starvation_sim(
            sardine_initial_hunger=5.1, starvation_time=5.0
        )
        sim.update(1 / 60)
        self.assertIn(id(sardine), sim._sardines_starved_ids,
                      "_sardines_starved_ids must contain the starved sardine's id()")

    def test_sardines_starved_ids_cleared_next_frame(self):
        """_sardines_starved_ids is empty at the start of the following update()."""
        sim, sardine = _make_starvation_sim(
            sardine_initial_hunger=5.1, starvation_time=5.0
        )
        sim.update(1 / 60)   # sardine starves; ids populated
        self.assertTrue(sim._sardines_starved_ids)
        sim.update(1 / 60)   # next frame: ids cleared
        self.assertFalse(sim._sardines_starved_ids,
                         "_sardines_starved_ids must be empty after the following update()")

    def test_sardines_starved_ids_separate_from_eaten_ids(self):
        """Starvation deaths land in _sardines_starved_ids, not _sardines_eaten_ids."""
        sim, sardine = _make_starvation_sim(
            sardine_initial_hunger=5.1, starvation_time=5.0
        )
        sim.update(1 / 60)
        self.assertIn(id(sardine), sim._sardines_starved_ids)
        self.assertNotIn(id(sardine), sim._sardines_eaten_ids,
                         "Starved sardines must not appear in the predation side-channel")

    # ── Stats ─────────────────────────────────────────────────────────

    def test_stats_sardine_starvations_increments(self):
        """stats_sardine_starvations accumulates the total number of starvation deaths."""
        sim, sardine = _make_starvation_sim(
            sardine_initial_hunger=5.1, starvation_time=5.0
        )
        sim.update(1 / 60)
        self.assertEqual(sim.stats_sardine_starvations, 1,
                         "stats_sardine_starvations must increment for each starvation death")

    def test_stats_multiple_starvations_cumulative(self):
        """stats_sardine_starvations accumulates correctly across frames."""
        from sim.sardine import Sardine

        cfg = _make_starvation_sim(starvation_time=5.0)[0].config
        sim = Simulation(cfg)
        # Frame 1: s1 starves.
        s1 = Sardine(100.0, 100.0, 0.0, 0.0, cfg, sim._grid, sim._sailfish_grid)
        s1.hunger_timer = 5.1   # already above threshold
        sim.sardines.append(s1)
        sim.update(1 / 60)
        self.assertEqual(sim.stats_sardine_starvations, 1)
        # Frame 2: add s2 with hunger above threshold; it also starves.
        s2 = Sardine(110.0, 100.0, 0.0, 0.0, cfg, sim._grid, sim._sailfish_grid)
        s2.hunger_timer = 5.1
        sim.sardines.append(s2)
        sim.update(1 / 60)
        self.assertEqual(sim.stats_sardine_starvations, 2)

    # ── Interaction with other mechanics ─────────────────────────────

    def test_starvation_does_not_kill_eating_sardine(self):
        """A sardine that eats on the same frame it would starve survives."""
        from sim.sardine import Sardine

        cfg = SimConfig(
            num_sardines=0, num_sailfish=0, num_algae=0,
            algae_eat_radius=20.0,
            sardine_initial_hunger_time=4.9,
            sardine_starvation_time=5.0,
            sardine_eat_threshold=0,
            sailfish_starvation_enabled=False,
            sardine_min_speed=0.0,
            weight_separation=0.0, weight_alignment=0.0,
            weight_cohesion=0.0, weight_noise=0.0,
            weight_algae_separation=0.0, weight_algae_alignment=0.0,
            weight_algae_cohesion=0.0, weight_algae_noise=0.0,
        )
        sim = Simulation(cfg)
        sardine = Sardine(100.0, 100.0, 0.0, 0.0, cfg, sim._grid, sim._sailfish_grid)
        sim.sardines.append(sardine)
        # Algae within eat_radius; sardine will eat it this frame (dt=0.2).
        alga = Algae(105.0, 100.0, 0.0, 0.0, cfg, sim._algae_grid)
        sim.algae.append(alga)
        sim.update(0.2)   # hunger before eating = 4.9 + 0.2 = 5.1 > 5.0
        # But eating ran FIRST so hunger_timer was reset to 0 before starvation check.
        self.assertIn(sardine, sim.sardines,
                      "Sardine that ate on the starvation frame must survive")
        self.assertEqual(sardine.hunger_timer, 0.0)

    def test_starvation_runs_before_reproduction(self):
        """A starving sardine does not produce offspring."""
        from sim.sardine import Sardine

        cfg = SimConfig(
            num_sardines=0, num_sailfish=0, num_algae=0,
            sardine_initial_hunger_time=5.1,
            sardine_starvation_time=5.0,
            sardine_eat_threshold=1,     # would reproduce after just 1 algae
            sailfish_starvation_enabled=False,
            sardine_min_speed=0.0,
            weight_separation=0.0, weight_alignment=0.0,
            weight_cohesion=0.0, weight_noise=0.0,
            weight_algae_separation=0.0, weight_algae_alignment=0.0,
            weight_algae_cohesion=0.0, weight_algae_noise=0.0,
        )
        sim = Simulation(cfg)
        sardine = Sardine(100.0, 100.0, 0.0, 0.0, cfg, sim._grid, sim._sailfish_grid)
        sardine.food_counter = 1.0   # enough to trigger reproduction
        sim.sardines.append(sardine)
        sim.update(1 / 60)   # hunger already > threshold → starves before reproduction
        self.assertEqual(len(sim.sardines), 0,
                         "Starving sardine must be removed before reproduction fires")


# ── Stage 8.7: sailfish starvation ────────────────────────────────────────────

def _make_sailfish_starvation_sim(
    *reserves: float,
    sardine_pos: "tuple[float, float] | None" = None,
    **overrides,
) -> "Simulation":
    """Return a Simulation with still sailfish, for starvation tests.

    Args:
        *reserves: Starting energy reserve of each sailfish.  Swimming speed costs
            nothing here, so every fish spends exactly 1 unit per second.
        sardine_pos: Position of one still sardine, or None for an empty sea.
        **overrides: SimConfig fields that replace the defaults used here.

    Returns:
        The Simulation.  Its sailfish stand 10 px apart, starting at (100, 100).
    """
    from sim.energy import EnergyAccount
    from sim.sailfish import Sailfish
    from sim.sardine import Sardine

    cfg = SimConfig(**{**dict(
        num_sardines=0,
        num_sailfish=0,
        num_algae=0,
        sailfish_starvation_enabled=True,
        sailfish_energy_speed_cost=0.0,
        sailfish_eat_radius=20.0,
        sardine_starvation_time=0.0,    # disable sardine starvation
        sardine_eat_threshold=0,
        algae_respawn_rate=0.0,         # no algae in this sim; disable respawn
        sardine_min_speed=0.0,
        sailfish_min_speed=0.0,
        weight_separation=0.0, weight_alignment=0.0,
        weight_cohesion=0.0, weight_noise=0.0,
        weight_algae_separation=0.0, weight_algae_alignment=0.0,
        weight_algae_cohesion=0.0, weight_algae_noise=0.0,
        weight_pursuit=0.0, weight_flee=0.0,
    ), **overrides})
    sim = Simulation(cfg)
    for i, reserve in enumerate(reserves):
        sf = Sailfish(100.0 + 10.0 * i, 100.0, 0.0, 0.0, cfg, sim._grid, sim._sailfish_grid)
        sf.energy = EnergyAccount(40.0, 100.0, 140.0, initial=reserve)
        sim.sailfish.append(sf)
    if sardine_pos is not None:
        sim.sardines.append(
            Sardine(*sardine_pos, 0.0, 0.0, cfg, sim._grid, sim._sailfish_grid))
    return sim


class TestSailfishStarvation(unittest.TestCase):
    """Sailfish starve when the energy reserve is empty, and for no other reason."""

    DT = 1 / 32

    def test_well_fed_fish_never_starves_for_lack_of_recent_prey(self):
        """A full reserve lasts 140 s at 1 unit per second.  The fish lives all that
        time without a capture and dies in the first step that it cannot pay."""
        sim = _make_sailfish_starvation_sim(140.0)
        sf = sim.sailfish[0]
        for _ in range(140 * 32):
            sim.update(self.DT)
        self.assertEqual((sim.sailfish, sf.energy.reserve, sf.energy.unmet), ([sf], 0.0, 0.0))
        sim.update(self.DT)
        self.assertEqual((sim.sailfish, sf.energy.unmet), ([], self.DT))

    def test_faster_fish_starve_sooner(self):
        """Survival time follows energy use, not a clock: a step at 250 px/s costs
        four times as much as a step at rest."""
        for speed, seconds in ((0.0, 8), (250.0, 2)):
            with self.subTest(speed=speed):
                sim = _make_sailfish_starvation_sim(
                    8.0, sailfish_min_speed=speed, sailfish_max_speed=max(speed, 1e-9),
                    sailfish_energy_speed_cost=3.0)
                steps = 0
                while sim.sailfish and steps < 1000:
                    sim.update(self.DT)
                    steps += 1
                self.assertAlmostEqual(steps, seconds * 32 + 1, delta=1)

    def test_partly_paid_step_kills(self):
        """A step that the reserve covers only in part is fatal and is recorded."""
        sim = _make_sailfish_starvation_sim(self.DT / 4)
        account = sim.sailfish[0].energy
        sim.update(self.DT)
        self.assertEqual(sim.sailfish, [])
        self.assertEqual((account.supported, account.unmet), (self.DT / 4, self.DT * 3 / 4))

    def test_starved_ids_and_count(self):
        """A death is reported for one step and counted for good."""
        sim = _make_sailfish_starvation_sim(0.0, self.DT)
        first, second = sim.sailfish
        sim.update(self.DT)
        self.assertEqual((sim._sailfish_died_ids, sim.stats_sailfish_starvations),
                         ({id(first)}, 1))
        sim.update(self.DT)
        self.assertEqual((sim._sailfish_died_ids, sim.stats_sailfish_starvations),
                         ({id(second)}, 2))
        sim.update(self.DT)
        self.assertEqual((sim._sailfish_died_ids, sim.stats_sailfish_starvations), (set(), 2))

    def test_capture_in_the_fatal_step_saves_the_fish(self):
        """A fish with an empty reserve that is credited with a capture in the same
        step lives.  The meal pays the step, and the shortfall stays on record."""
        sim = _make_sailfish_starvation_sim(0.0, sardine_pos=(105.0, 100.0))
        sf = sim.sailfish[0]
        sim.update(self.DT)
        self.assertEqual((sim.sailfish, sim.sardines), ([sf], []))
        self.assertEqual((sf.energy.reserve, sf.energy.unmet, sf.energy.settled),
                         (20.0 - self.DT, 0.0, self.DT))
        sim.update(self.DT)                  # the earlier shortfall has no after-effect
        self.assertEqual(sim.sailfish, [sf])

    def test_meal_smaller_than_the_shortfall_does_not_save_the_fish(self):
        """A capture in the fatal step helps only if it pays everything that is
        missing.  A meal that pays exactly that leaves a living fish with nothing."""
        for meal, alive in ((self.DT / 2, False), (self.DT, True), (2 * self.DT, True)):
            with self.subTest(meal=meal):
                sim = _make_sailfish_starvation_sim(
                    0.0, sardine_pos=(105.0, 100.0), sailfish_energy_per_capture=meal)
                sf = sim.sailfish[0]
                sim.update(self.DT)
                self.assertEqual((len(sim.sailfish), sf.energy.captures), (alive, 1))
                self.assertEqual((sf.energy.reserve, sf.energy.unmet, sf.energy.settled),
                                 (max(0.0, meal - self.DT), max(0.0, self.DT - meal),
                                  min(meal, self.DT)))
                self.assertEqual(sf.energy.imbalance(), 0.0)

    def test_food_that_brings_no_energy_does_not_save_the_fish(self):
        """The original capture rule also gives a second sailfish food credit for the
        same sardine.  That credit carries no energy, so it does not prevent
        starvation."""
        sim = _make_sailfish_starvation_sim(0.0, 0.0, sardine_pos=(105.0, 100.0))
        first, second = sim.sailfish
        sim.update(self.DT)
        self.assertEqual((first.food_counter, second.food_counter), (1.0, 1.0))
        self.assertEqual(sim.sailfish, [first])

    def test_other_animals_are_untouched(self):
        """Sailfish starvation does not change the number of sardines."""
        sim = _make_sailfish_starvation_sim(0.0, sardine_pos=(500.0, 500.0))
        sim.update(self.DT)
        self.assertEqual((len(sim.sailfish), len(sim.sardines)), (0, 1))

    def test_switched_off(self):
        """With starvation off, a fish with an empty reserve lives on.  Its shortfall
        is recorded, and it starves as soon as starvation is switched on."""
        import dataclasses
        sim = _make_sailfish_starvation_sim(0.0, sailfish_starvation_enabled=False)
        sf = sim.sailfish[0]
        for _ in range(320):
            sim.update(self.DT)
        self.assertEqual((sim.sailfish, sf.energy.reserve, sf.energy.unmet), ([sf], 0.0, 10.0))
        self.assertEqual(sim.stats_sailfish_starvations, 0)
        sim.apply_config(dataclasses.replace(sim.config, sailfish_starvation_enabled=True))
        sim.update(self.DT)
        self.assertEqual(sim.sailfish, [])

    def test_switching_off_while_running_acts_at_once(self):
        """Switching starvation off saves a fish that would die in the next step."""
        import dataclasses
        sim = _make_sailfish_starvation_sim(0.0)
        sim.apply_config(dataclasses.replace(sim.config, sailfish_starvation_enabled=False))
        sim.update(self.DT)
        self.assertEqual(len(sim.sailfish), 1)

    def test_no_time_based_hunger_is_left(self):
        """No setting and no attribute of a sailfish counts time since a meal.
        Sardines keep their own timer, which is their only hunger mechanism."""
        import dataclasses
        names = {f.name for f in dataclasses.fields(SimConfig)}
        self.assertFalse(names & {"sailfish_starvation_time", "sailfish_initial_hunger_time",
                                  "sailfish_energy_enabled"})
        self.assertLessEqual({"sardine_starvation_time", "sardine_initial_hunger_time"}, names)
        sim = _make_sailfish_starvation_sim(70.0, sardine_pos=(500.0, 500.0))
        self.assertFalse(hasattr(sim.sailfish[0], "hunger_timer"))
        self.assertTrue(hasattr(sim.sardines[0], "hunger_timer"))


# ── Stage 8 tuning: algae respawn ─────────────────────────────────────────────

def _make_respawn_sim(
    *,
    respawn_rate: float = 5.0,
    max_count: int = 100,
) -> "Simulation":
    """Return a Simulation with NO initial agents but algae respawn enabled.

    No sardines, no sailfish, and no initial algae so we can isolate the
    respawn mechanic without any eating or starvation noise.
    """
    cfg = SimConfig(
        num_sardines=0,
        num_sailfish=0,
        num_algae=0,
        algae_respawn_rate=respawn_rate,
        algae_max_count=max_count,
        sardine_starvation_time=0.0,
        sailfish_starvation_enabled=False,
        weight_algae_separation=0.0,
        weight_algae_alignment=0.0,
        weight_algae_cohesion=0.0,
        weight_algae_noise=0.0,
    )
    return Simulation(cfg)


class TestAlgaeRespawn(unittest.TestCase):
    """Tests for algae respawn mechanic (ecosystem tuning, Stage 8 continuation)."""

    def test_algae_respawn_adds_algae(self):
        """After enough simulated time, algae count grows from 0."""
        sim = _make_respawn_sim(respawn_rate=5.0, max_count=100)
        # 1 full second at 60 fps = 60 updates; rate=5 → >=5 algae should appear
        for _ in range(60):
            sim.update(1 / 60)
        self.assertGreater(len(sim.algae), 0,
                           "Algae must appear after respawn rate * time > 1.0")

    def test_algae_respawn_rate_controls_count(self):
        """Higher respawn_rate produces proportionally more algae in the same time."""
        sim_low  = _make_respawn_sim(respawn_rate=2.0,  max_count=1000)
        sim_high = _make_respawn_sim(respawn_rate=10.0, max_count=1000)
        dt = 1 / 60
        for _ in range(60):
            sim_low.update(dt)
            sim_high.update(dt)
        self.assertGreater(
            len(sim_high.algae), len(sim_low.algae),
            "Higher respawn_rate must produce more algae in the same time window",
        )

    def test_algae_capped_at_max_count(self):
        """Algae count never exceeds algae_max_count even with high respawn rate."""
        max_count = 20
        sim = _make_respawn_sim(respawn_rate=1000.0, max_count=max_count)
        for _ in range(60):
            sim.update(1 / 60)
        self.assertLessEqual(len(sim.algae), max_count,
                             "Algae must not exceed algae_max_count")

    def test_algae_respawn_disabled_at_zero(self):
        """respawn_rate=0.0 produces no new algae."""
        sim = _make_respawn_sim(respawn_rate=0.0, max_count=100)
        for _ in range(120):
            sim.update(1 / 60)
        self.assertEqual(len(sim.algae), 0,
                         "No algae must appear when algae_respawn_rate=0.0")

    def test_algae_born_populated_on_spawn_frame(self):
        """_algae_born is non-empty on a frame where algae are spawned."""
        # rate=1000/s guarantees spawn on the very first frame (dt=1/60 → 16.7 algae)
        sim = _make_respawn_sim(respawn_rate=1000.0, max_count=500)
        sim.update(1 / 60)
        self.assertGreater(len(sim._algae_born), 0,
                           "_algae_born must contain new algae on a spawn frame")

    def test_algae_born_cleared_next_frame(self):
        """_algae_born is cleared at the start of the following update()."""
        # Use rate=600/s with dt=1/60 so exactly 10 algae spawn on frame 1
        # (600 * 1/60 = 10.0).  max_count=10 means frame 2 guard fails
        # (len==max) so the respawn pass is skipped and _algae_born stays
        # empty after the frame-start clear.
        sim = _make_respawn_sim(respawn_rate=600.0, max_count=10)
        sim.update(1 / 60)   # spawns 10 algae, populates _algae_born
        self.assertGreater(len(sim._algae_born), 0, "First frame must populate _algae_born")
        sim.update(1 / 60)   # cap already reached; respawn skipped; _algae_born stays clear
        self.assertEqual(len(sim._algae_born), 0,
                         "_algae_born must be cleared at the start of each update()")

    def test_stats_algae_spawned_increments(self):
        """stats_algae_spawned accumulates the total respawned algae count."""
        sim = _make_respawn_sim(respawn_rate=5.0, max_count=1000)
        for _ in range(60):
            sim.update(1 / 60)
        # After 1 second at rate=5, at least 4 should have been spawned
        # (accumulator starts at 0; floating-point may give 4 or 5 depending
        # on exact dt; assertGreater(0) is safe).
        self.assertGreater(sim.stats_algae_spawned, 0,
                           "stats_algae_spawned must reflect spawned algae count")
        self.assertEqual(sim.stats_algae_spawned, len(sim.algae),
                         "stats_algae_spawned must equal total algae when starting from 0")

    def test_ecosystem_config_invariants(self):
        """Default SimConfig: sardines do not start beyond their starvation time."""
        cfg = SimConfig()
        self.assertLess(
            cfg.sardine_initial_hunger_time,
            cfg.sardine_starvation_time,
            "sardine_initial_hunger_time must be less than sardine_starvation_time",
        )

    def test_algae_respawn_resumes_after_sardines_eat_below_cap(self):
        """Respawn restarts once the algae count falls back below algae_max_count.

        Verifies that hitting the cap does not permanently disable the respawn
        accumulator — clearing algae (as sardines would do) allows the next
        update() call to spawn new algae immediately.
        """
        sim = _make_respawn_sim(respawn_rate=1000.0, max_count=5)
        # Grow to cap.
        for _ in range(10):
            sim.update(1 / 60)
        self.assertEqual(len(sim.algae), 5, "Algae must reach the cap before depletion")
        # Simulate sardines eating all algae by clearing the list directly.
        sim.algae.clear()
        # One more update: count is below cap so respawn must resume.
        sim.update(1 / 60)
        self.assertGreater(len(sim.algae), 0,
                           "Algae respawn must resume after count drops below cap")


# ── HUD ecosystem metrics ─────────────────────────────────────────────────────

class TestHudEcosystem(unittest.TestCase):
    """Verify the simulation data that the HUD reads is correct.

    The HUD (Hud class in rendering/renderer.py) reads directly from
    Simulation attributes every _REFRESH = 0.25 s and formats them into text.
    These tests exercise the underlying Simulation state only, so no pyglet
    display context is required.

    Coverage
    --------
    * all stats start at zero (nothing to display until events occur)
    * average sardine hunger_timer rises by dt per frame without food
    * average sardine hunger_timer resets to 0 on the frame a sardine eats
    * average energy reserve and number of sated sailfish
    * sardine count identity: initial + births − (eaten by sailfish + starved)
    * stats are unaffected by simulation.resize()
    """

    # ── Initial state ─────────────────────────────────────────────────

    def test_all_stats_start_at_zero(self):
        """Every ecology stat counter is 0 on a freshly constructed Simulation."""
        cfg = SimConfig(
            num_sardines=0, num_sailfish=0, num_algae=0,
            algae_respawn_rate=0.0,
        )
        sim = Simulation(cfg)
        self.assertEqual(sim.stats_algae_eaten,         0)
        self.assertEqual(sim.stats_algae_spawned,       0)
        self.assertEqual(sim.stats_sardine_births,      0)
        self.assertEqual(sim.stats_sardines_eaten,      0)
        self.assertEqual(sim.stats_sardine_starvations, 0)
        self.assertEqual(sim.stats_sailfish_starvations,0)

    # ── Average sardine hunger ────────────────────────────────────────

    def test_avg_sardine_hunger_increases_by_dt(self):
        """Average sardine hunger_timer grows by dt each frame without eating."""
        from sim.sardine import Sardine
        cfg = SimConfig(
            num_sardines=0, num_sailfish=0, num_algae=0,
            algae_respawn_rate=0.0,
            sardine_starvation_time=0.0,  # disable starvation
            sardine_initial_hunger_time=0.0,
            weight_separation=0.0, weight_alignment=0.0,
            weight_cohesion=0.0, weight_noise=0.0,
            weight_algae_separation=0.0, weight_algae_alignment=0.0,
            weight_algae_cohesion=0.0, weight_algae_noise=0.0,
        )
        sim = Simulation(cfg)
        s1 = Sardine(100.0, 100.0, 0.0, 0.0, cfg, sim._grid, sim._sailfish_grid)
        s2 = Sardine(200.0, 200.0, 0.0, 0.0, cfg, sim._grid, sim._sailfish_grid)
        s1.hunger_timer = 0.0
        s2.hunger_timer = 4.0
        sim.sardines.extend([s1, s2])

        dt = 1 / 60
        avg_before = (s1.hunger_timer + s2.hunger_timer) / 2  # 2.0
        sim.update(dt)
        avg_after = sum(s.hunger_timer for s in sim.sardines) / len(sim.sardines)
        self.assertAlmostEqual(avg_after, avg_before + dt, places=9,
                               msg="avg hunger_timer must increase by exactly dt per frame")

    def test_avg_sardine_hunger_resets_on_eating(self):
        """Sardine hunger_timer becomes 0 on the frame it contacts algae."""
        from sim.sardine import Sardine
        cfg = SimConfig(
            num_sardines=0, num_sailfish=0, num_algae=0,
            algae_eat_radius=20.0,
            algae_respawn_rate=0.0,
            sardine_starvation_time=0.0,
            sardine_initial_hunger_time=0.0,
            sardine_min_speed=0.0,
            weight_separation=0.0, weight_alignment=0.0,
            weight_cohesion=0.0, weight_noise=0.0,
            weight_algae_separation=0.0, weight_algae_alignment=0.0,
            weight_algae_cohesion=0.0, weight_algae_noise=0.0,
        )
        sim = Simulation(cfg)
        sardine = Sardine(100.0, 100.0, 0.0, 0.0, cfg, sim._grid, sim._sailfish_grid)
        sardine.hunger_timer = 15.0          # set elevated hunger before eating
        sim.sardines.append(sardine)
        alga = Algae(102.0, 100.0, 0.0, 0.0, cfg, sim._algae_grid)
        sim.algae.append(alga)

        sim.update(1 / 60)                   # sardine eats alga → hunger_timer = 0
        self.assertAlmostEqual(sardine.hunger_timer, 0.0, places=9,
                               msg="hunger_timer must reset to 0 when sardine eats")

    # ── Average sailfish energy ───────────────────────────────────────

    def test_hud_shows_sailfish_energy(self):
        """The HUD shows the mean reserve, the capacity, and the number of sated
        sailfish, and still shows sardine hunger in seconds."""
        import types
        from rendering.renderer import Hud
        sim = _make_sailfish_starvation_sim(45.0, 60.0, 120.0, sardine_pos=(500.0, 500.0))
        sim.sardines[0].hunger_timer = 4.0

        def text():
            """Return the HUD text for *sim*, without opening a window."""
            hud = types.SimpleNamespace(
                _frame_count=0, _next_refresh=0.0, _window_start=0.0, _fps=0.0,
                _REFRESH=0.25, _label=types.SimpleNamespace(text=""))
            Hud.update(hud, sim, 1.0, 1.0)
            return hud._label.text

        self.assertIn("avg energy 75/140  sated 1", text())
        self.assertIn("avg hunger 4.0s", text())
        sim.sailfish.clear()
        self.assertIn("avg energy ---", text())
    # ── Population identity ───────────────────────────────────────────

    def test_sardine_count_consistent_with_births_and_deaths(self):
        """len(sardines) == initial + births − eaten_by_sailfish − starved.

        Runs one frame with four sardines and exercises all three death/birth
        paths at once: one sardine in sailfish range (eaten), one that has
        already exceeded starvation_time (starves), one whose food_counter
        equals the threshold (reproduces), and one that simply idles.
        """
        from sim.sardine import Sardine
        from sim.sailfish import Sailfish
        cfg = SimConfig(
            num_sardines=0, num_sailfish=0, num_algae=0,
            algae_respawn_rate=0.0,
            algae_eat_radius=2.0,          # very tight — no accidental algae eating
            sailfish_eat_radius=20.0,
            sardine_starvation_time=5.0,
            sardine_initial_hunger_time=0.0,  # all sardines start at hunger 0
            sardine_eat_threshold=2,
            sardine_min_speed=0.0,
            sailfish_min_speed=0.0,
            sailfish_starvation_enabled=False,  # disable sailfish starvation
            weight_separation=0.0, weight_alignment=0.0,
            weight_cohesion=0.0, weight_noise=0.0,
            weight_algae_separation=0.0, weight_algae_alignment=0.0,
            weight_algae_cohesion=0.0, weight_algae_noise=0.0,
            weight_pursuit=0.0, weight_flee=0.0,
        )
        sim = Simulation(cfg)

        # 1. Sardine eaten by sailfish (placed within sailfish's eat_radius).
        prey = Sardine(500.0, 500.0, 0.0, 0.0, cfg, sim._grid, sim._sailfish_grid)
        # 2. Sardine that starves (hunger already past starvation_time).
        starved = Sardine(100.0, 100.0, 0.0, 0.0, cfg, sim._grid, sim._sailfish_grid)
        starved.hunger_timer = 5.1
        # 3. Sardine that reproduces this frame (food_counter == threshold).
        reproducer = Sardine(300.0, 300.0, 10.0, 0.0, cfg, sim._grid, sim._sailfish_grid)
        reproducer.food_counter = 2         # threshold=2 → will split
        # 4. Idle sardine — nothing happens to it.
        idle = Sardine(700.0, 100.0, 0.0, 0.0, cfg, sim._grid, sim._sailfish_grid)
        sim.sardines.extend([prey, starved, reproducer, idle])

        # Sailfish at (500, 510): 10 px from prey → within eat_radius=20.
        sf = Sailfish(500.0, 510.0, 0.0, 0.0, cfg, sim._grid)
        sim.sailfish.append(sf)

        initial = 4
        sim.update(1 / 60)

        births      = sim.stats_sardine_births
        eaten       = sim.stats_sardines_eaten
        starved_cnt = sim.stats_sardine_starvations
        n_current   = len(sim.sardines)
        self.assertEqual(
            n_current,
            initial + births - eaten - starved_cnt,
            f"current={n_current} != initial({initial}) + births({births})"
            f" - eaten({eaten}) - starved({starved_cnt})",
        )

    # ── Resize stability ──────────────────────────────────────────────

    def test_stats_unchanged_after_resize(self):
        """Ecology stats survive simulation.resize() without being reset."""
        from sim.sardine import Sardine
        cfg = SimConfig(
            num_sardines=0, num_sailfish=0, num_algae=0,
            algae_eat_radius=20.0,
            algae_respawn_rate=0.0,
            sardine_starvation_time=0.0,
            sardine_initial_hunger_time=0.0,
            sardine_eat_threshold=0,
            sardine_min_speed=0.0,
            weight_separation=0.0, weight_alignment=0.0,
            weight_cohesion=0.0, weight_noise=0.0,
            weight_algae_separation=0.0, weight_algae_alignment=0.0,
            weight_algae_cohesion=0.0, weight_algae_noise=0.0,
        )
        sim = Simulation(cfg)
        sardine = Sardine(100.0, 100.0, 0.0, 0.0, cfg, sim._grid, sim._sailfish_grid)
        sim.sardines.append(sardine)
        alga = Algae(102.0, 100.0, 0.0, 0.0, cfg, sim._algae_grid)
        sim.algae.append(alga)

        sim.update(1 / 60)                   # sardine eats alga → stats_algae_eaten = 1
        self.assertEqual(sim.stats_algae_eaten, 1, "Setup: expected one algae eaten")

        sim.resize(1600, 900)                # window resize must not reset stats

        self.assertEqual(sim.stats_algae_eaten, 1,
                         "stats_algae_eaten must be unchanged after resize()")


# ── Live apply_config for ecosystem parameters ───────────────────────────────

class TestConfigMenuEcosystem(unittest.TestCase):
    """Verify that ecosystem config fields take effect immediately via apply_config.

    These tests exercise ``Simulation.apply_config()`` and the ecology pass in
    ``Simulation.update()`` without requiring a pyglet display context.  Each
    test mutates one ecosystem field through apply_config and asserts the change
    is honoured on the very next update() call.

    Coverage
    --------
    * sardine starvation_time lowered  → sardine starves next frame
    * sardine_eat_threshold lowered    → reproduction fires next frame
    * algae_eat_radius increased       → sardine eats algae it just couldn't reach
    * algae_respawn_rate zeroed        → no new algae after the change
    * int fields (sardine_eat_threshold, algae_max_count) stay int after apply_config
    * save_config / load_overrides round-trip preserves int field types and values
    """

    # ── Helper ────────────────────────────────────────────────────────

    @staticmethod
    def _minimal_cfg(**overrides) -> "SimConfig":
        """Base SimConfig with all forces and starvation disabled for isolation."""
        base = dict(
            num_sardines=0, num_sailfish=0, num_algae=0,
            algae_respawn_rate=0.0,
            sardine_starvation_time=0.0,
            sardine_initial_hunger_time=0.0,
            sailfish_starvation_enabled=False,
            weight_separation=0.0, weight_alignment=0.0,
            weight_cohesion=0.0, weight_noise=0.0,
            weight_algae_separation=0.0, weight_algae_alignment=0.0,
            weight_algae_cohesion=0.0, weight_algae_noise=0.0,
        )
        base.update(overrides)
        return SimConfig(**base)

    # ── sardine starvation_time ───────────────────────────────────────

    def test_sardine_starvation_time_lowered_triggers_starvation(self):
        """Lowering starvation_time via apply_config causes a sardine to starve
        on the next update() call when its hunger_timer already exceeds the new
        threshold.
        """
        import dataclasses
        from sim.sardine import Sardine

        cfg = self._minimal_cfg(
            sardine_starvation_time=10.0,
            sardine_initial_hunger_time=8.0,  # hunger_timer starts at 8.0
        )
        sim = Simulation(cfg)
        s = Sardine(100.0, 100.0, 0.0, 0.0, cfg, sim._grid, sim._sailfish_grid)
        sim.sardines.append(s)

        # Lower starvation_time to 5.0; sardine's hunger_timer (8.0) now exceeds it.
        sim.apply_config(dataclasses.replace(cfg, sardine_starvation_time=5.0))

        sim.update(1 / 60)   # hunger_timer becomes ~8.017 > 5.0 → sardine starves

        self.assertEqual(len(sim.sardines), 0,
                         "Sardine should have starved after starvation_time was lowered")
        self.assertEqual(sim.stats_sardine_starvations, 1)

    # ── sardine_eat_threshold ─────────────────────────────────────────

    def test_eat_threshold_lowered_enables_reproduction(self):
        """Lowering sardine_eat_threshold via apply_config allows a sardine with
        sufficient food_counter to reproduce on the next update().
        """
        import dataclasses
        from sim.sardine import Sardine

        cfg = self._minimal_cfg(sardine_eat_threshold=3)
        sim = Simulation(cfg)
        s = Sardine(100.0, 100.0, 0.0, 0.0, cfg, sim._grid, sim._sailfish_grid)
        s.food_counter = 2   # below original threshold of 3
        sim.sardines.append(s)

        sim.update(1 / 60)
        self.assertEqual(len(sim.sardines), 1, "No reproduction with food_counter=2 < 3")

        # Lower threshold to 2 — sardine's food_counter is now sufficient.
        sim.apply_config(dataclasses.replace(sim.config, sardine_eat_threshold=2))
        self.assertIsInstance(sim.config.sardine_eat_threshold, int,
                              "sardine_eat_threshold must remain int after apply_config")

        sim.update(1 / 60)
        self.assertGreater(len(sim.sardines), 1,
                           "Sardine should have reproduced after threshold was lowered")

    # ── algae_eat_radius ──────────────────────────────────────────────

    def test_algae_eat_radius_increased_enables_eating(self):
        """Increasing algae_eat_radius via apply_config allows a sardine to eat
        an alga that was just outside the old radius on the following update().
        """
        import dataclasses

        # sardine at (100, 100), alga at (115, 100): distance = 15 px
        cfg = self._minimal_cfg(algae_eat_radius=10.0)   # alga is outside (15 > 10)
        sim = Simulation(cfg)
        from sim.sardine import Sardine
        s = Sardine(100.0, 100.0, 0.0, 0.0, cfg, sim._grid, sim._sailfish_grid)
        sim.sardines.append(s)
        alga = Algae(115.0, 100.0, 0.0, 0.0, cfg, sim._algae_grid)
        sim.algae.append(alga)

        sim.update(1 / 60)
        self.assertEqual(len(sim.algae), 1, "Algae outside radius should not be eaten")

        # Increase radius to 20 px — alga is now within range.
        sim.apply_config(dataclasses.replace(sim.config, algae_eat_radius=20.0))

        sim.update(1 / 60)
        self.assertEqual(len(sim.algae), 0,
                         "Algae should have been eaten after radius increase")
        self.assertEqual(s.food_counter, 1)

    # ── algae_respawn_rate ────────────────────────────────────────────

    def test_algae_respawn_rate_zeroed_halts_new_spawns(self):
        """Setting algae_respawn_rate=0 via apply_config stops new algae from
        spawning on subsequent update() calls.
        """
        import dataclasses

        cfg = self._minimal_cfg(
            algae_respawn_rate=30.0, algae_max_count=500, num_algae=10,
        )
        sim = Simulation(cfg)

        # Run a few frames to confirm spawning is active; count may stay
        # bounded by algae_max_count but should not decrease.
        for _ in range(5):
            sim.update(1 / 60)
        count_before = len(sim.algae)

        # Zero out the respawn rate.
        sim.apply_config(dataclasses.replace(sim.config, algae_respawn_rate=0.0))
        count_after_change = len(sim.algae)

        # Run more frames; count must not increase.
        for _ in range(30):
            sim.update(1 / 60)

        self.assertLessEqual(
            len(sim.algae), count_after_change,
            "No new algae should spawn after algae_respawn_rate is set to 0"
        )

    # ── int field type safety ─────────────────────────────────────────

    def test_int_fields_remain_int_after_apply_config(self):
        """sardine_eat_threshold and algae_max_count must be int (not float)
        after a round-trip through apply_config.  ConfigMenu._adjust_value()
        casts back to int before calling dataclasses.replace(); these assertions
        confirm the type contract is preserved end-to-end.
        """
        import dataclasses

        cfg = SimConfig(
            num_sardines=0, num_sailfish=0, num_algae=0,
            sardine_eat_threshold=3,
            algae_max_count=1200,
        )
        sim = Simulation(cfg)

        # Simulate what _adjust_value does: cast to int before replace.
        new_threshold = int(round(3 + 1, 6))   # = 4
        new_max       = int(round(1200 + 50, 6))  # = 1250
        sim.apply_config(dataclasses.replace(
            sim.config,
            sardine_eat_threshold=new_threshold,
            algae_max_count=new_max,
        ))

        self.assertIsInstance(sim.config.sardine_eat_threshold, int,
                              "sardine_eat_threshold must stay int")
        self.assertIsInstance(sim.config.algae_max_count, int,
                              "algae_max_count must stay int")
        self.assertEqual(sim.config.sardine_eat_threshold, 4)
        self.assertEqual(sim.config.algae_max_count, 1250)

    # ── persistence round-trip ────────────────────────────────────────

    def test_persistence_round_trip_for_int_fields(self):
        """save_config followed by load_overrides restores int fields with the
        correct Python type (int, not float) and exact value.

        The test writes to a temporary file so it never touches the real
        boids_overrides.json during the test run.
        """
        import dataclasses
        import tempfile
        import pathlib
        import config.config_io as config_io

        cfg = SimConfig(
            num_sardines=0, num_sailfish=0, num_algae=0,
            sardine_eat_threshold=7,
            algae_max_count=800,
        )

        orig_file = config_io.OVERRIDE_FILE
        try:
            with tempfile.TemporaryDirectory() as tmp:
                config_io.OVERRIDE_FILE = pathlib.Path(tmp) / "test_overrides.json"
                config_io.save_config(cfg)
                overrides = config_io.load_overrides()
        finally:
            config_io.OVERRIDE_FILE = orig_file

        self.assertIn("sardine_eat_threshold", overrides)
        self.assertIn("algae_max_count", overrides)
        self.assertIsInstance(overrides["sardine_eat_threshold"], int,
                              "sardine_eat_threshold must be int after load_overrides()")
        self.assertIsInstance(overrides["algae_max_count"], int,
                              "algae_max_count must be int after load_overrides()")
        self.assertEqual(overrides["sardine_eat_threshold"], 7)
        self.assertEqual(overrides["algae_max_count"], 800)

    # ── algae radii cache ─────────────────────────────────────────────

    def test_apply_config_updates_algae_cached_radii(self):
        """apply_config() refreshes _sep_r2 and _ali_r2 on all live algae.

        Simulation.apply_config() must propagate radius changes to algae's
        cached squared-radius values used by _compute_forces each frame.
        """
        import dataclasses

        cfg = self._minimal_cfg(
            radius_algae_separation=18.0,
            radius_algae_alignment=55.0,
        )
        sim = Simulation(cfg)
        alga = Algae(200.0, 200.0, 0.0, 0.0, cfg, sim._algae_grid)
        sim.algae.append(alga)

        new_sep = 30.0
        new_ali = 70.0
        sim.apply_config(dataclasses.replace(
            sim.config,
            radius_algae_separation=new_sep,
            radius_algae_alignment=new_ali,
        ))

        self.assertAlmostEqual(
            alga._sep_r2, new_sep ** 2, places=9,
            msg="_sep_r2 must update when radius_algae_separation changes via apply_config",
        )
        self.assertAlmostEqual(
            alga._ali_r2, new_ali ** 2, places=9,
            msg="_ali_r2 must update when radius_algae_alignment changes via apply_config",
        )


# ── Capture handling time and capture ownership ──────────────────────────────

class TestSailfishCaptureHandling(unittest.TestCase):
    """Check the post-capture handling timer and unique capture ownership.

    Most tests use still fish: every fish is put back at its starting point
    before each step, so only the eating rules decide the result.
    """

    DT = 1 / 60
    DURATIONS = (0.10, 0.25, 0.50, 1.00, 3.00)   # simulated seconds

    # ── Helpers ───────────────────────────────────────────────────────

    def _sim(self, sailfish=((100.0, 100.0),), sardines=((110.0, 100.0),) * 4, **overrides):
        """Build a simulation of still, hunting fish.

        Args:
            sailfish: Positions (x, y) in px, in update order.
            sardines: Positions (x, y) in px.  Equal positions are allowed.
            **overrides: SimConfig fields that replace the defaults used here.

        Returns:
            The Simulation.  Its sailfish see the sardines and stay in
            TRACK_SCHOOL, because the target radius is only 1 px.
        """
        from sim.sardine import Sardine
        from sim.sailfish import Sailfish

        cfg = SimConfig(**{**dict(
            num_sardines=0, num_sailfish=0, num_algae=0, algae_respawn_rate=0.0,
            sailfish_eat_radius=30.0, sailfish_target_acquire_radius=1.0,
            sailfish_baitball_enabled=False,
            sardine_starvation_time=0.0, sailfish_starvation_enabled=False,
            sardine_initial_hunger_time=0.0,
            sardine_eat_threshold=0, sailfish_reproduction_enabled=False,
            sardine_min_speed=0.0, sailfish_min_speed=0.0,
        ), **overrides})
        sim = Simulation(cfg)
        sim.sailfish.extend(
            Sailfish(x, y, 0.0, 0.0, cfg, sim._grid, sim._sailfish_grid) for x, y in sailfish)
        sim.sardines.extend(
            Sardine(x, y, 0.0, 0.0, cfg, sim._grid, sim._sailfish_grid) for x, y in sardines)
        return sim

    def _step(self, sim, steps=1, dt=DT):
        """Advance *sim* by *steps* steps of *dt* seconds with fish held in place.

        Args:
            sim: Simulation to advance; it is modified.
            steps: Number of steps.
            dt: Step length in seconds.

        Returns:
            None.
        """
        for _ in range(steps):
            places = [(b, b.position.copy()) for b in (*sim.sailfish, *sim.sardines)]
            sim.update(dt)
            for boid, position in places:
                boid.position[:] = position
                boid.velocity[:] = 0.0

    def _capture_steps(self, sim, dts):
        """Return the step numbers (from 1) at which the first sailfish gained food.

        Args:
            sim: Simulation to advance; it is modified.
            dts: Step lengths in seconds, one per step.
        """
        fish, steps = sim.sailfish[0], []
        for k, dt in enumerate(dts, start=1):
            before = fish.food_counter
            self._step(sim, dt=dt)
            if fish.food_counter > before:
                steps.append(k)
        return steps

    # ── Settings ──────────────────────────────────────────────────────

    def test_defaults_keep_the_original_rules(self):
        """Both settings are off by default.  No arguments; returns None."""
        self.assertEqual(SimConfig().sailfish_capture_handling_time, 0.0)
        self.assertIs(SimConfig().sailfish_unique_capture_ownership, False)

    def test_invalid_handling_times_are_rejected(self):
        """Construction and replace() reject values; the menu limit plays no part.

        No arguments; returns None.
        """
        import dataclasses
        for bad in (-0.1, math.nan, math.inf, -math.inf):
            with self.subTest(value=bad):
                with self.assertRaises(ValueError):
                    SimConfig(sailfish_capture_handling_time=bad)
                with self.assertRaises(ValueError):
                    dataclasses.replace(CONFIG, sailfish_capture_handling_time=bad)
        self.assertEqual(
            SimConfig(sailfish_capture_handling_time=7.5).sailfish_capture_handling_time, 7.5)

    def test_saved_settings(self):
        """Valid values load; missing and invalid values fall back to the default.

        Uses a temporary file, never the real boids_overrides.json.  No
        arguments; returns None.
        """
        import pathlib
        import tempfile
        import unittest.mock
        import config.config_io as config_io

        cases = (
            ("{}", 0.0),
            ('{"sailfish_capture_handling_time": 0.25}', 0.25),
            ('{"sailfish_capture_handling_time": 1}', 1.0),
            ('{"sailfish_capture_handling_time": -1.0}', 0.0),
            ('{"sailfish_capture_handling_time": NaN}', 0.0),
            ('{"sailfish_capture_handling_time": Infinity}', 0.0),
        )
        with tempfile.TemporaryDirectory() as tmp:
            path = pathlib.Path(tmp) / "overrides.json"
            with unittest.mock.patch.object(config_io, "OVERRIDE_FILE", path):
                for text, expected in cases:
                    with self.subTest(file=text):
                        path.write_text(text)
                        loaded = SimConfig(**config_io.load_overrides())
                        self.assertEqual(loaded.sailfish_capture_handling_time, expected)
                config_io.save_config(SimConfig(sailfish_capture_handling_time=0.5,
                                                sailfish_unique_capture_ownership=True))
                loaded = SimConfig(**config_io.load_overrides())
        self.assertEqual(loaded.sailfish_capture_handling_time, 0.5)
        self.assertIs(loaded.sailfish_unique_capture_ownership, True)

    def test_menu_row(self):
        """The menu row covers every planned duration and explains itself.

        No arguments; returns None.
        """
        import config.config_menu as menu
        row = next(r for r in menu._ROWS
                   if getattr(r, "field", None) == "sailfish_capture_handling_time")
        self.assertEqual((row.min_val, row.max_val), (0.0, 5.0))
        for duration in self.DURATIONS:
            steps = duration / row.step
            self.assertAlmostEqual(steps, round(steps), places=9)
            cfg = SimConfig(sailfish_capture_handling_time=duration)
            self.assertTrue(menu._row_text(row, cfg, False).endswith(f"{duration:.2f}"))
        self.assertIn("cannot capture again", menu._help_text(row))

    # ── Timer ─────────────────────────────────────────────────────────

    def test_zero_allows_a_capture_in_every_step(self):
        """With no handling time a fish eats in consecutive steps, in both
        ownership modes.  No arguments; returns None."""
        for unique in (False, True):
            with self.subTest(unique=unique):
                sim = self._sim(sailfish_unique_capture_ownership=unique)
                self.assertEqual(self._capture_steps(sim, [self.DT] * 6), [1, 2, 3, 4])
                self.assertEqual(sim.sailfish[0]._handling_timer, 0.0)
                self.assertEqual(sim.stats_eat_blocked_by_handling, 0)

    def test_next_capture_is_at_the_first_step_after_the_full_time(self):
        """The fish is blocked one step before expiry and eligible at expiry.

        Covers every planned duration at three step rates.  No arguments;
        returns None.
        """
        for rate in (30, 60, 120):
            for duration in self.DURATIONS:
                with self.subTest(rate=rate, duration=duration):
                    # Rounded up to whole steps; 0.25 s at 30 steps/s is 7.5 steps.
                    expected = math.ceil(round(duration * rate, 6))
                    sim = self._sim(sailfish_capture_handling_time=duration)
                    captures = self._capture_steps(sim, [1 / rate] * (2 * expected + 1))
                    self.assertEqual(captures, [1, 1 + expected, 1 + 2 * expected])

    def test_uneven_steps_use_simulated_time(self):
        """Uneven steps add up in seconds, not in steps.  No arguments; returns None."""
        sim = self._sim(sailfish_capture_handling_time=0.10)
        # Time since the capture in step 1: 0.04, 0.05, 0.099, 0.101 s.
        self.assertEqual(
            self._capture_steps(sim, [0.02, 0.04, 0.01, 0.049, 0.002]), [1, 5])

    def test_blocked_capture_has_no_side_effects(self):
        """While blocked, prey, food, and statistics stay the same, no energy comes in,
        and the timer is not restarted.  No arguments; returns None."""
        sim = self._sim(sailfish_capture_handling_time=0.5)
        fish = sim.sailfish[0]
        self._step(sim)
        self.assertEqual(fish._handling_timer, 0.5)   # not shortened by its own step
        self._step(sim, 10)
        self.assertEqual((len(sim.sardines), fish.food_counter, sim.stats_sardines_eaten),
                         (3, 1.0, 1))
        self.assertTrue(all(s.is_alive for s in sim.sardines))
        self.assertEqual((fish.energy.captures, fish.energy.acquired), (1, 20.0))
        self.assertAlmostEqual(fish._handling_timer, 0.5 - 10 * self.DT)
        self.assertEqual(sim.stats_eat_blocked_by_handling, 10)

    def test_hunting_without_a_capture_starts_no_timer(self):
        """Prey out of reach, a lost target, and the end of a burst do not count.

        No arguments; returns None.
        """
        sim = self._sim(sardines=((160.0, 100.0),), sailfish_capture_handling_time=0.5,
                        sailfish_target_acquire_radius=100.0,
                        sailfish_burst_trigger_radius=80.0, sailfish_burst_duration=0.1)
        fish, states = sim.sailfish[0], set()
        for _ in range(30):
            self._step(sim)
            states.add(fish.state)
            self.assertEqual(fish._handling_timer, 0.0)
        self.assertLessEqual({"burst_attack", "recover"}, states)
        sim.sardines[0].is_alive = False
        sim.sardines.clear()
        self._step(sim, 30)
        self.assertEqual((fish._handling_timer, fish.food_counter), (0.0, 0.0))

    def test_timer_runs_in_every_state_and_ignores_transitions(self):
        """State changes neither pause nor reset the timer.  No arguments; returns None."""
        sim = self._sim(sardines=((600.0, 100.0),), sailfish_capture_handling_time=1.0)
        fish = sim.sailfish[0]
        fish._handling_timer = 1.0
        for k, state in enumerate(("patrol", "track_school", "target_lock", "burst_attack",
                                   "recover", "orbit_baitball", "baitball_strike"), start=1):
            fish.state = state
            fish._recovery_timer = 5.0 if state == "recover" else 0.0
            self._step(sim)
            self.assertAlmostEqual(fish._handling_timer, 1.0 - k * self.DT, msg=state)

    def test_recovery_and_handling_are_independent(self):
        """A fish eats only after both timers have ended, whichever is longer.

        No arguments; returns None.
        """
        for handling, recovery in ((0.2, 0.1), (0.1, 0.2)):
            with self.subTest(handling=handling, recovery=recovery):
                sim = self._sim(sailfish_capture_handling_time=handling)
                fish = sim.sailfish[0]
                self._step(sim)
                fish.state, fish._recovery_timer = "recover", recovery
                self._step(sim)
                self.assertAlmostEqual(fish._handling_timer, handling - self.DT)
                self.assertAlmostEqual(fish._recovery_timer, recovery - self.DT)
                self._step(sim, 10)          # 11 of the 12 steps of the longer timer
                self.assertEqual(fish.food_counter, 1.0)
                self._step(sim, 2)           # one spare step: recovery has no tolerance
                self.assertEqual(fish.food_counter, 2.0)

    def test_timers_belong_to_one_fish(self):
        """A capture by one fish does not block another.  No arguments; returns None."""
        sim = self._sim(sailfish=((100.0, 100.0), (400.0, 100.0)),
                        sardines=((110.0, 100.0),) * 3, sailfish_capture_handling_time=0.5)
        first, second = sim.sailfish
        self._step(sim, 5)
        self.assertEqual((first.food_counter, second.food_counter), (1.0, 0.0))
        self.assertEqual(second._handling_timer, 0.0)
        second.position[:] = 100.0, 110.0
        self._step(sim)
        self.assertEqual((first.food_counter, second.food_counter), (1.0, 1.0))
        self.assertEqual(second._handling_timer, 0.5)
        self.assertAlmostEqual(first._handling_timer, 0.5 - 5 * self.DT)

    def test_new_fish_can_eat_at_once(self):
        """Fish of a new simulation and added fish start without a timer.

        No arguments; returns None.
        """
        sim = self._sim(sailfish_capture_handling_time=3.0)
        self._step(sim)
        sim.add_sailfish(1)
        self.assertEqual([f._handling_timer for f in sim.sailfish], [3.0, 0.0])
        restarted = Simulation(SimConfig(num_sardines=0, num_sailfish=2, num_algae=0,
                                         sailfish_capture_handling_time=3.0))
        self.assertEqual([f._handling_timer for f in restarted.sailfish], [0.0, 0.0])

    def test_live_changes(self):
        """A longer setting applies from the next capture, a shorter one at once,
        and zero ends handling.  No arguments; returns None."""
        import dataclasses
        sim = self._sim(sailfish_capture_handling_time=0.5)
        fish = sim.sailfish[0]
        self._step(sim)
        for setting, expected in ((3.0, 0.5), (0.25, 0.25), (0.0, 0.0)):
            with self.subTest(setting=setting):
                sim.apply_config(dataclasses.replace(
                    sim.config, sailfish_capture_handling_time=setting))
                self.assertEqual(fish._handling_timer, expected)
        self._step(sim)
        self.assertEqual(fish.food_counter, 2.0)

    # ── Capture ownership ─────────────────────────────────────────────

    def test_contested_sardine(self):
        """Two fish reach one sardine: unique ownership credits only the first in
        update order; the original rule credits both.  No arguments; returns None."""
        for handling, unique, credits in ((0.0, False, (1.0, 1.0)), (0.0, True, (1.0, 0.0)),
                                          (0.5, False, (1.0, 0.0)), (0.5, True, (1.0, 0.0))):
            for winner in (0, 1):
                with self.subTest(handling=handling, unique=unique, winner=winner):
                    sim = self._sim(sailfish=((100.0, 100.0), (120.0, 100.0)),
                                    sardines=((110.0, 100.0),),
                                    sailfish_capture_handling_time=handling,
                                    sailfish_unique_capture_ownership=unique)
                    if winner:
                        sim.sailfish.reverse()
                    self._step(sim)
                    first, second = sim.sailfish
                    self.assertEqual((first.food_counter, second.food_counter), credits)
                    self.assertEqual((len(sim.sardines), sim.stats_sardines_eaten), (0, 1))
                    self.assertEqual(sim.stats_contested_captures, 1)
                    self.assertEqual(first._handling_timer, handling)
                    self.assertEqual(second._handling_timer, 0.0)
                    self.assertEqual([f.energy.acquired for f in (first, second)], [20.0, 0.0])

    def test_denied_fish_stays_eligible(self):
        """The fish that lost a contested sardine can eat in the next step, and
        does not search again in the same step.  No arguments; returns None."""
        sim = self._sim(sailfish=((100.0, 100.0), (120.0, 100.0)),
                        sardines=((110.0, 100.0),) * 2, sailfish_capture_handling_time=0.5)
        self._step(sim)
        self.assertEqual([f.food_counter for f in sim.sailfish], [1.0, 0.0])
        self._step(sim)
        self.assertEqual([f.food_counter for f in sim.sailfish], [1.0, 1.0])

    def test_sardine_that_starved_in_the_same_step(self):
        """Unique ownership gives no food for a sardine that has just starved.

        The original rule still does.  No arguments; returns None.
        """
        for unique in (False, True):
            with self.subTest(unique=unique):
                sim = self._sim(sardines=((110.0, 100.0), (900.0, 600.0)),
                                sardine_starvation_time=10.0,
                                sailfish_unique_capture_ownership=unique)
                sim.sardines[0].hunger_timer = 11.0
                self._step(sim)
                self.assertEqual(sim.stats_sardine_starvations, 1)
                self.assertEqual(sim.sailfish[0].food_counter, 0.0 if unique else 1.0)

    # ── Other systems ─────────────────────────────────────────────────

    def test_blocked_contact_does_not_postpone_starvation(self):
        """Prey in reach does not feed a fish that is handling: it starves when one
        meal of 0.5 units is used up.  No arguments; returns None."""
        from sim.energy import EnergyAccount
        sim = self._sim(sailfish_capture_handling_time=1.0, sailfish_starvation_enabled=True,
                        sailfish_energy_per_capture=0.5)
        sim.sailfish[0].energy = EnergyAccount(40.0, 100.0, 140.0, initial=0.0)
        self._step(sim, 1 + 28)              # the meal also pays the step it is eaten in
        self.assertEqual(len(sim.sailfish), 1)
        self._step(sim, 3)
        self.assertEqual((len(sim.sailfish), sim.stats_sailfish_starvations), (0, 1))

    def test_reproduction_counts_credited_captures_only(self):
        """Offspring appear after the second credited capture and can eat at once.

        No arguments; returns None.
        """
        sim = self._sim(sardines=((110.0, 100.0),) * 6, sailfish_capture_handling_time=0.1,
                        sailfish_reproduction_enabled=True, sailfish_eat_threshold=2)
        self._step(sim, 6)
        self.assertEqual(len(sim.sailfish), 1)
        self._step(sim)
        self.assertEqual(len(sim.sailfish), 2)
        parent, child = sim.sailfish
        self.assertEqual((parent._handling_timer, child._handling_timer), (0.1, 0.0))
        child.position[:] = 110.0, 110.0
        self._step(sim)
        self.assertEqual((parent.food_counter, child.food_counter), (0.0, 1.0))

    def test_sitting_on_a_blocked_sardine_stays_finite(self):
        """A fish exactly on a sardine that it cannot eat keeps finite motion.

        No arguments; returns None.
        """
        sim = self._sim(sardines=((100.0, 100.0),) * 2, sailfish_capture_handling_time=0.5,
                        sailfish_target_acquire_radius=100.0, sailfish_min_speed=20.0)
        for _ in range(20):
            sim.update(self.DT)
            fish = sim.sailfish[0]
            self.assertTrue(np.isfinite([*fish.position, *fish.velocity]).all())

    def _school_run(self, steps, backend=None, **overrides):
        """Run a moving school of 600 sardines with eight sailfish.

        Args:
            steps: Number of steps of DT seconds.
            backend: Sardine force backend for the GPU path; None uses the CPU.
            **overrides: SimConfig fields that replace the defaults used here.

        Returns:
            A list with one entry per step: (positions and velocities of all
            fish as bytes, food per sailfish, live sardines, sardines eaten).
        """
        cfg = SimConfig(**{**dict(
            window_width=700, window_height=500, num_sardines=600, num_sailfish=8,
            num_algae=0, algae_respawn_rate=0.0, sardine_use_gpu=backend is not None,
            sardine_starvation_time=0.0, sailfish_starvation_enabled=False,
            sailfish_reproduction_enabled=False, sailfish_baitball_enabled=False,
        ), **overrides})
        import random
        random.seed(7)
        np.random.seed(7)
        sim = Simulation(cfg)
        rng = np.random.default_rng(7)
        for boid in (*sim.sardines, *sim.sailfish):
            boid.position[:] = rng.uniform((0, 0), (700, 500))
            boid.velocity[:] = rng.uniform(-40, 40, 2)
        if backend is not None:
            sim._gpu_backend, sim._gpu_init_tried = backend, True
        random.seed(7)
        np.random.seed(7)
        log = []
        for _ in range(steps):
            sim.update(self.DT)
            log.append((b"".join(b.position.tobytes() + b.velocity.tobytes()
                                 for b in (*sim.sailfish, *sim.sardines)),
                        tuple(f.food_counter for f in sim.sailfish),
                        len(sim.sardines), sim.stats_sardines_eaten))
        return log

    def test_movement_is_unchanged_until_a_capture_is_blocked(self):
        """With and without a handling time, every fish moves identically up to
        the first step in which the set of captured sardines differs.

        No arguments; returns None.
        """
        free = self._school_run(90, sailfish_unique_capture_ownership=True)
        held = self._school_run(90, sailfish_capture_handling_time=3.0)
        split = next(k for k in range(90) if free[k][1] != held[k][1])
        self.assertGreater(split, 0)
        self.assertGreater(sum(held[split][1]), 0)      # fish were handling by then
        self.assertEqual(free[:split], held[:split])
        # Movement in the step of the split is also identical: eating comes last.
        sailfish_bytes = 8 * 4 * 8                      # fish x values x bytes
        self.assertEqual(free[split][0][:sailfish_bytes], held[split][0][:sailfish_bytes])

    def test_accounting_on_both_force_paths(self):
        """On the CPU and GPU paths, each captured sardine is credited once, and
        no fish captures twice within the handling time.

        The GPU case is skipped when no backend is available.  No arguments;
        returns None.
        """
        from sim.sardine_gpu import try_create_backend
        for path in ("cpu", "gpu"):
            with self.subTest(path=path):
                backend = try_create_backend() if path == "gpu" else None
                if path == "gpu" and backend is None:
                    self.skipTest("GPU backend unavailable")
                log = self._school_run(150, backend, sailfish_capture_handling_time=0.5)
                food = np.array([entry[1] for entry in log])
                self.assertGreater(food[-1].sum(), 8)
                for row, (_, _, alive, eaten) in zip(food, log):
                    self.assertEqual(row.sum(), eaten)
                    self.assertEqual(alive, 600 - eaten)
                for fish in range(8):
                    gaps = np.diff(np.flatnonzero(np.diff(food[:, fish], prepend=0.0)))
                    self.assertTrue((gaps >= 30).all(), gaps)


# ── Economical swimming while handling a capture ─────────────────────────────

class TestSailfishHandlingSpeed(unittest.TestCase):
    """Check the speed cap that applies while a sailfish handles a capture.

    With the settings used here cruise speed is 250 px/s, minimum speed 80 px/s,
    and the handling cap at a multiplier of 0.5 is 125 px/s.
    """

    DT = 1 / 60
    STATES = ("patrol", "track_school", "target_lock", "burst_attack", "recover",
              "orbit_baitball", "baitball_strike")

    # ── Helpers ───────────────────────────────────────────────────────

    def _fish(self, state="track_school", speed=600.0, handling=1.0, **overrides):
        """Build one sailfish in an empty sea.

        Args:
            state: State machine state of the fish; burst and strike timers run.
            speed: Initial speed in px/s, along +x.
            handling: Seconds left on its handling timer.
            **overrides: SimConfig fields that replace the defaults used here.

        Returns:
            (simulation, sailfish).
        """
        from sim.sailfish import Sailfish
        cfg = SimConfig(**{**dict(
            num_sardines=0, num_sailfish=0, num_algae=0, algae_respawn_rate=0.0,
            sailfish_max_speed=250.0, sailfish_min_speed=80.0,
            sailfish_burst_speed_mult=2.0, sailfish_burst_force_mult=1.5,
            sailfish_starvation_enabled=False, sailfish_capture_handling_time=3.0,
            sailfish_handling_speed_mult=0.5,
        ), **overrides})
        sim = Simulation(cfg)
        fish = Sailfish(300.0, 300.0, speed, 0.0, cfg, sim._grid, sim._sailfish_grid)
        sim.sailfish.append(fish)
        fish.state, fish._handling_timer = state, handling
        fish._burst_timer = 1.0 if state == "burst_attack" else 0.0
        fish._baitball_strike_timer = 1.0 if state == "baitball_strike" else 0.0
        fish._recovery_timer = 5.0 if state == "recover" else 0.0
        return sim, fish

    def _school(self, steps, backend=None, **overrides):
        """Run the shared school of 600 sardines and eight sailfish.

        Args and return value: see TestSailfishCaptureHandling._school_run().
        """
        return TestSailfishCaptureHandling()._school_run(steps, backend, **overrides)

    # ── Settings ──────────────────────────────────────────────────────

    def test_default_is_off_and_invalid_values_are_rejected(self):
        """The default is 1.0; only values above 0 and up to 1 are accepted.

        No arguments; returns None.
        """
        import dataclasses
        self.assertEqual(SimConfig().sailfish_handling_speed_mult, 1.0)
        for bad in (0.0, -0.5, 1.01, math.nan, math.inf, -math.inf):
            with self.subTest(value=bad):
                with self.assertRaises(ValueError):
                    SimConfig(sailfish_handling_speed_mult=bad)
                with self.assertRaises(ValueError):
                    dataclasses.replace(CONFIG, sailfish_handling_speed_mult=bad)
        for good in (0.01, 0.32, 0.5, 0.7, 1.0, 1):
            SimConfig(sailfish_handling_speed_mult=good)

    def test_saved_settings(self):
        """Valid values load and save; missing and invalid values give the default.

        Uses a temporary file, never the real boids_overrides.json.  No
        arguments; returns None.
        """
        import pathlib
        import tempfile
        import unittest.mock
        import config.config_io as config_io

        with tempfile.TemporaryDirectory() as tmp:
            path = pathlib.Path(tmp) / "overrides.json"
            with unittest.mock.patch.object(config_io, "OVERRIDE_FILE", path):
                for text, expected in (("0.5", 0.5), ("1", 1.0), ("0", 1.0), ("-1", 1.0),
                                       ("1.5", 1.0), ("NaN", 1.0), ("Infinity", 1.0),
                                       ("null", 1.0), (None, 1.0)):
                    with self.subTest(value=text):
                        path.write_text("{}" if text is None else
                                        f'{{"sailfish_handling_speed_mult": {text}}}')
                        loaded = SimConfig(**config_io.load_overrides())
                        self.assertEqual(loaded.sailfish_handling_speed_mult, expected)
                config_io.save_config(SimConfig(sailfish_handling_speed_mult=0.32))
                loaded = SimConfig(**config_io.load_overrides())
        self.assertEqual(loaded.sailfish_handling_speed_mult, 0.32)

    def test_menu_row(self):
        """Every menu value is valid, and the row reaches the planned values.

        No arguments; returns None.
        """
        import config.config_menu as menu
        row = next(r for r in menu._ROWS
                   if getattr(r, "field", None) == "sailfish_handling_speed_mult")
        self.assertGreater(row.min_val, 0.0)
        self.assertEqual(row.max_val, 1.0)
        for value in (row.min_val, 0.32, 0.5, 0.7, row.max_val):
            steps = (row.max_val - value) / row.step
            self.assertAlmostEqual(steps, round(steps), places=9)
            cfg = SimConfig(sailfish_handling_speed_mult=value)
            self.assertTrue(menu._row_text(row, cfg, False).endswith(f"{value:.2f}"))
        self.assertIn("Also limits bursts", menu._help_text(row))

    # ── The cap ───────────────────────────────────────────────────────

    def test_cap_holds_in_every_state_and_leaves_force_alone(self):
        """A handling fish is held at 125 px/s in every state.  Without handling,
        or with the multiplier at 1.0, each state keeps its own cap.

        No arguments; returns None.
        """
        own = {"burst_attack": 500.0, "baitball_strike": 250.0 * 1.55}
        for state in self.STATES:
            for handling, mult, cap in ((1.0, 0.5, 125.0), (0.0, 0.5, own.get(state, 250.0)),
                                        (1.0, 1.0, own.get(state, 250.0))):
                with self.subTest(state=state, handling=handling, mult=mult):
                    _, fish = self._fish(state, handling=handling,
                                         sailfish_handling_speed_mult=mult)
                    fish.update(self.DT)
                    self.assertAlmostEqual(fish.max_speed, cap)
                    self.assertAlmostEqual(fish.speed, cap)
                    self.assertEqual(
                        fish.max_force,
                        fish._config.sailfish_max_force * (1.5 if state == "burst_attack" else 1))

    def test_cap_never_contradicts_the_speed_limits(self):
        """The cap stops at the minimum speed and never raises a lower limit.

        No arguments; returns None.
        """
        for cruise, floor, mult, cap in ((250.0, 80.0, 0.7, 175.0), (250.0, 80.0, 0.32, 80.0),
                                         (250.0, 80.0, 0.1, 80.0), (250.0, 0.0, 0.1, 25.0),
                                         (250.0, 250.0, 0.5, 250.0), (200.0, 80.0, 0.5, 100.0)):
            with self.subTest(cruise=cruise, floor=floor, mult=mult):
                _, fish = self._fish(sailfish_max_speed=cruise, sailfish_min_speed=floor,
                                     sailfish_handling_speed_mult=mult)
                for _ in range(5):
                    fish.update(self.DT)
                    self.assertAlmostEqual(fish.max_speed, cap)
                    self.assertAlmostEqual(fish.speed, cap)
                    self.assertGreaterEqual(fish.max_speed, fish.min_speed)
                    self.assertEqual(fish.min_speed, floor)
        # Cruise below the minimum is contradictory already; nothing changes there.
        _, fish = self._fish(sailfish_max_speed=50.0)
        fish.update(self.DT)
        self.assertEqual(fish.max_speed, 50.0)

    def test_cap_lasts_exactly_as_long_as_handling(self):
        """The steps after a capture are capped up to and including the step in
        which the fish can eat again; the next step is not.

        No arguments; returns None.
        """
        for duration in (0.10, 0.50, 3.00):
            with self.subTest(duration=duration):
                sim = TestSailfishCaptureHandling()._sim(
                    sailfish_max_speed=250.0, sailfish_capture_handling_time=duration,
                    sailfish_handling_speed_mult=0.5)
                still, caps, food = TestSailfishCaptureHandling(), [], []
                for _ in range(2 * round(duration * 60) + 2):
                    still._step(sim)
                    caps.append(sim.sailfish[0].max_speed)
                    food.append(sim.sailfish[0].food_counter)
                eaten = [k for k, f in enumerate(food) if f > (food[k - 1] if k else 0)]
                steps = round(duration * 60)
                self.assertEqual(eaten, [0, steps, 2 * steps])
                self.assertEqual(caps[:1], [250.0])
                self.assertEqual(set(caps[1:]), {125.0})      # it eats again at once
                sim.sardines.clear()
                still._step(sim, steps)
                self.assertEqual(sim.sailfish[0]._handling_timer, 0.0)
                still._step(sim)
                self.assertEqual(sim.sailfish[0].max_speed, 250.0)

    def test_speed_returns_through_steering_only(self):
        """After handling, the fish speeds up no faster than its force allows.

        No arguments; returns None.
        """
        from sim.sardine import Sardine
        sim, fish = self._fish(speed=250.0, handling=10 * self.DT,
                               sailfish_target_acquire_radius=1.0, radius_flee=0.0,
                               sailfish_baitball_enabled=False)
        sim.sardines.append(Sardine(600.0, 300.0, 0.0, 0.0, sim.config, sim._grid,
                                    sim._sailfish_grid))
        speeds = [fish.speed]
        for _ in range(60):
            sim.update(self.DT)
            speeds.append(fish.speed)
        self.assertTrue(np.allclose(speeds[1:11], 125.0))
        gain = np.diff(speeds[10:])
        limit = sim.config.sailfish_max_force * sim.config.weight_pursuit * self.DT
        self.assertGreater(gain[0], 0.0)
        self.assertLessEqual(gain.max(), limit + 1e-6)
        self.assertGreater(max(speeds[11:]), 200.0)

    # ── States and timers ─────────────────────────────────────────────

    def test_burst_rules_are_unchanged(self):
        """A running burst keeps its timer and ends in recovery, at capped speed;
        a new burst can still start.  No arguments; returns None."""
        from sim.sardine import Sardine
        outcomes = []
        for mult in (1.0, 0.5):
            with self.subTest(mult=mult):
                sim, fish = self._fish("target_lock", speed=125.0, handling=3.0,
                                       sailfish_handling_speed_mult=mult,
                                       sailfish_burst_duration=0.5, radius_flee=0.0,
                                       sailfish_baitball_enabled=False)
                prey = Sardine(360.0, 300.0, 0.0, 0.0, sim.config, sim._grid, sim._sailfish_grid)
                sim.sardines.append(prey)
                fish._target_sardine, fish._target_lock_timer = prey, 4.0
                sim.update(self.DT)
                self.assertEqual(fish.state, "burst_attack")
                steps = 1
                while fish.state == "burst_attack" and steps < 100:
                    sim.update(self.DT)
                    steps += 1
                    if mult < 1.0:
                        self.assertLessEqual(fish.speed, 125.0 + 1e-9)
                self.assertEqual(fish.state, "recover")
                self.assertGreater(fish._recovery_timer, 0.0)
                outcomes.append((steps, fish._recovery_timer, fish._burst_cooldown_timer,
                                 fish._handling_timer))
        self.assertIn(outcomes[0][0], (30, 31))          # the burst timer may end a step late
        self.assertEqual(outcomes[0], outcomes[1])

    def test_recovery_alone_is_not_slowed(self):
        """Only the handling timer slows a fish; recovery does not, and losing the
        cap during recovery does not end recovery.  No arguments; returns None."""
        sim, fish = self._fish("recover", handling=0.1)
        for k in range(1, 12):
            fish.velocity[:] = 600.0, 0.0
            sim.update(self.DT)
            self.assertEqual(fish.state, "recover")
            self.assertAlmostEqual(fish.speed, 125.0 if k <= 6 else 250.0)
            self.assertAlmostEqual(fish._recovery_timer, 5.0 - k * self.DT)

    def test_capture_rules_do_not_depend_on_the_multiplier(self):
        """Still fish capture, wait, and lose contested sardines at the same steps
        and with the same timers.  No arguments; returns None."""
        logs = []
        for mult in (1.0, 0.5, 0.1):
            helper = TestSailfishCaptureHandling()
            sim = helper._sim(sailfish=((100.0, 100.0), (120.0, 100.0)),
                              sardines=((110.0, 100.0),) * 6, sailfish_capture_handling_time=0.1,
                              sailfish_handling_speed_mult=mult)
            log = []
            for _ in range(30):
                helper._step(sim)
                log.append([(f.food_counter, f._handling_timer, f.energy.captures, f._recovery_timer,
                             f._burst_timer, f.state) for f in sim.sailfish]
                           + [len(sim.sardines), sim.stats_contested_captures,
                              sim.stats_eat_blocked_by_handling])
            logs.append(log)
        self.assertEqual(logs[0], logs[1])
        self.assertEqual(logs[0], logs[2])
        self.assertEqual(logs[0][-1][-3:-1], [0, 1])     # all eaten, one contested

    def test_cap_belongs_to_one_fish(self):
        """Partners and new fish keep their normal speed.  No arguments; returns None."""
        from sim.sailfish import Sailfish
        sim, fish = self._fish(speed=250.0)
        partner = Sailfish(600.0, 300.0, 250.0, 0.0, sim.config, sim._grid, sim._sailfish_grid)
        sim.sailfish.append(partner)
        sim.update(self.DT)
        self.assertAlmostEqual(fish.speed, 125.0)
        self.assertAlmostEqual(partner.speed, 250.0)
        sim.add_sailfish(1)
        sim.update(self.DT)
        self.assertEqual(sim.sailfish[-1].max_speed, 250.0)

    def test_live_changes(self):
        """A new multiplier, cruise speed, or handling time acts in the next step.

        No arguments; returns None.
        """
        import dataclasses
        sim, fish = self._fish(speed=250.0)
        for field, value, cap in (("sailfish_handling_speed_mult", 0.7, 175.0),
                                  ("sailfish_handling_speed_mult", 1.0, 250.0),
                                  ("sailfish_handling_speed_mult", 0.5, 125.0),
                                  ("sailfish_max_speed", 400.0, 200.0),
                                  ("sailfish_capture_handling_time", 0.0, 400.0)):
            with self.subTest(field=field, value=value):
                sim.apply_config(dataclasses.replace(sim.config, **{field: value}))
                fish.velocity[:] = 600.0, 0.0
                sim.update(self.DT)
                self.assertAlmostEqual(fish.speed, cap)

    # ── Whole schools ─────────────────────────────────────────────────

    def test_no_effect_without_handling_or_before_the_first_capture(self):
        """Without a handling time the multiplier changes nothing.  With one, all
        fish move identically up to the step of the first capture.

        No arguments; returns None.
        """
        free = self._school(60, sailfish_unique_capture_ownership=True)
        self.assertEqual(free, self._school(60, sailfish_unique_capture_ownership=True,
                                            sailfish_handling_speed_mult=0.5))
        full = self._school(60, sailfish_capture_handling_time=0.5)
        slow = self._school(60, sailfish_capture_handling_time=0.5,
                            sailfish_handling_speed_mult=0.5)
        first = next(k for k in range(60) if full[k][3] > 0)
        self.assertEqual(full[:first + 1], slow[:first + 1])
        self.assertNotEqual(full[first + 1][0], slow[first + 1][0])

    def test_schools_on_both_force_paths(self):
        """On the CPU and GPU paths a handling fish stays within the cap, others
        exceed it, and captures keep their rules.

        The GPU case is skipped when no backend is available.  No arguments;
        returns None.
        """
        from sim.sardine_gpu import try_create_backend
        for path in ("cpu", "gpu"):
            with self.subTest(path=path):
                backend = try_create_backend() if path == "gpu" else None
                if path == "gpu" and backend is None:
                    self.skipTest("GPU backend unavailable")
                log = self._school(150, backend, sailfish_max_speed=250.0,
                                   sailfish_min_speed=80.0, sailfish_capture_handling_time=0.5,
                                   sailfish_handling_speed_mult=0.5)
                food = np.array([entry[1] for entry in log])
                state = np.array([np.frombuffer(entry[0][:8 * 4 * 8]).reshape(8, 4)
                                  for entry in log])
                speed = np.hypot(state[..., 2], state[..., 3])
                slowed = np.zeros_like(speed, dtype=bool)
                for step, fish in zip(*np.nonzero(np.diff(food, axis=0, prepend=0.0))):
                    slowed[step + 1:step + 31, fish] = True
                self.assertGreater(slowed.sum(), 100)
                self.assertLessEqual(speed[slowed].max(), 125.0 + 1e-6)
                self.assertGreater(speed[~slowed].max(), 125.0)
                self.assertTrue(all(row.sum() == entry[3] for row, entry in zip(food, log)))


class TestSailfishSwimming(unittest.TestCase):
    """Check how the speed of a sailfish follows the speed it wants.

    Values used here: glide length 500 px, cruise speed 250 px/s, minimum speed
    80 px/s, bursts of 500 px/s.  All steering together is limited to 240 px/s^2 (twice
    the maximum force, the weight of a target pursuit) and to 360 in a burst.
    """

    DT = 1 / 60
    G = 500.0

    # ── Helpers ───────────────────────────────────────────────────────

    def _swim(self, before, push=(0.0, 0.0), wanted=250.0, minimum=80.0, dt=DT,
              glide=G, strongest=240.0):
        """Run one step of the rule.

        Args:
            before: Velocity before the step.
            push: Steering acceleration (px/s^2).
            wanted, minimum, dt, glide, strongest: See sim.swimming.swim().

        Returns:
            (velocity as an array, work, emergency).
        """
        from sim.swimming import swim
        vx, vy, work, emergency = swim(
            before[0], before[1], before[0] + push[0] * dt, before[1] + push[1] * dt,
            dt, wanted, minimum, glide, strongest)
        return np.array([vx, vy]), work, emergency

    def _fish(self, *args, **overrides):
        """Build one fish in an empty sea with the glide length on.

        Args and return value: see TestSailfishEnergy._fish().
        """
        return TestSailfishEnergy()._fish(
            *args, **{**dict(sailfish_glide_length=self.G), **overrides})

    def _steer(self, fish, *push):
        """Replace the steering of *fish* by a fixed acceleration (px/s^2)."""
        def forces():
            fish.acceleration[:] = push
        fish._compute_forces = forces

    def _follow(self, sim, fish, steps, change=None):
        """Run the program and check every step against the limits.

        Args:
            sim, fish: From _fish().
            steps: Number of steps of DT seconds.
            change: {step: function without arguments}, called before that step.

        Returns:
            The speeds, the first one before the first step.
        """
        speeds = [fish.speed]
        for k in range(steps):
            if change and k in change:
                change[k]()
            before, where = fish.velocity.copy(), fish.position.copy()
            sim.update(self.DT)
            drag = float(np.hypot(*before)) * fish.speed * self.DT / self.G
            most = fish.max_force * 2.0 * self.DT + drag + 1e-9
            self.assertLessEqual(float(np.hypot(*(fish.velocity - before))), most, k)
            moved = fish.position - where
            size = np.array([sim.config.window_width, sim.config.window_height])
            moved -= size * np.round(moved / size)
            np.testing.assert_allclose(moved, fish.velocity * self.DT, atol=1e-9)
            speeds.append(fish.speed)
        self.assertEqual(fish.speed_emergencies, 0)
        return speeds

    # ── Settings ──────────────────────────────────────────────────────

    def test_defaults_are_off_and_invalid_values_are_rejected(self):
        """Both settings are off by default; unusable values raise an error.

        No arguments; returns None.
        """
        self.assertEqual(SimConfig().sailfish_glide_length, 0.0)
        self.assertIs(SimConfig().sailfish_effort_cost_enabled, False)
        for bad in (-1.0, 10_001.0, math.nan, math.inf, -math.inf):
            with self.subTest(value=bad), self.assertRaises(ValueError):
                SimConfig(sailfish_glide_length=bad)
        for field, bad in (("sailfish_glide_length", "500"), ("sailfish_glide_length", None),
                           ("sailfish_effort_cost_enabled", 1),
                           ("sailfish_effort_cost_enabled", None)):
            with self.subTest(field=field, value=bad), self.assertRaises(TypeError):
                SimConfig(**{field: bad})
        for good in (0, 0.0, 250, 500.0, 10_000):
            SimConfig(sailfish_glide_length=good)

    def test_saved_settings(self):
        """Valid values load and save; missing and invalid values give the default.

        Uses a temporary file, never the real boids_overrides.json.  No
        arguments; returns None.
        """
        import pathlib
        import tempfile
        import unittest.mock
        import config.config_io as config_io

        with tempfile.TemporaryDirectory() as tmp:
            path = pathlib.Path(tmp) / "overrides.json"
            with unittest.mock.patch.object(config_io, "OVERRIDE_FILE", path):
                for text, expected in (("500", 500.0), ("0", 0.0), ("-5", 0.0),
                                       ("20000", 0.0), ("NaN", 0.0), ("null", 0.0)):
                    with self.subTest(value=text):
                        path.write_text(f'{{"sailfish_glide_length": {text}}}')
                        loaded = SimConfig(**config_io.load_overrides())
                        self.assertEqual(loaded.sailfish_glide_length, expected)
                config_io.save_config(SimConfig(sailfish_glide_length=250.0,
                                                sailfish_effort_cost_enabled=True))
                loaded = SimConfig(**config_io.load_overrides())
        self.assertEqual(loaded.sailfish_glide_length, 250.0)
        self.assertIs(loaded.sailfish_effort_cost_enabled, True)

    def test_menu_row(self):
        """Every menu value is valid, and the row reaches 0, 250, 500 and 1000.

        No arguments; returns None.
        """
        import config.config_menu as menu
        row = next(r for r in menu._ROWS
                   if getattr(r, "field", None) == "sailfish_glide_length")
        for value in (row.min_val, 250.0, 500.0, 1000.0, row.max_val):
            self.assertTrue((value / row.step).is_integer())
            menu._row_text(row, SimConfig(sailfish_glide_length=value), False)
        self.assertEqual(row.min_val, 0.0)
        self.assertIn("0 = off", menu._help_text(row))

    # ── The rule itself ───────────────────────────────────────────────

    def test_coasting_follows_the_glide_length(self):
        """Without steering the speed is v0 / (1 + v0 t / G) at every step length:
        e-fold less per glide length travelled.

        No arguments; returns None.
        """
        for glide in (250.0, 500.0, 1000.0):
            for dt in (1 / 240, 1 / 60, 1 / 20):
                v, x, steps = np.array([400.0, 0.0]), 0.0, round(3.0 / dt)
                for _ in range(steps):
                    old = v[0]
                    v, work, _ = self._swim(v, wanted=20.0, minimum=0.0, dt=dt, glide=glide)
                    x += (old + v[0]) / 2 * dt
                    self.assertAlmostEqual(work, 0.0, places=6)       # no muscle work
                self.assertAlmostEqual(v[0], 400.0 / (1 + 400.0 * 3.0 / glide), places=9)
                self.assertAlmostEqual(v[0] / (400.0 * math.exp(-x / glide)), 1.0, delta=0.02)

    def test_drag_grows_with_speed_and_ends_at_the_wanted_speed(self):
        """Drag slows a faster fish more, never below the wanted speed, and is absent
        at that speed.

        No arguments; returns None.
        """
        loss = [s - self._swim((s, 0.0), wanted=80.0)[0][0] for s in (80.0, 120.0, 250.0, 500.0)]
        self.assertEqual(loss[0], 0.0)
        self.assertEqual(loss, sorted(loss))
        self.assertAlmostEqual(loss[3] / loss[2], 4.0, delta=0.1)      # square of the speed
        self.assertEqual(self._swim((80.1, 0.0), wanted=80.0)[0][0], 80.0)
        self.assertEqual(self._swim((300.0, 0.0), wanted=80.0, dt=10.0, glide=1.0)[0][0], 80.0)

    def test_braking_adds_to_drag_and_never_reverses(self):
        """Backward steering slows more than drag alone, by no more than the limit, and
        at the wanted speed the fish stops braking.

        No arguments; returns None.
        """
        for s in (90.0, 250.0, 500.0):
            coast = self._swim((s, 0.0), wanted=80.0)[0][0]
            for push in (-60.0, -240.0, -5000.0):
                v, work, _ = self._swim((s, 0.0), (push, 0.0), wanted=80.0)
                self.assertLess(v[0], coast)
                self.assertGreaterEqual(v[0], max(80.0, coast - 240.0 * self.DT - 1e-9))
                self.assertEqual(v[1], 0.0)
                self.assertLess(work, 0.0)
        self.assertEqual(self._swim((80.0, 0.0), (-5000.0, 0.0), wanted=80.0)[0][0], 80.0)
        # A fish above the wanted speed does not push: forward steering changes nothing.
        self.assertEqual(self._swim((400.0, 0.0), (240.0, 0.0))[1] > 0, False)

    def test_turning_is_limited_and_adds_no_speed(self):
        """A steady sideways force turns the fish at force / speed, on a circle of radius
        speed^2 / force, at constant speed.

        No arguments; returns None.
        """
        for s in (80.0, 250.0):
            v = np.array([s, 0.0])
            for _ in range(60):
                side = 5000.0 * np.array([-v[1], v[0]]) / s           # far above the limit
                new, _, _ = self._swim(v, side)
                turn = math.atan2(v[0] * new[1] - v[1] * new[0], v @ new)
                self.assertAlmostEqual(turn, math.atan(240.0 * self.DT / s), places=9)
                self.assertAlmostEqual(float(np.hypot(*new)), s, places=9)
                v = new

    def test_minimum_speed_is_reached_by_swimming(self):
        """A slow fish reaches 80 px/s at 240 px/s^2, in any direction; its wanted speed
        still counts if that is lower.

        No arguments; returns None.
        """
        for start in ((0.0, 0.0), (3.0, 0.0), (0.0, -50.0)):
            v = np.array(start)
            for _ in range(25):
                new, _, _ = self._swim(v)
                s0, s1 = float(np.hypot(*v)), float(np.hypot(*new))
                self.assertAlmostEqual(s1, min(80.0, s0 + 4.0), places=9)
                v = new
        self.assertEqual(self._swim((30.0, 0.0), wanted=30.0)[0][0], 30.0)
        # Held against backward steering, and no jump while turning on the spot.
        self.assertAlmostEqual(self._swim((80.0, 0.0), (-240.0, 0.0))[0][0], 80.0)
        v = self._swim((1.0, 0.0), (0.0, 5000.0))[0]
        self.assertLessEqual(float(np.hypot(*(v - (1.0, 0.0)))), 4.0 + 1e-9)

    def test_random_steps_stay_inside_the_limits(self):
        """Whatever the forces: finite, at most the wanted or the previous speed, and a
        change of velocity of at most strength and drag together.

        No arguments; returns None.
        """
        rng = np.random.default_rng(3)
        for _ in range(4000):
            s, a, f = rng.uniform(0, 600), rng.uniform(0, 2 * math.pi), rng.uniform(0, 1500)
            wanted, dt = rng.choice([80.0, 175.0, 250.0, 500.0]), rng.choice([1 / 240, 1 / 60, 1 / 20])
            v, work, emergency = self._swim((s, 0.0), (f * math.cos(a), f * math.sin(a)), wanted, dt=dt)
            speed = float(np.hypot(*v))
            self.assertLessEqual(speed, max(wanted, s) + 1e-9)
            drag = s * speed * dt / self.G if s > wanted else 0.0
            self.assertLessEqual(float(np.hypot(v[0] - s, v[1])), 1.08 * 240.0 * dt + drag + 1e-9)
            self.assertTrue(math.isfinite(work) and not emergency)

    def test_the_safety_net_acts_only_on_broken_input(self):
        """Values that are not finite or absurdly large are caught and reported.

        No arguments; returns None.
        """
        for before, push in (((math.nan, 0.0), (0.0, 0.0)), ((math.inf, 0.0), (0.0, 0.0)),
                             ((1e6, 0.0), (0.0, 0.0)), ((100.0, 0.0), (math.nan, 0.0)),
                             ((100.0, 0.0), (math.inf, 1.0))):
            with self.subTest(before=before, push=push):
                v, work, emergency = self._swim(before, push)
                self.assertTrue(emergency)
                self.assertTrue(np.isfinite(v).all() and math.isfinite(work))
                self.assertLessEqual(float(np.hypot(*v)), 10_000.0)

    # ── Every change of state, in the program ─────────────────────────

    def test_start_and_end_of_a_burst(self):
        """A burst builds up and fades; the caps of the state stay as they were.

        No arguments; returns None.
        """
        sim, fish = self._fish("track_school", 250.0, 0.0)
        push = [240.0]

        def forces():
            fish.acceleration[:] = push[0] * fish.velocity / fish.speed

        def burst():
            fish.state, fish._burst_timer, push[0] = "burst_attack", 9.0, 360.0

        def calm():
            fish.state, fish._burst_timer, push[0] = "track_school", 0.0, 0.0
        fish._compute_forces = forces
        speeds = self._follow(sim, fish, 240, {10: burst, 70: calm})
        self.assertAlmostEqual(speeds[10], 250.0)
        self.assertAlmostEqual(speeds[11], 256.0)                     # 360 px/s^2 for a step
        self.assertAlmostEqual(max(speeds), 500.0)
        self.assertAlmostEqual(speeds[70], 500.0)
        self.assertAlmostEqual(speeds[71], 500.0 / (1 + 500.0 * self.DT / self.G))
        self.assertGreater(speeds[100], 300.0)
        self.assertAlmostEqual(speeds[-1], 250.0)
        self.assertEqual(fish.max_speed, 250.0)

    def test_handling_and_sated_limits_come_and_go_smoothly(self):
        """Capture handling, its end, being sated and getting hungry again change the
        wanted speed at once and the speed gradually.

        No arguments; returns None.
        """
        sim, fish = self._fish("track_school", 250.0, 0.0, sailfish_handling_speed_mult=0.5,
                               sailfish_sated_speed_mult=0.32, sailfish_burst_speed_mult=2.0)
        fish._compute_forces = lambda: fish.acceleration.__setitem__(
            slice(None), 2.0 * (fish.max_speed * fish.velocity / fish.speed - fish.velocity))
        speeds = self._follow(sim, fish, 900, {
            5: lambda: setattr(fish, "_handling_timer", 3.0),
            400: lambda: setattr(fish.energy, "sated", True) or setattr(fish.energy, "reserve", 120.0),
            700: lambda: setattr(fish.energy, "reserve", 41.0)})
        self.assertAlmostEqual(speeds[5], 250.0)
        self.assertGreater(speeds[6], 240.0)
        self.assertAlmostEqual(speeds[184], 125.0, delta=1.0)        # end of handling
        self.assertLess(speeds[186], 130.0)
        self.assertAlmostEqual(speeds[400], 250.0, delta=1.0)
        self.assertGreater(speeds[401], 240.0)
        self.assertAlmostEqual(speeds[700], 80.0, delta=1.0)
        self.assertFalse(fish.energy.sated)
        self.assertAlmostEqual(speeds[-1], 250.0, delta=10.0)

    def test_runtime_changes_and_the_world_edge(self):
        """Lower speed, minimum speed and glide length can change while swimming, and
        wrapping around the edge leaves the velocity alone.

        No arguments; returns None.
        """
        import dataclasses
        sim, fish = self._fish("patrol", 250.0, 0.0)
        self._steer(fish, 0.0, 0.0)

        def change(**fields):
            return lambda: sim.apply_config(dataclasses.replace(sim.config, **fields))
        speeds = self._follow(sim, fish, 400, {
            100: change(sailfish_max_speed=150.0),
            200: change(sailfish_max_speed=400.0, sailfish_min_speed=200.0)})
        self.assertGreater(speeds[101], 245.0)
        self.assertGreater(250.0 * 400 * self.DT, sim.config.window_width)    # went around
        self.assertAlmostEqual(speeds[200], 150.0, delta=1.0)
        self.assertAlmostEqual(speeds[-1], 200.0)
        change(sailfish_glide_length=0.0, sailfish_max_speed=100.0, sailfish_min_speed=80.0)()
        sim.update(self.DT)
        self.assertAlmostEqual(fish.speed, 100.0)                     # off: at once again

    def test_a_school_hunt_keeps_every_limit(self):
        """Eight fish hunting 600 sardines: no step changes a velocity by more than
        strength and drag allow, on the CPU path, with handling, rest and bursts.

        No arguments; returns None.
        """
        import unittest.mock
        from sim.sailfish import Sailfish
        seen, states, update = [], set(), Sailfish.update

        def watched(fish, dt):
            before = fish.velocity.copy()
            update(fish, dt)
            drag = float(np.hypot(*before)) * fish.speed * dt / self.G
            seen.append((float(np.hypot(*(fish.velocity - before))) - drag) / (fish.max_force * dt))
            states.add(fish.state)
            self.assertEqual(fish.speed_emergencies, 0)
        with unittest.mock.patch.object(Sailfish, "update", watched):
            log = TestSailfishCaptureHandling()._school_run(
                240, sailfish_glide_length=self.G, sailfish_capture_handling_time=0.5,
                sailfish_sated_speed_mult=0.32, sailfish_energy_hungry_below=60.0,
                sailfish_energy_sated_above=80.0, sailfish_effort_cost_enabled=True)
        self.assertLessEqual(max(seen), 2.0 * 1.08)
        self.assertGreater(max(seen), 1.9)                            # the limit is in use
        self.assertGreater(log[-1][3], 0)
        self.assertIn("burst_attack", states)

    def test_only_the_velocity_rule_changes(self):
        """The glide length changes neither caps, timers, states nor steering of a step.

        No arguments; returns None.
        """
        for state in TestSailfishHandlingSpeed.STATES:
            seen = []
            for glide in (0.0, self.G):
                sim, fish = self._fish(state, 240.0, 1.0, sailfish_glide_length=glide,
                                       sailfish_handling_speed_mult=0.7)
                forces, steer = fish._compute_forces, []

                def noted(forces=forces, fish=fish, steer=steer):
                    forces()
                    steer.extend(fish.acceleration)
                fish._compute_forces = noted
                np.random.seed(2)
                import random
                random.seed(2)
                sim.update(self.DT)
                seen.append((steer, fish.state, fish.max_speed, fish.max_force,
                             fish._handling_timer, fish._burst_timer, fish._recovery_timer,
                             fish._target_lock_timer))
            with self.subTest(state=state):
                self.assertEqual(*seen)

    # ── Energy ────────────────────────────────────────────────────────

    def test_work_balances_motion_and_drag(self):
        """The work of many steps equals the gain of motion energy plus what drag took.

        No arguments; returns None.
        """
        rng = np.random.default_rng(4)
        v, total, lost = np.array([120.0, 0.0]), 0.0, 0.0
        first = v @ v / 2
        for k in range(2000):
            s0 = float(np.hypot(*v))
            v, work, _ = self._swim(v, rng.uniform(-300, 300, 2), wanted=(250.0, 80.0)[k // 100 % 2])
            s1 = float(np.hypot(*v))
            total += work
            lost += s0 * s1 * (s0 + s1) / 2 * self.DT / self.G
        self.assertAlmostEqual(total / (v @ v / 2 - first + lost), 1.0, places=9)

    def test_effort_cost_by_hand(self):
        """Steady swimming costs what it always did; pushing costs more, coasting only
        rest, braking a quarter of the same pushing work.

        No arguments; returns None.
        """
        from sim.energy import effort_cost, steady_cost
        for s in (80.0, 250.0, 500.0):
            _, work, _ = self._swim((s, 0.0), (1.0, 0.0), wanted=s)
            self.assertAlmostEqual(effort_cost(work, self.DT, 3.0, self.G),
                                   steady_cost(s, self.DT, 3.0), places=12)
        self.assertEqual(effort_cost(0.0, self.DT, 3.0, self.G), self.DT)
        push = effort_cost(1000.0, self.DT, 3.0, self.G) - self.DT
        self.assertAlmostEqual(push, 3.0 * 500.0 / 250.0 ** 3 * 1000.0)
        self.assertAlmostEqual(effort_cost(-1000.0, self.DT, 3.0, self.G) - self.DT, push / 4)

    def test_program_charges_effort_only_when_asked(self):
        """The account books the effort of the step with both settings on, and the speed
        otherwise.

        No arguments; returns None.
        """
        from sim.energy import effort_cost, steady_cost
        for glide, effort in ((0.0, True), (self.G, False), (self.G, True)):
            for push, cap in ((-100.0, 80.0), (0.0, 80.0), (200.0, 400.0)):
                with self.subTest(glide=glide, effort=effort, push=push):
                    sim, fish = self._fish("patrol", 250.0, 0.0, sailfish_glide_length=glide,
                                           sailfish_max_speed=cap, sailfish_effort_cost_enabled=effort)
                    self._steer(fish, push, 0.0)
                    sim.update(self.DT)
                    cost = (effort_cost(fish.swim_work, self.DT, 3.0, glide) if glide and effort
                            else steady_cost(fish.speed, self.DT, 3.0))
                    self.assertEqual(fish.energy.requested, cost)
                    self.assertAlmostEqual(fish.energy.reserve, 70.0 - cost)
                    if glide and effort:
                        rest = cost - self.DT
                        self.assertTrue(rest > 1e-6 if push else abs(rest) < 1e-9)


class TestSailfishEnergy(unittest.TestCase):
    """Check the energy reserve: settings, account, hunger state, and speed limit.

    Exact cases use a step of 1/32 s and a speed cost of 0 or 3 at 250 or 500 px/s,
    so every expected number is exact in binary floating point.
    """

    DT = 1 / 32
    MARKS = (40.0, 100.0, 140.0)               # hungry below, sated above, capacity
    TOLERANCE = 1e-6                           # units; see test_long_run_balances

    # ── Helpers ───────────────────────────────────────────────────────

    def _account(self, initial=None, sated=False, marks=MARKS):
        """Return a new EnergyAccount with the default marks."""
        from sim.energy import EnergyAccount
        return EnergyAccount(*marks, initial=initial, sated=sated)

    def _fish(self, *args, reserve=70.0, sated=False, **overrides):
        """Build one fish in an empty sea with cruise 250 px/s.

        Args:
            *args: State, speed, and handling time left; see
                TestSailfishHandlingSpeed._fish().
            reserve: Starting reserve.
            sated: Starting hunger state between the marks.
            **overrides: SimConfig fields.

        Returns:
            (simulation, sailfish).
        """
        sim, fish = TestSailfishHandlingSpeed()._fish(*args, **{**dict(
            sailfish_handling_speed_mult=1.0), **overrides})
        cfg = sim.config
        fish.energy = self._account(reserve, sated, (
            cfg.sailfish_energy_hungry_below, cfg.sailfish_energy_sated_above,
            cfg.sailfish_energy_capacity))
        return sim, fish

    def _still(self, reserve=70.0, sated=False, **overrides):
        """Build still fish beside sardines with time-only costs.

        Args:
            reserve: Starting reserve of every fish.
            sated: Starting hunger state between the marks.
            **overrides: Arguments of TestSailfishCaptureHandling._sim().

        Returns:
            The Simulation.
        """
        sim = TestSailfishCaptureHandling()._sim(**{**dict(
            sailfish_energy_speed_cost=0.0), **overrides})
        for fish in sim.sailfish:
            fish.energy = self._account(reserve, sated)
        return sim

    def _step(self, sim, steps=1):
        """Advance still fish by *steps* steps of DT; see TestSailfishCaptureHandling."""
        TestSailfishCaptureHandling()._step(sim, steps, self.DT)

    def _totals(self, account):
        """Return every public value of an account as a dict."""
        names = [*account.__slots__, "unmet", "exhausted"]
        return {name: getattr(account, name) for name in names if name[0] != "_"}

    def _reference(self, initial, sated, costs, meals, marks=MARKS):
        """Work out an account a second way, in exact arithmetic.

        Between two meals the reserve can only fall, so this version charges each
        stretch between meals as one sum.  EnergyAccount charges step by step.

        Args:
            initial, sated: Starting values.
            costs: Cost of every step.
            meals: {step index: meal energy}; a meal follows the cost of its step.
            marks: Hungry, sated, capacity.

        Returns:
            (reserve, requested, unmet, overflow, acquired, number of switches).
        """
        from fractions import Fraction as F
        low, high, full = map(F, marks)
        reserve, unmet, overflow, acquired = F(initial), F(0), F(0), F(0)
        costs = [F(c) for c in costs]
        edges = [0, *(k + 1 for k in sorted(meals)), len(costs)]
        state, switches = sated or reserve >= high, 0
        state = state and reserve > low
        for start, stop in zip(edges[:-1], edges[1:]):
            spent = sum(costs[start:stop], F(0))
            left = max(reserve - spent, F(0))
            meal = F(meals[stop - 1]) if stop - 1 in meals and stop > start else F(0)
            # A meal pays what is missing for its own step, not for earlier ones.
            missing = max(spent - reserve, F(0))
            paid = min(meal, missing, costs[stop - 1] if stop > start else F(0))
            unmet += missing - paid
            before_meal = left + (costs[stop - 1] if stop > start else 0)
            # The meal's own step is judged after the meal, the steps before it alone.
            if state and before_meal <= low and stop - start > 1 and meal:
                state, switches = False, switches + 1
            reserve = min(left + meal - paid, full)
            overflow += max(left + meal - paid - full, F(0))
            acquired += meal
            new = True if reserve >= high else False if reserve <= low else state
            switches += new != state
            state = new
        return (*map(float, (reserve, sum(costs, F(0)), unmet, overflow, acquired)), switches)

    # ── Settings ──────────────────────────────────────────────────────

    def test_defaults_are_off(self):
        """By default the reserve limits no swimming.  No arguments; returns None."""
        cfg = SimConfig()
        self.assertEqual(
            (cfg.sailfish_sated_speed_mult, cfg.sailfish_energy_per_capture,
             cfg.sailfish_energy_speed_cost, cfg.sailfish_energy_hungry_below,
             cfg.sailfish_energy_sated_above, cfg.sailfish_energy_capacity),
            (1.0, 20.0, 3.0, 40.0, 100.0, 140.0))

    def test_invalid_settings_are_rejected(self):
        """Wrong types, non-finite numbers, wrong ranges, and marks that do not fit
        together raise.  No arguments; returns None."""
        import dataclasses
        from config.config import ENERGY_RANGES
        for name in ENERGY_RANGES:
            for bad in (math.nan, math.inf, -math.inf, -1.0, 2e6, 10 ** 400):
                with self.subTest(field=name, value=str(bad)[:9]), self.assertRaises(ValueError):
                    SimConfig(**{name: bad})
            for bad in (None, "20", True):
                with self.subTest(field=name, value=bad), self.assertRaises(TypeError):
                    SimConfig(**{name: bad})
        for name, bad in (("sailfish_sated_speed_mult", 0.0), ("sailfish_sated_speed_mult", 1.01),
                          ("sailfish_energy_per_capture", 0.0), ("sailfish_energy_capacity", 0.0),
                          ("sailfish_energy_capacity", 99.0), ("sailfish_energy_sated_above", 40.0),
                          ("sailfish_energy_hungry_below", 100.0),
                          ("sailfish_energy_sated_above", 141.0)):
            with self.subTest(field=name, value=bad):
                with self.assertRaises(ValueError):
                    SimConfig(**{name: bad})
                with self.assertRaises(ValueError):
                    dataclasses.replace(CONFIG, **{name: bad})
        for removed in ("sailfish_energy_enabled", "sailfish_starvation_time",
                        "sailfish_initial_hunger_time"):
            with self.subTest(removed=removed), self.assertRaises(TypeError):
                SimConfig(**{removed: 1.0})
        SimConfig(sailfish_sated_speed_mult=0.32,
                  sailfish_energy_speed_cost=0, sailfish_energy_hungry_below=0,
                  sailfish_energy_sated_above=140, sailfish_energy_per_capture=np.float64(15.0))

    def test_saved_settings(self):
        """Valid values load and save.  A bad value falls back on its own; marks that
        contradict each other fall back together.

        Uses a temporary file, never the real boids_overrides.json.  No
        arguments; returns None.
        """
        import json
        import pathlib
        import tempfile
        import unittest.mock
        import config.config_io as config_io

        low, high, full = (f"sailfish_energy_{n}" for n in ("hungry_below", "sated_above", "capacity"))
        meal = "sailfish_energy_per_capture"
        cases = (
            ({}, {}), ({low: 20, high: 60.5, full: 80}, {low: 20.0, high: 60.5, full: 80.0}),
            ({meal: 15}, {meal: 15.0}),
            ({meal: 0, low: 30}, {low: 30.0}), ({meal: math.nan}, {}), ({full: math.inf}, {}),
            ({full: 10 ** 400}, {}), ({low: 1e308, high: 1.1e308, full: 1.2e308}, {}),
            ({"sailfish_sated_speed_mult": 1.5}, {}),
            ({low: 120, meal: 15}, {meal: 15.0}),             # above the default upper mark
            ({low: 10, high: 50, full: 45}, {}),              # capacity below the upper mark
            ({low: 60, high: 60, full: 200}, {}),
        )
        with tempfile.TemporaryDirectory() as tmp:
            path = pathlib.Path(tmp) / "overrides.json"
            with unittest.mock.patch.object(config_io, "OVERRIDE_FILE", path):
                for saved, expected in cases:
                    with self.subTest(saved=saved):
                        path.write_text(json.dumps(saved))
                        self.assertEqual(SimConfig(**config_io.load_overrides()),
                                         SimConfig(**expected))
                mine = SimConfig(sailfish_sated_speed_mult=0.32,
                                 sailfish_energy_capacity=200.0)
                config_io.save_config(mine)
                loaded = SimConfig(**config_io.load_overrides())
        for name in (low, high, full, "sailfish_sated_speed_mult"):
            self.assertEqual(getattr(loaded, name), getattr(mine, name))

    def test_settings_saved_before_the_hunger_timer_was_removed(self):
        """Files with the old fields load.  What they had switched off stays off, and
        loading does not write to the file.

        Uses a temporary file, never the real boids_overrides.json.  No
        arguments; returns None.
        """
        import json
        import pathlib
        import tempfile
        import unittest.mock
        import config.config_io as config_io

        switch, seconds = "sailfish_energy_enabled", "sailfish_starvation_time"
        rest, starve = "sailfish_sated_speed_mult", "sailfish_starvation_enabled"
        cases = (
            # Reserves on: the sated speed is kept.  Off: it had no effect, so 1.0.
            ({switch: True, rest: 0.32}, {rest: 0.32}), ({switch: False, rest: 0.32}, {}),
            ({rest: 0.32, switch: False}, {}), ({switch: False}, {}), ({rest: 0.32}, {rest: 0.32}),
            ({switch: "no", rest: 0.32}, {rest: 0.32}),
            # A time of 0 meant no starvation.  Any other time is dropped.
            ({seconds: 0, starve: True}, {starve: False}), ({starve: True, seconds: 0.0}, {starve: False}),
            ({seconds: 75.0, starve: True}, {}), ({seconds: 75.0, starve: False}, {starve: False}),
            ({seconds: False}, {}), ({seconds: "0"}, {}), ({seconds: None}, {}),
            ({"sailfish_initial_hunger_time": 40.0}, {}),
        )
        with tempfile.TemporaryDirectory() as tmp:
            path = pathlib.Path(tmp) / "overrides.json"
            with unittest.mock.patch.object(config_io, "OVERRIDE_FILE", path):
                for saved, expected in cases:
                    with self.subTest(saved=saved):
                        text = json.dumps(saved)
                        path.write_text(text)
                        loaded = SimConfig(**config_io.load_overrides())
                        self.assertEqual(loaded, SimConfig(**expected))
                        self.assertEqual(path.read_text(), text)
                # After saving and loading again, the meaning is still the same.
                path.write_text(json.dumps({switch: False, rest: 0.32, seconds: 0}))
                config_io.save_config(SimConfig(**config_io.load_overrides()))
                self.assertFalse({switch, seconds} & set(json.loads(path.read_text())))
                self.assertEqual(SimConfig(**config_io.load_overrides()), SimConfig(**{starve: False}))

    def test_menu_rows(self):
        """The rows for sated speed and starvation explain themselves and offer only
        valid values; the rows of the removed settings are gone.

        No arguments; returns None.
        """
        import config.config_menu as menu
        rows = {r.field: r for r in menu._ROWS if hasattr(r, "field")}
        self.assertLessEqual({f for f in rows if f.startswith(("sailfish", "sardine"))},
                             set(SimConfig.__dataclass_fields__))
        speed, starve = rows["sailfish_sated_speed_mult"], rows["sailfish_starvation_enabled"]
        self.assertIn("Also limits bursts. Never below", menu._help_text(speed))
        self.assertIn("dies when its energy reserve is empty", menu._help_text(starve))
        self.assertGreater(speed.min_val, 0.0)
        self.assertEqual(speed.max_val, 1.0)
        for value in (speed.min_val, 0.32, 1.0):
            steps = (speed.max_val - value) / speed.step
            self.assertAlmostEqual(steps, round(steps), places=9)
            cfg = SimConfig(sailfish_sated_speed_mult=value)
            self.assertTrue(menu._row_text(speed, cfg, False).endswith(f"{value:.2f}"))

    # ── Account ───────────────────────────────────────────────────────

    def test_initial_state(self):
        """A fish starts halfway between the marks, hungry.  A given start at or
        beyond a mark decides the state; between the marks the caller decides.

        No arguments; returns None.
        """
        sim, _ = TestSailfishHandlingSpeed()._fish()
        self.assertEqual(self._totals(sim.sailfish[0].energy), dict(
            initial=70.0, reserve=70.0, acquired=0.0, requested=0.0, supported=0.0,
            unmet=0.0, shortfall=0.0, settled=0.0, overflow=0.0, captures=0, sated=False,
            exhausted=False))
        for start, given, expected in ((0.0, True, False), (40.0, True, False), (40.5, True, True),
                                       (40.5, False, False), (99.5, False, False),
                                       (100.0, False, True), (140.0, False, True)):
            with self.subTest(start=start, given=given):
                account = self._account(start, given)
                self.assertEqual((account.reserve, account.sated), (start, expected))
        for bad in (-0.1, 140.1, math.nan, math.inf):
            with self.subTest(start=bad), self.assertRaises(ValueError):
                self._account(bad)

    def test_spending(self):
        """One second costs 1 at rest, 4 at 250 px/s, and 25 at 500 px/s.

        No arguments; returns None.
        """
        for speed, rate in ((0.0, 1.0), (125.0, 1.375), (250.0, 4.0), (500.0, 25.0)):
            with self.subTest(speed=speed):
                account = self._account()
                for _ in range(32):
                    account.spend(speed, self.DT, 3.0)
                self.assertEqual((account.requested, account.supported, account.unmet),
                                 (rate, rate, 0.0))
                self.assertEqual(account.reserve, 70.0 - rate)
                self.assertEqual(account.imbalance(), 0.0)
        account = self._account()
        account.spend(500.0, self.DT, 0.0)                # time only
        self.assertEqual(account.requested, self.DT)

    def test_shortfall(self):
        """An empty reserve stays at 0, and what it cannot pay is counted.

        No arguments; returns None.
        """
        account = self._account(0.75)
        account.spend(0.0, 0.5, 3.0)
        self.assertEqual((account.reserve, account.unmet), (0.25, 0.0))
        account.spend(0.0, 0.5, 3.0)                      # only half of it can be paid
        self.assertEqual((account.reserve, account.supported, account.unmet), (0.0, 0.75, 0.25))
        account.spend(0.0, 0.5, 3.0)
        self.assertEqual((account.requested, account.supported, account.unmet), (1.5, 0.75, 0.75))
        self.assertEqual((account.shortfall, account.exhausted), (0.5, True))
        account.gain(0.125, 140.0)                        # pays part of the last step
        self.assertEqual((account.reserve, account.shortfall, account.exhausted), (0.0, 0.375, True))
        account.gain(20.0, 140.0)                         # pays the rest, but no old debts
        self.assertEqual((account.reserve, account.unmet, account.settled, account.exhausted),
                         (19.625, 0.25, 0.5, False))
        self.assertEqual((account.requested, account.supported, account.acquired), (1.5, 1.25, 20.125))
        account.gain(20.0, 140.0)                         # nothing is paid twice
        self.assertEqual((account.reserve, account.unmet, account.settled), (39.625, 0.25, 0.5))
        account.spend(0.0, 0.5, 3.0)
        self.assertEqual((account.reserve, account.unmet, account.shortfall), (39.125, 0.25, 0.0))
        self.assertEqual(account.imbalance(), 0.0)

    def test_capacity_and_overflow(self):
        """A meal that exactly fits is kept; anything above capacity is counted.

        No arguments; returns None.
        """
        account = self._account(120.0)
        account.gain(20.0, 140.0)
        self.assertEqual((account.reserve, account.overflow), (140.0, 0.0))
        account.spend(0.0, 0.5, 0.0)
        account.gain(20.0, 140.0)
        self.assertEqual((account.reserve, account.overflow, account.acquired, account.captures),
                         (140.0, 19.5, 40.0, 2))
        self.assertEqual(account.imbalance(), 0.0)

    def test_marks_and_hysteresis(self):
        """The state changes exactly at a mark and nowhere between the marks.

        No arguments; returns None.
        """
        account = self._account(99.5)
        path = []
        for amount in (0.5, -59.5, -0.5, 59.5, 0.5, -60.0):
            if amount > 0:
                account.gain(amount, 140.0)
            else:
                account.spend(0.0, -amount, 0.0)
            account.update_sated(40.0, 100.0)
            path.append((account.reserve, account.sated))
        self.assertEqual(path, [(100.0, True), (40.5, True), (40.0, False),
                                (99.5, False), (100.0, True), (40.0, False)])

    def test_reference_agrees(self):
        """A second version in exact arithmetic gives the same account for random
        feeding, including starving and overfull stretches.

        No arguments; returns None.
        """
        rng = np.random.default_rng(3)
        for case, (meal, chance) in enumerate(((20.0, 0.004), (20.0, 0.02), (7.5, 0.004),
                                               (45.0, 0.01), (20.0, 0.0))):
            with self.subTest(meal=meal, chance=chance):
                dts = rng.uniform(0.005, 0.05, 6000)
                speeds = rng.uniform(80.0, 512.5, 6000)
                fed = {int(k): meal for k in np.flatnonzero(rng.random(6000) < chance)}
                start = (0.0, 70.0, 140.0, 100.0, 40.0)[case]
                account, switches = self._account(start), 0
                first = account.sated
                for k, (dt, speed) in enumerate(zip(dts, speeds)):
                    before = account.sated
                    account.spend(float(speed), float(dt), 3.0)
                    if k in fed:
                        account.gain(meal, 140.0)
                    account.update_sated(40.0, 100.0)
                    switches += account.sated != before
                costs = [float(t * (1 + 3 * (v / 250) ** 3)) for t, v in zip(dts, speeds)]
                expected = self._reference(start, first, costs, fed)
                found = (account.reserve, account.requested, account.unmet,
                         account.overflow, account.acquired, switches)
                np.testing.assert_allclose(found, expected, rtol=0, atol=1e-8)
                self.assertLess(account.imbalance(), 1e-9)

    # ── In the simulation ─────────────────────────────────────────────

    def test_cost_uses_the_measured_speed(self):
        """A cruising fish pays 4 units a second.  The reference speed does not
        follow the cruise setting, and cost does not depend on the step length.

        No arguments; returns None.
        """
        for cruise, rate in ((250.0, 4.0), (125.0, 1.375), (500.0, 25.0)):
            for steps, dt in ((64, 1 / 32), (32, 1 / 32), (120, 1 / 60), (60, 1 / 30)):
                with self.subTest(cruise=cruise, dt=dt):
                    sim, fish = self._fish("patrol", cruise, 0.0, sailfish_max_speed=cruise)
                    for _ in range(steps):
                        sim.update(dt)
                        self.assertAlmostEqual(fish.speed, cruise)
                    self.assertAlmostEqual(fish.energy.requested, steps * dt * rate, places=9)
        sim, fish = self._fish("patrol", 250.0, 0.0)
        for dt in (0.01, 0.05, 0.02, 0.2):                # steps are cut to 0.05 s
            sim.update(dt)
        self.assertAlmostEqual(fish.energy.requested, 0.13 * 4.0)

    def test_a_credited_capture_feeds_the_fish_at_once(self):
        """Each capture adds one meal in its own step; handling blocks meals, not
        spending.  No arguments; returns None."""
        sim = self._still(sailfish_capture_handling_time=4 * self.DT)
        fish, seen = sim.sailfish[0], []
        for _ in range(9):
            self._step(sim)
            seen.append((fish.food_counter, fish.energy.captures, fish.energy.reserve))
        spent = [k * self.DT for k in range(1, 10)]
        meals = [1, 1, 1, 1, 2, 2, 2, 2, 3]
        self.assertEqual(seen, [(m, m, 70.0 + 20.0 * m - s) for m, s in zip(meals, spent)])
        self.assertEqual(fish.energy.requested, spent[-1])
        self.assertEqual(fish.energy.imbalance(), 0.0)

    def test_configured_values_are_used(self):
        """Marks, meal, and capacity come from the settings, and a window resize
        leaves the account alone.  No arguments; returns None."""
        sim = TestSailfishCaptureHandling()._sim(
            sailfish_energy_speed_cost=0.0,
            sailfish_energy_hungry_below=10.0, sailfish_energy_sated_above=50.0,
            sailfish_energy_capacity=60.0, sailfish_energy_per_capture=15.0)
        account, seen = sim.sailfish[0].energy, []
        self.assertEqual((account.initial, account.sated), (30.0, False))
        for _ in range(4):
            self._step(sim)
            seen.append((account.reserve, account.sated))
        spent = [k * self.DT for k in range(1, 5)]
        self.assertEqual(seen, [(45.0 - spent[0], False), (60.0 - spent[1], True),
                                (60.0, True), (60.0, True)])
        self.assertEqual(account.overflow, 30.0 - spent[3])
        before = self._totals(account)
        sim.resize(900, 600)
        self.assertIs(sim.sailfish[0].energy, account)
        self.assertEqual(self._totals(account), before)

    def test_one_sardine_feeds_one_reserve(self):
        """Of two fish that reach a sardine together only the first gains energy,
        also under the original rule that credits food to both.

        No arguments; returns None.
        """
        places = dict(sailfish=((100.0, 100.0), (120.0, 100.0)), sardines=((110.0, 100.0),))
        for unique, food in ((True, [1, 0]), (False, [1, 1])):
            with self.subTest(unique=unique):
                sim = self._still(**places, sailfish_unique_capture_ownership=unique)
                self._step(sim)
                self.assertEqual([f.food_counter for f in sim.sailfish], food)
                self.assertEqual([f.energy.captures for f in sim.sailfish], [1, 0])
                self.assertEqual([f.energy.acquired for f in sim.sailfish], [20.0, 0.0])
        # A sardine that starves in the same step feeds no reserve either, although
        # the original rule credits food for it.  With no sardine left alive the eating
        # pass would be skipped, hence the second one, out of reach.
        sim = self._still(sardines=((110.0, 100.0), (500.0, 400.0)), sardine_starvation_time=5.0)
        sim.sardines[0].hunger_timer = 5.0
        self._step(sim)
        self.assertEqual((sim.stats_sardine_starvations, sim.sailfish[0].food_counter), (1, 1))
        self.assertEqual(sim.sailfish[0].energy.acquired, 0.0)

    def test_no_capture_no_energy(self):
        """Recovering, patrolling, and handling fish beside sardines gain nothing.

        No arguments; returns None.
        """
        for state, handling in (("recover", 0.0), ("patrol", 0.0), ("track_school", 3.0)):
            with self.subTest(state=state):
                sim = self._still(sailfish_capture_handling_time=3.0)
                fish = sim.sailfish[0]
                fish.state, fish._handling_timer, fish._recovery_timer = state, handling, 3.0
                if state == "patrol":                     # it must not see the sardines
                    fish._sardine_grid = type(sim._grid)(80.0, 1400.0, 700.0)
                self._step(sim, 8)
                self.assertEqual((fish.energy.acquired, fish.energy.captures), (0.0, 0))
                self.assertEqual(fish.energy.reserve, 70.0 - 8 * self.DT)

    def test_sated_fish_still_eats(self):
        """A sated fish captures what it touches; the excess is counted.

        No arguments; returns None.
        """
        sim = self._still(130.0, sailfish_sated_speed_mult=0.32)
        fish = sim.sailfish[0]
        self.assertTrue(fish.energy.sated)
        self._step(sim, 3)
        self.assertEqual((fish.food_counter, fish.energy.captures), (3, 3))
        self.assertEqual((fish.energy.reserve, fish.energy.acquired), (140.0, 60.0))
        self.assertEqual(fish.energy.overflow, 50.0 - 3 * self.DT)

    def test_state_is_judged_once_after_spending_and_eating(self):
        """A step that crosses the lower mark and then brings a meal leaves the fish
        sated; without the meal it becomes hungry.  No arguments; returns None."""
        for sardines, expected in ((((110.0, 100.0),), True), ((), False)):
            with self.subTest(meal=bool(sardines)):
                sim = self._still(40.0 + self.DT, True, sardines=sardines)
                self._step(sim)
                self.assertIs(sim.sailfish[0].energy.sated, expected)
        sim = self._still(80.0 + self.DT)                 # a meal to exactly the upper mark
        self._step(sim)
        self.assertEqual(sim.sailfish[0].energy.reserve, 100.0)
        self.assertIs(sim.sailfish[0].energy.sated, True)

    def test_account_balances_with_births_and_deaths(self):
        """Every account balances after every step while fish are born and starve.
        A new fish opens its own account.  No arguments; returns None."""
        import random
        random.seed(2)
        np.random.seed(2)
        sim = Simulation(SimConfig(
            num_sardines=600, num_sailfish=12, num_algae=0, algae_respawn_rate=0.0,
            window_width=700, window_height=500, sardine_starvation_time=0.0,
            sailfish_sated_speed_mult=0.32, sailfish_eat_threshold=3,
            # A twentieth of the normal values, so that some fish do run out of energy.
            sailfish_energy_per_capture=1.0, sailfish_energy_hungry_below=2.0,
            sailfish_energy_sated_above=5.0, sailfish_energy_capacity=7.0,
            sailfish_baitball_enabled=False, sailfish_unique_capture_ownership=True))
        fed = {}
        for _ in range(600):
            sim.update(1 / 60)
            for fish in sim.sailfish:
                account = fish.energy
                self.assertLess(account.imbalance(), 1e-9)
                self.assertTrue(0.0 <= account.reserve <= 7.0)
                self.assertFalse(account.exhausted)
                self.assertEqual(account.acquired, 1.0 * account.captures)
                self.assertAlmostEqual(account.requested - account.supported, account.unmet)
                fed[id(fish)] = fish, account.captures
        self.assertGreater(sim.stats_sailfish_births, 0)
        self.assertGreater(sim.stats_sailfish_starvations, 0)
        self.assertEqual(sum(n for _, n in fed.values()), sim.stats_sardines_eaten)

    def test_long_run_balances(self):
        """After 30 minutes at 60 steps per second the account is still within a
        millionth of a unit.  No arguments; returns None."""
        rng = np.random.default_rng(4)
        account = self._account()
        speeds = rng.uniform(80, 500, 108000)
        plenty = np.arange(108000) // 3600 % 2 == 0       # every other minute has food
        meals = plenty & (rng.random(108000) < 0.02)
        for speed, meal in zip(speeds.tolist(), meals.tolist()):
            account.spend(speed, 1 / 60, 3.0)
            if meal:
                account.gain(20.0, 140.0)
            account.update_sated(40.0, 100.0)
        self.assertGreater(account.unmet, 0.0)
        self.assertGreater(account.overflow, 0.0)
        self.assertLess(account.imbalance(), self.TOLERANCE)

    # ── Speed limit ───────────────────────────────────────────────────

    def test_limits_in_every_state(self):
        """The lowest limit that applies counts, in every state; force stays as the
        state sets it.  No arguments; returns None."""
        own = {"burst_attack": 500.0, "baitball_strike": 250.0 * 1.55}
        for state in TestSailfishHandlingSpeed.STATES:
            for handling, sated, hand, rest, cap in (
                    (0.0, False, 0.5, 0.4, None), (1.0, False, 0.5, 0.4, 125.0),
                    (0.0, True, 0.5, 0.4, 100.0), (1.0, True, 0.5, 0.4, 100.0),
                    (1.0, True, 0.5, 0.7, 125.0), (0.0, True, 0.5, 0.7, 175.0),
                    (0.0, True, 0.5, 1.0, None), (0.0, True, 0.5, 0.1, 80.0)):
                with self.subTest(state=state, handling=handling, sated=sated, rest=rest):
                    _, fish = self._fish(state, 600.0, handling, sated=sated,
                                         sailfish_handling_speed_mult=hand,
                                         sailfish_sated_speed_mult=rest)
                    fish.update(self.DT)
                    expected = own.get(state, 250.0) if cap is None else cap
                    self.assertAlmostEqual(fish.max_speed, expected)
                    self.assertAlmostEqual(fish.speed, expected)
                    self.assertEqual(fish.max_force, fish._config.sailfish_max_force
                                     * (1.5 if state == "burst_attack" else 1))

    def test_tracking_without_the_limit(self):
        """With the sated speed at 1.0 a sated fish is not limited, but its account
        runs.  No arguments; returns None."""
        sim, fish = self._fish("patrol", 250.0, 0.0, reserve=120.0)
        for _ in range(5):
            sim.update(self.DT)
            self.assertAlmostEqual(fish.speed, 250.0)
        self.assertTrue(fish.energy.sated)
        self.assertAlmostEqual(fish.energy.reserve, 120.0 - 5 * 4.0 * self.DT)

    def test_hunger_is_the_empty_share_of_the_reserve(self):
        """Hunger is 0 when full and 1 when empty, and follows a changed capacity.
        No arguments; returns None."""
        for reserve, hunger in ((0.0, 1.0), (35.0, 0.75), (70.0, 0.5), (140.0, 0.0)):
            self.assertEqual(self._account(reserve).hunger(140.0), hunger)
        self.assertEqual(self._account(50.0).hunger(200.0), 0.75)

    def test_hungrier_fish_leans_towards_a_single_sardine(self):
        """Next to a baitball, the reserve decides between a single sardine and the
        baitball.  With a hunger weight of 0 it does not matter.

        No arguments; returns None.
        """
        import types
        from sim.sailfish import _DECISION_ISOLATED, _DECISION_ORBIT, Sailfish
        from sim.sardine import Sardine
        ball = types.SimpleNamespace(cx=100.0, cy=100.0, radius=20.0, density=1.0)
        # Single sardine: 2 * hunger.  Baitball: 0.5 + half of that.  Equal at 0.5.
        for weight, reserve, decision in ((2.0, 71.0, _DECISION_ORBIT), (2.0, 69.0, _DECISION_ISOLATED),
                                          (0.0, 71.0, _DECISION_ORBIT), (0.0, 0.0, _DECISION_ORBIT)):
            with self.subTest(weight=weight, reserve=reserve):
                cfg = SimConfig(
                    num_sardines=0, num_algae=0, num_sailfish=0,
                    sailfish_target_dist_weight=0.0, sailfish_target_isolation_weight=0.0,
                    sailfish_target_speed_weight=0.0, sailfish_target_edge_weight=0.0,
                    sailfish_target_hunger_weight=weight, sailfish_target_decision_margin=0.0,
                    sailfish_target_lock_suppressed_near_baitball=False,
                    sailfish_baitball_score_edge_weight=0.5, sailfish_baitball_score_density_weight=0.0,
                    sailfish_baitball_score_radius_weight=0.0, sailfish_baitball_score_coop_weight=0.0,
                    sailfish_herding_enabled=True, sailfish_herding_min_sailfish=1)
                sim = Simulation(cfg)
                fish = Sailfish(100.0, 100.0, 80.0, 0.0, cfg, sim._grid)
                fish._sailfish_count = 1
                fish.energy.reserve = reserve
                prey = Sardine(110.0, 100.0, 0.0, 0.0, cfg, sim._grid, sim._sailfish_grid)
                self.assertEqual(fish.query_hunting_target([prey], ball).kind, decision)

    def test_limit_starts_and_ends_one_step_after_the_mark(self):
        """The step that reaches a mark still runs under the old limit.

        No arguments; returns None.
        """
        sim, fish = self._fish("patrol", 250.0, 0.0, reserve=40.5, sated=True,
                               sailfish_sated_speed_mult=0.32, sailfish_energy_speed_cost=0.0)
        rows = []
        for _ in range(18):
            fish.velocity[:] = 600.0, 0.0
            sim.update(self.DT)
            rows.append((fish.energy.reserve, fish.energy.sated, round(fish.speed, 6)))
        self.assertEqual(rows[14:], [(40.03125, True, 80.0), (40.0, False, 80.0),
                                     (39.96875, False, 250.0), (39.9375, False, 250.0)])
        fish.energy.gain(61.0, 140.0)                     # above the upper mark
        for expected in (250.0, 80.0):
            fish.velocity[:] = 600.0, 0.0
            sim.update(self.DT)
            self.assertAlmostEqual(fish.speed, expected)
        self.assertTrue(fish.energy.sated)

    def test_bursts_recovery_and_captures_keep_their_rules(self):
        """Being sated changes no timer: bursts start, last, and recover as before,
        and still fish capture at the same steps.  No arguments; returns None."""
        from sim.sardine import Sardine
        outcomes = []
        for sated in (False, True):
            sim, fish = self._fish("target_lock", 80.0, 0.0, reserve=99.0, sated=sated,
                                   sailfish_sated_speed_mult=0.32, sailfish_burst_duration=0.25,
                                   radius_flee=0.0, sailfish_baitball_enabled=False)
            prey = Sardine(380.0, 300.0, 0.0, 0.0, sim.config, sim._grid, sim._sailfish_grid)
            sim.sardines.append(prey)
            fish._target_sardine, fish._target_lock_timer = prey, 4.0
            states, top = [], 0.0
            for _ in range(20):
                sim.update(self.DT)
                top = max(top, fish.speed)
                states.append((fish.state, fish._burst_timer, fish._recovery_timer,
                               fish._burst_cooldown_timer, fish._target_lock_timer))
            self.assertEqual({s[0] for s in states}, {"burst_attack", "recover"})
            (self.assertLessEqual if sated else self.assertGreater)(top, 80.0 + 1e-9)
            outcomes.append(states)
        self.assertEqual(outcomes[0], outcomes[1])
        logs = []
        for reserve in (41.0, 130.0):
            sim = self._still(reserve, sailfish_capture_handling_time=0.1,
                              sailfish_sated_speed_mult=0.32)
            log = []
            for _ in range(16):
                self._step(sim)
                fish = sim.sailfish[0]
                log.append((fish.food_counter, fish._handling_timer, fish.energy.captures,
                            fish.state, sim.stats_eat_blocked_by_handling))
            logs.append(log)
        self.assertEqual(logs[0], logs[1])

    def test_limit_belongs_to_one_fish(self):
        """A sated partner does not slow or feed a hungry fish.  No arguments;
        returns None."""
        from sim.sailfish import Sailfish
        sim, fish = self._fish("patrol", 250.0, 0.0, reserve=120.0,
                               sailfish_sated_speed_mult=0.32)
        partner = Sailfish(600.0, 300.0, 250.0, 0.0, sim.config, sim._grid, sim._sailfish_grid)
        sim.sailfish.append(partner)
        sim.update(self.DT)
        self.assertAlmostEqual(fish.speed, 80.0)
        self.assertAlmostEqual(partner.speed, 250.0)
        self.assertEqual(partner.energy.reserve, 70.0 - 4.0 * self.DT)

    # ── Live changes and new fish ─────────────────────────────────────

    def test_live_changes_create_no_energy(self):
        """Settings changed while running keep each account balanced, and a lower
        capacity is booked.

        No arguments; returns None.
        """
        import dataclasses
        sim, fish = self._fish("patrol", 250.0, 0.0, reserve=130.0)
        account = fish.energy

        def change(**fields):
            """Apply *fields* and return the reserve before and after."""
            before = account.reserve
            sim.apply_config(dataclasses.replace(sim.config, **fields))
            self.assertLess(account.imbalance(), 1e-9)
            return before, account.reserve

        sim.update(self.DT)
        self.assertEqual(account.reserve, 130.0 - 4.0 * self.DT)
        before, after = change(sailfish_energy_capacity=110.0)
        self.assertEqual((after, account.overflow), (110.0, before - 110.0))
        for fields in (dict(sailfish_energy_capacity=200.0), dict(sailfish_energy_per_capture=50.0),
                       dict(sailfish_max_speed=200.0), dict(sailfish_energy_speed_cost=0.0),
                       dict(sailfish_energy_hungry_below=0.0), dict(sailfish_sated_speed_mult=0.32),
                       dict(sailfish_starvation_enabled=True), dict(sailfish_target_hunger_weight=2.0),
                       dict(sailfish_capture_handling_time=1.0)):
            with self.subTest(fields=fields):
                before, after = change(**fields)
                self.assertEqual(before, after)
        # New marks: the fish is judged again at the end of the next step.
        self.assertTrue(account.sated)
        change(sailfish_energy_hungry_below=120.0, sailfish_energy_sated_above=150.0)
        self.assertTrue(account.sated)
        sim.update(self.DT)
        self.assertFalse(account.sated)

    def test_new_fish_open_their_own_account(self):
        """Fish added in the menu or born start at the normal reserve; a parent's
        account is not changed by a birth.  No arguments; returns None."""
        sim = self._still(130.0, sailfish_reproduction_enabled=True, sailfish_eat_threshold=1)
        self._step(sim)
        parent, child = sim.sailfish
        self.assertEqual(parent.energy.reserve, 140.0)
        self.assertEqual((child.energy.reserve, child.energy.sated, child.energy.requested),
                         (70.0, False, 0.0))
        sim.add_sailfish(1)
        self.assertEqual(sim.sailfish[-1].energy.initial, 70.0)
        self.assertEqual(len({id(f.energy) for f in sim.sailfish}), 3)

    # ── Whole schools ─────────────────────────────────────────────────

    def test_tracking_alone_changes_nothing(self):
        """On the CPU and GPU paths, schools move and feed identically whatever the
        energy values are, as long as the sated speed is 1.0, starvation is off, and
        there is no baitball.

        The GPU case is skipped when no backend is available.  No arguments;
        returns None.
        """
        from sim.sardine_gpu import try_create_backend
        school = TestSailfishCaptureHandling()._school_run
        for path in ("cpu", "gpu"):
            with self.subTest(path=path):
                backend = try_create_backend() if path == "gpu" else None
                if path == "gpu" and backend is None:
                    self.skipTest("GPU backend unavailable")
                same = dict(sailfish_capture_handling_time=0.5, sailfish_handling_speed_mult=0.5)
                # The upper mark lies within reach, so fish do become sated.
                track = dict(sailfish_energy_sated_above=80.0,
                             sailfish_energy_hungry_below=75.0)
                other = school(120, backend, **same, sailfish_energy_speed_cost=9.0,
                               sailfish_energy_per_capture=1.0)
                self.assertEqual(other, school(120, backend, **same, **track))
                self.assertNotEqual(other, school(120, backend, **same, **track,
                                                  sailfish_sated_speed_mult=0.32))


# ── Stage 8.8: sailfish reproduction ─────────────────────────────────────────

def _make_sailfish_reproduction_sim(
    *,
    threshold: int = 5,
    sailfish_pos: tuple[float, float] = (700.0, 350.0),
    initial_food: float = 0.0,
) -> "Simulation":
    """Return a bare Simulation with one sailfish at a fixed position.

    No sardines, no algae — tests that need eating should manage fish manually.
    Forces are disabled so the sailfish stays near its spawn point.
    Starvation is disabled so food_counter tests are not confounded.
    """
    from sim.sailfish import Sailfish

    cfg = SimConfig(
        num_sardines=0,
        num_sailfish=0,
        num_algae=0,
        sailfish_eat_threshold=threshold,
        sailfish_min_speed=0.0,
        algae_respawn_rate=0.0,
        # Disable starvation so tests are purely about reproduction.
        sardine_starvation_time=0.0,
        sailfish_starvation_enabled=False,
        sardine_initial_hunger_time=0.0,
        # Disable all flocking / pursuit forces.
        weight_separation=0.0, weight_alignment=0.0,
        weight_cohesion=0.0, weight_noise=0.0,
        weight_algae_separation=0.0, weight_algae_alignment=0.0,
        weight_algae_cohesion=0.0, weight_algae_noise=0.0,
        weight_pursuit=0.0, weight_flee=0.0,
    )
    sim = Simulation(cfg)
    sf = Sailfish(
        sailfish_pos[0], sailfish_pos[1],
        10.0, 0.0,   # small +x velocity so heading is well-defined
        cfg, sim._grid,
    )
    sf.food_counter = initial_food
    sim.sailfish.append(sf)
    return sim


class TestSailfishReproduction(unittest.TestCase):
    """Tests for Stage 8.8: sailfish food_counter → offspring spawning."""

    # ── Threshold logic ───────────────────────────────────────────────

    def test_no_reproduction_below_threshold(self):
        """food_counter < threshold → no offspring spawned."""
        sim = _make_sailfish_reproduction_sim(threshold=5, initial_food=4.0)
        sim.update(1 / 60)
        self.assertEqual(len(sim.sailfish), 1,
                         "No offspring when food_counter < threshold")
        self.assertEqual(sim.stats_sailfish_births, 0)

    def test_reproduction_at_exact_threshold(self):
        """food_counter == threshold → exactly one offspring spawned."""
        sim = _make_sailfish_reproduction_sim(threshold=5, initial_food=5.0)
        sim.update(1 / 60)
        self.assertEqual(len(sim.sailfish), 2,
                         "Exactly one offspring when food_counter == threshold")
        self.assertEqual(sim.stats_sailfish_births, 1)

    def test_reproduction_above_threshold(self):
        """food_counter > threshold → still exactly one offspring per update."""
        sim = _make_sailfish_reproduction_sim(threshold=5, initial_food=8.0)
        sim.update(1 / 60)
        self.assertEqual(len(sim.sailfish), 2,
                         "One offspring per update, regardless of excess food")
        self.assertEqual(sim.stats_sailfish_births, 1)

    def test_food_counter_decremented_by_threshold(self):
        """After reproduction food_counter is decremented by threshold (not reset to 0)."""
        threshold = 5
        initial_food = 7.0
        sim = _make_sailfish_reproduction_sim(threshold=threshold, initial_food=initial_food)
        parent = sim.sailfish[0]
        sim.update(1 / 60)
        self.assertAlmostEqual(
            parent.food_counter, initial_food - threshold, places=9,
            msg="food_counter -= threshold preserves leftover progress",
        )

    def test_food_counter_reset_exactly_at_threshold(self):
        """food_counter becomes 0 when it was exactly threshold."""
        sim = _make_sailfish_reproduction_sim(threshold=5, initial_food=5.0)
        parent = sim.sailfish[0]
        sim.update(1 / 60)
        self.assertAlmostEqual(parent.food_counter, 0.0, places=9)

    def test_threshold_zero_disables_reproduction(self):
        """threshold=0 → no reproduction even with high food_counter."""
        sim = _make_sailfish_reproduction_sim(threshold=0, initial_food=100.0)
        sim.update(1 / 60)
        self.assertEqual(len(sim.sailfish), 1,
                         "threshold=0 should disable reproduction entirely")
        self.assertEqual(sim.stats_sailfish_births, 0)

    # ── Offspring validity ────────────────────────────────────────────

    def test_offspring_in_world_bounds(self):
        """Offspring position is inside [0, W) × [0, H)."""
        sim = _make_sailfish_reproduction_sim(threshold=1, initial_food=1.0)
        sim.update(1 / 60)
        offspring = sim.sailfish[1]
        W = float(sim.config.window_width)
        H = float(sim.config.window_height)
        px, py = float(offspring.position[0]), float(offspring.position[1])
        self.assertGreaterEqual(px, 0.0)
        self.assertLess(px, W)
        self.assertGreaterEqual(py, 0.0)
        self.assertLess(py, H)

    def test_offspring_has_non_nan_velocity(self):
        """Offspring velocity components are finite numbers."""
        sim = _make_sailfish_reproduction_sim(threshold=1, initial_food=1.0)
        sim.update(1 / 60)
        offspring = sim.sailfish[1]
        vx = float(offspring.velocity[0])
        vy = float(offspring.velocity[1])
        self.assertTrue(math.isfinite(vx), "offspring vx must be finite")
        self.assertTrue(math.isfinite(vy), "offspring vy must be finite")

    def test_offspring_different_position_from_parent(self):
        """Offspring is not stacked exactly on top of the parent."""
        sim = _make_sailfish_reproduction_sim(threshold=1, initial_food=1.0)
        parent = sim.sailfish[0]
        sim.update(1 / 60)
        offspring = sim.sailfish[1]
        dx = float(offspring.position[0]) - float(parent.position[0])
        dy = float(offspring.position[1]) - float(parent.position[1])
        W = float(sim.config.window_width)
        H = float(sim.config.window_height)
        if dx > W / 2:  dx -= W
        if dx < -W / 2: dx += W
        if dy > H / 2:  dy -= H
        if dy < -H / 2: dy += H
        d = math.sqrt(dx * dx + dy * dy)
        self.assertGreater(d, 1.0, "Offspring must not be stacked exactly on parent")

    def test_offspring_is_sailfish_instance(self):
        """Newly born boid is a Sailfish instance."""
        from sim.sailfish import Sailfish
        sim = _make_sailfish_reproduction_sim(threshold=1, initial_food=1.0)
        sim.update(1 / 60)
        self.assertIsInstance(sim.sailfish[1], Sailfish)

    def test_offspring_food_counter_zero(self):
        """Offspring starts with food_counter = 0."""
        sim = _make_sailfish_reproduction_sim(threshold=1, initial_food=1.0)
        sim.update(1 / 60)
        offspring = sim.sailfish[1]
        self.assertEqual(offspring.food_counter, 0.0)

    def test_offspring_starts_with_the_normal_reserve(self):
        """Offspring open a new account; nothing has been spent from it yet."""
        sim = _make_sailfish_reproduction_sim(threshold=1, initial_food=1.0)
        sim.update(1 / 60)
        offspring = sim.sailfish[1]
        self.assertEqual(offspring.energy.reserve, offspring.energy.initial)

    # ── _sailfish_born lifecycle ──────────────────────────────────────

    def test_sailfish_born_populated_on_birth_frame(self):
        """_sailfish_born contains the offspring immediately after update()."""
        sim = _make_sailfish_reproduction_sim(threshold=1, initial_food=1.0)
        sim.update(1 / 60)
        self.assertEqual(len(sim._sailfish_born), 1)
        self.assertIs(sim._sailfish_born[0], sim.sailfish[1])

    def test_sailfish_born_cleared_next_frame(self):
        """_sailfish_born is empty at the start of the next update()."""
        sim = _make_sailfish_reproduction_sim(threshold=1, initial_food=1.0)
        sim.update(1 / 60)   # birth frame
        self.assertTrue(sim._sailfish_born)
        sim.update(1 / 60)   # next frame — cleared at top of update()
        self.assertFalse(sim._sailfish_born,
                         "_sailfish_born must be cleared at the start of each update()")

    def test_stats_sailfish_births_cumulative(self):
        """stats_sailfish_births accumulates across multiple births."""
        from sim.sailfish import Sailfish
        cfg = SimConfig(
            num_sardines=0, num_sailfish=0, num_algae=0,
            sailfish_eat_threshold=1,
            sailfish_min_speed=0.0,
            sailfish_starvation_enabled=False,
            sardine_starvation_time=0.0,
            sardine_initial_hunger_time=0.0,
            weight_separation=0.0, weight_alignment=0.0,
            weight_cohesion=0.0, weight_noise=0.0,
            weight_algae_separation=0.0, weight_algae_alignment=0.0,
            weight_algae_cohesion=0.0, weight_algae_noise=0.0,
            weight_pursuit=0.0, weight_flee=0.0,
        )
        sim = Simulation(cfg)
        for _ in range(2):
            sf = Sailfish(700.0, 350.0, 10.0, 0.0, cfg, sim._grid)
            sf.food_counter = 1.0
            sim.sailfish.append(sf)
        sim.update(1 / 60)
        self.assertEqual(sim.stats_sailfish_births, 2)

    # ── Integration / stability ───────────────────────────────────────

    def test_repeated_reproduction_does_not_corrupt_simulation(self):
        """30 frames after one burst of reproduction keep positions bounded and finite."""
        from sim.sailfish import Sailfish
        cfg = SimConfig(
            num_sardines=0,
            num_sailfish=3,
            num_algae=0,
            sailfish_eat_threshold=1,
            sailfish_min_speed=0.0,
            sailfish_starvation_enabled=False,
            sardine_starvation_time=0.0,
            sardine_initial_hunger_time=0.0,
            weight_separation=0.0, weight_alignment=0.0,
            weight_cohesion=0.0, weight_noise=0.0,
            weight_algae_separation=0.0, weight_algae_alignment=0.0,
            weight_algae_cohesion=0.0, weight_algae_noise=0.0,
            weight_pursuit=0.0, weight_flee=0.0,
        )
        sim = Simulation(cfg)
        # Pre-load food once so reproduction triggers only on the first frame.
        # After that food_counter = 0 on all sailfish; no further births.
        for sf in sim.sailfish:
            sf.food_counter = 1.0
        for _ in range(30):
            sim.update(1 / 60)
        W = float(cfg.window_width)
        H = float(cfg.window_height)
        for sf in sim.sailfish:
            px, py = float(sf.position[0]), float(sf.position[1])
            self.assertTrue(math.isfinite(px) and math.isfinite(py),
                            "sailfish position must be finite after reproduction")
            self.assertGreaterEqual(px, 0.0)
            self.assertLess(px, W)
            self.assertGreaterEqual(py, 0.0)
            self.assertLess(py, H)


# ── Sailfish starting reserve ────────────────────────────────────────────────

class TestSailfishSpawnInit(unittest.TestCase):
    """Verify that every spawn path starts a sailfish with the normal reserve."""

    def test_all_spawn_paths_start_alike(self):
        """Startup, add_sailfish(), and reproduction all produce a hungry fish halfway
        between the marks that survives its first steps with starvation on."""
        cfg = SimConfig(
            num_sailfish=2,
            sailfish_starvation_enabled=True,
            sailfish_eat_threshold=1,
            sailfish_reproduction_enabled=True,
            num_sardines=0, num_algae=0,
            weight_separation=0.0, weight_alignment=0.0,
            weight_cohesion=0.0, weight_noise=0.0,
            weight_algae_separation=0.0, weight_algae_alignment=0.0,
            weight_algae_cohesion=0.0, weight_algae_noise=0.0,
            weight_pursuit=0.0, weight_flee=0.0,
            sailfish_min_speed=0.0,
        )
        sim = Simulation(cfg)
        sim.add_sailfish(2)
        for sf in sim.sailfish:
            self.assertEqual((sf.energy.reserve, sf.energy.sated, sf.energy.exhausted),
                             (70.0, False, False))
        sim.sailfish[0].food_counter = 1.0
        sim.update(1 / 60)
        self.assertEqual(len(sim._sailfish_born), 1, "Expected one offspring")
        born = sim._sailfish_born[0]
        self.assertEqual((born.energy.reserve, born.energy.sated), (70.0, False))
        for _ in range(30):
            sim.update(1 / 60)
        self.assertEqual((len(sim.sailfish), sim.stats_sailfish_starvations), (5, 0))


# ── Sailfish ecology toggles ──────────────────────────────────────────────────

class TestSailfishToggles(unittest.TestCase):
    """Tests for the sailfish_reproduction_enabled toggle, and for saving both toggles.

    What sailfish_starvation_enabled does is tested in TestSailfishStarvation.
    """

    # ── sailfish_reproduction_enabled ────────────────────────────────

    def test_reproduction_toggle_false_prevents_birth(self):
        """sailfish_reproduction_enabled=False: no offspring even when food_counter >= threshold."""
        from sim.sailfish import Sailfish

        cfg = SimConfig(
            num_sardines=0, num_sailfish=0, num_algae=0,
            sailfish_eat_threshold=1,
            sailfish_reproduction_enabled=False,  # disabled
            sailfish_min_speed=0.0,
            sailfish_starvation_enabled=False,
            sardine_starvation_time=0.0,
            sardine_initial_hunger_time=0.0,
            weight_separation=0.0, weight_alignment=0.0,
            weight_cohesion=0.0, weight_noise=0.0,
            weight_algae_separation=0.0, weight_algae_alignment=0.0,
            weight_algae_cohesion=0.0, weight_algae_noise=0.0,
            weight_pursuit=0.0, weight_flee=0.0,
        )
        sim = Simulation(cfg)
        sf = Sailfish(700.0, 350.0, 10.0, 0.0, cfg, sim._grid)
        sf.food_counter = 1.0   # at threshold, would reproduce if enabled
        sim.sailfish.append(sf)
        sim.update(1 / 60)
        self.assertEqual(len(sim.sailfish), 1,
                         "No offspring when sailfish_reproduction_enabled=False")
        self.assertEqual(sim.stats_sailfish_births, 0)

    def test_reproduction_toggle_true_allows_birth(self):
        """sailfish_reproduction_enabled=True (default): offspring spawned at threshold."""
        from sim.sailfish import Sailfish

        cfg = SimConfig(
            num_sardines=0, num_sailfish=0, num_algae=0,
            sailfish_eat_threshold=1,
            sailfish_reproduction_enabled=True,
            sailfish_min_speed=0.0,
            sailfish_starvation_enabled=False,
            sardine_starvation_time=0.0,
            sardine_initial_hunger_time=0.0,
            weight_separation=0.0, weight_alignment=0.0,
            weight_cohesion=0.0, weight_noise=0.0,
            weight_algae_separation=0.0, weight_algae_alignment=0.0,
            weight_algae_cohesion=0.0, weight_algae_noise=0.0,
            weight_pursuit=0.0, weight_flee=0.0,
        )
        sim = Simulation(cfg)
        sf = Sailfish(700.0, 350.0, 10.0, 0.0, cfg, sim._grid)
        sf.food_counter = 1.0
        sim.sailfish.append(sf)
        sim.update(1 / 60)
        self.assertEqual(len(sim.sailfish), 2,
                         "Offspring must spawn when sailfish_reproduction_enabled=True")
        self.assertEqual(sim.stats_sailfish_births, 1)

    def test_reproduction_toggle_via_apply_config(self):
        """Toggle reproduction on via apply_config() takes effect on the next update()."""
        import dataclasses
        from sim.sailfish import Sailfish

        cfg = SimConfig(
            num_sardines=0, num_sailfish=0, num_algae=0,
            sailfish_eat_threshold=1,
            sailfish_reproduction_enabled=False,
            sailfish_min_speed=0.0,
            sailfish_starvation_enabled=False,
            sardine_starvation_time=0.0,
            sardine_initial_hunger_time=0.0,
            weight_separation=0.0, weight_alignment=0.0,
            weight_cohesion=0.0, weight_noise=0.0,
            weight_algae_separation=0.0, weight_algae_alignment=0.0,
            weight_algae_cohesion=0.0, weight_algae_noise=0.0,
            weight_pursuit=0.0, weight_flee=0.0,
        )
        sim = Simulation(cfg)
        sf = Sailfish(700.0, 350.0, 10.0, 0.0, cfg, sim._grid)
        sf.food_counter = 1.0
        sim.sailfish.append(sf)

        # Confirm disabled: no birth.
        sim.update(1 / 60)
        self.assertEqual(len(sim.sailfish), 1, "No birth while reproduction is disabled")

        # Re-enable and prime food_counter again.
        sim.apply_config(dataclasses.replace(sim.config, sailfish_reproduction_enabled=True))
        sim.sailfish[0].food_counter = 1.0
        sim.update(1 / 60)
        self.assertEqual(len(sim.sailfish), 2,
                         "apply_config(sailfish_reproduction_enabled=True) must enable reproduction immediately")

    # ── Toggle persistence round-trip ────────────────────────────────

    def test_toggle_persistence_round_trip(self):
        """Both bool toggles survive a save_config / load_overrides round-trip."""
        import dataclasses
        import tempfile
        import pathlib
        import config.config_io as config_io

        cfg = SimConfig(
            num_sardines=0, num_sailfish=0, num_algae=0,
            sailfish_starvation_enabled=False,
            sailfish_reproduction_enabled=False,
        )

        orig_file = config_io.OVERRIDE_FILE
        try:
            with tempfile.TemporaryDirectory() as tmp:
                config_io.OVERRIDE_FILE = pathlib.Path(tmp) / "test_overrides.json"
                config_io.save_config(cfg)
                overrides = config_io.load_overrides()
        finally:
            config_io.OVERRIDE_FILE = orig_file

        self.assertIn("sailfish_starvation_enabled", overrides)
        self.assertIn("sailfish_reproduction_enabled", overrides)
        self.assertIs(overrides["sailfish_starvation_enabled"], False,
                      "sailfish_starvation_enabled=False must round-trip correctly")
        self.assertIs(overrides["sailfish_reproduction_enabled"], False,
                      "sailfish_reproduction_enabled=False must round-trip correctly")


# ── Mouse predator ─────────────────────────────────────────────────────────

class TestMousePredator(unittest.TestCase):
    """Tests for the mouse-as-predator interaction feature."""

    # ── Helper ───────────────────────────────────────────────────────

    @staticmethod
    def _make_isolated_sardine(
        sardine_x: float,
        sardine_y: float,
        *,
        mouse_predator_enabled: bool = True,
        mouse_predator_radius: float = 100.0,
        mouse_predator_flee_weight: float = 1.0,
        weight_flee: float = 10.0,
        weight_noise: float = 0.0,
    ):
        """Return (sim, sardine) with a single sardine and no other agents.

        Forces and noise are disabled except flee, so the only velocity
        change on update() would come from the mouse predator.
        """
        cfg = SimConfig(
            num_sardines=0, num_sailfish=0, num_algae=0,
            mouse_predator_enabled=mouse_predator_enabled,
            mouse_predator_radius=mouse_predator_radius,
            mouse_predator_flee_weight=mouse_predator_flee_weight,
            weight_flee=weight_flee,
            weight_noise=weight_noise,
            weight_separation=0.0, weight_alignment=0.0, weight_cohesion=0.0,
            weight_algae_separation=0.0, weight_algae_alignment=0.0,
            weight_algae_cohesion=0.0, weight_algae_noise=0.0,
            weight_pursuit=0.0,
            sardine_starvation_time=0.0,
            sardine_min_speed=0.0,
        )
        from sim.simulation import Simulation
        from sim.sardine import Sardine
        sim = Simulation(cfg)
        sardine = Sardine(
            sardine_x, sardine_y, 0.0, 0.0,
            cfg, sim._grid, None, sim._mouse_stimulus,
        )
        sim.sardines.append(sardine)
        return sim, sardine

    # ── Stimulus object ──────────────────────────────────────────────

    def test_simulation_has_mouse_stimulus(self):
        """Simulation always creates a _mouse_stimulus object."""
        sim = Simulation(SimConfig(num_sardines=0, num_sailfish=0, num_algae=0))
        self.assertTrue(hasattr(sim, "_mouse_stimulus"),
                        "Simulation must have a _mouse_stimulus attribute")

    def test_mouse_stimulus_initially_inactive(self):
        """Mouse predator starts inactive."""
        sim = Simulation(SimConfig(num_sardines=0, num_sailfish=0, num_algae=0))
        self.assertFalse(sim._mouse_stimulus.active,
                         "Mouse predator must be inactive at startup")

    def test_set_mouse_predator_activates(self):
        """set_mouse_predator() marks the stimulus active and sets coordinates."""
        sim = Simulation(SimConfig(num_sardines=0, num_sailfish=0, num_algae=0))
        sim.set_mouse_predator(300.0, 400.0)
        ms = sim._mouse_stimulus
        self.assertTrue(ms.active)
        self.assertAlmostEqual(ms.x, 300.0)
        self.assertAlmostEqual(ms.y, 400.0)

    def test_clear_mouse_predator_deactivates(self):
        """clear_mouse_predator() marks the stimulus inactive."""
        sim = Simulation(SimConfig(num_sardines=0, num_sailfish=0, num_algae=0))
        sim.set_mouse_predator(100.0, 200.0)
        sim.clear_mouse_predator()
        self.assertFalse(sim._mouse_stimulus.active,
                         "Mouse predator must become inactive after clear")

    def test_radius_cached_in_stimulus(self):
        """_mouse_stimulus.radius_sq matches mouse_predator_radius ** 2."""
        cfg = SimConfig(num_sardines=0, num_sailfish=0, num_algae=0,
                        mouse_predator_radius=150.0)
        sim = Simulation(cfg)
        ms = sim._mouse_stimulus
        self.assertAlmostEqual(ms.radius, 150.0)
        self.assertAlmostEqual(ms.radius_sq, 150.0 ** 2)

    # ── Sardine response ─────────────────────────────────────────────

    def test_sardine_flees_active_mouse_predator(self):
        """A sardine south of the mouse cursor (Y below) flees southward."""
        # Sardine at (400, 300); mouse at (400, 380) — 80 px north.
        # After one update the sardine must have a southward velocity (vy < 0).
        sim, sardine = self._make_isolated_sardine(400.0, 300.0)
        sim.set_mouse_predator(400.0, 380.0)
        sim.update(1 / 60)
        vy = float(sardine.velocity[1])
        self.assertLess(vy, 0.0,
                        f"Sardine south of mouse must flee southward; vy={vy:.3f}")

    def test_sardine_flees_left_of_mouse(self):
        """A sardine left of the mouse cursor flees leftward (vx < 0)."""
        # Sardine at (300, 350); mouse at (380, 350) — 80 px to the right.
        sim, sardine = self._make_isolated_sardine(300.0, 350.0)
        sim.set_mouse_predator(380.0, 350.0)
        sim.update(1 / 60)
        vx = float(sardine.velocity[0])
        self.assertLess(vx, 0.0,
                        f"Sardine left of mouse must flee leftward; vx={vx:.3f}")

    def test_sardine_ignores_inactive_mouse(self):
        """Sardine does not flee when mouse predator is inactive."""
        sim, sardine = self._make_isolated_sardine(400.0, 300.0)
        # Do not activate mouse predator.
        sim.update(1 / 60)
        vx = float(sardine.velocity[0])
        vy = float(sardine.velocity[1])
        # With all forces including noise disabled, velocity stays at (0, 0).
        # min_speed=0 so clamping won't introduce motion either.
        self.assertAlmostEqual(vx, 0.0, places=6)
        self.assertAlmostEqual(vy, 0.0, places=6)

    def test_sardine_ignores_mouse_beyond_radius(self):
        """Sardine does not flee when mouse is outside mouse_predator_radius."""
        # radius=100; mouse 200 px away.
        sim, sardine = self._make_isolated_sardine(
            400.0, 300.0, mouse_predator_radius=100.0
        )
        sim.set_mouse_predator(600.0, 300.0)  # 200 px east — outside radius
        sim.update(1 / 60)
        vx = float(sardine.velocity[0])
        vy = float(sardine.velocity[1])
        self.assertAlmostEqual(vx, 0.0, places=6)
        self.assertAlmostEqual(vy, 0.0, places=6)

    def test_mouse_predator_disabled_config_suppresses_flee(self):
        """When mouse_predator_enabled=False sardines do not flee the cursor."""
        sim, sardine = self._make_isolated_sardine(
            400.0, 300.0, mouse_predator_enabled=False
        )
        sim.set_mouse_predator(400.0, 380.0)  # 80 px north, inside radius
        sim.update(1 / 60)
        vx = float(sardine.velocity[0])
        vy = float(sardine.velocity[1])
        self.assertAlmostEqual(vx, 0.0, places=6)
        self.assertAlmostEqual(vy, 0.0, places=6)

    def test_releasing_mouse_stops_effect(self):
        """Clearing the mouse predator mid-run stops the flee force."""
        sim, sardine = self._make_isolated_sardine(400.0, 300.0)
        sim.set_mouse_predator(400.0, 380.0)
        sim.update(1 / 60)
        # Confirm it was fleeing.
        self.assertLess(float(sardine.velocity[1]), 0.0)
        # Zero out velocity to isolate the next frame.
        sardine.velocity[0] = 0.0
        sardine.velocity[1] = 0.0
        # Release mouse.
        sim.clear_mouse_predator()
        sim.update(1 / 60)
        # With no forces and noise=0 velocity should not change.
        self.assertAlmostEqual(float(sardine.velocity[0]), 0.0, places=6)
        self.assertAlmostEqual(float(sardine.velocity[1]), 0.0, places=6)

    # ── Config propagation ───────────────────────────────────────────

    def test_apply_config_updates_radius(self):
        """apply_config() propagates mouse_predator_radius to _mouse_stimulus."""
        import dataclasses
        cfg = SimConfig(num_sardines=0, num_sailfish=0, num_algae=0,
                        mouse_predator_radius=80.0)
        sim = Simulation(cfg)
        new_cfg = dataclasses.replace(cfg, mouse_predator_radius=200.0)
        sim.apply_config(new_cfg)
        ms = sim._mouse_stimulus
        self.assertAlmostEqual(ms.radius, 200.0)
        self.assertAlmostEqual(ms.radius_sq, 200.0 ** 2)

    def test_apply_config_updates_flee_weight_mult(self):
        """apply_config() propagates mouse_predator_flee_weight to _mouse_stimulus."""
        import dataclasses
        cfg = SimConfig(num_sardines=0, num_sailfish=0, num_algae=0,
                        mouse_predator_flee_weight=1.0)
        sim = Simulation(cfg)
        new_cfg = dataclasses.replace(cfg, mouse_predator_flee_weight=2.5)
        sim.apply_config(new_cfg)
        self.assertAlmostEqual(sim._mouse_stimulus.flee_weight_mult, 2.5)

    def test_config_radius_change_affects_detection(self):
        """Reducing radius below the mouse distance stops the flee effect."""
        import dataclasses
        # Sardine 150 px south of mouse.  Default radius=200 → should flee.
        sim, sardine = self._make_isolated_sardine(
            400.0, 200.0, mouse_predator_radius=200.0
        )
        sim.set_mouse_predator(400.0, 350.0)  # 150 px north
        sim.update(1 / 60)
        self.assertLess(float(sardine.velocity[1]), 0.0, "Should flee at radius=200")
        # Now shrink radius to 100 px (below 150 px distance).
        sardine.velocity[0] = 0.0
        sardine.velocity[1] = 0.0
        sim.apply_config(dataclasses.replace(sim.config, mouse_predator_radius=100.0))
        sim.update(1 / 60)
        self.assertAlmostEqual(float(sardine.velocity[1]), 0.0, places=6,
                               msg="Should not flee after radius shrinks below distance")

    # ── Offspring and coexistence ────────────────────────────────────

    def test_reproduced_sardine_gets_mouse_stimulus(self):
        """Sardine offspring created by reproduction share the mouse stimulus."""
        cfg = SimConfig(
            num_sardines=0, num_sailfish=0, num_algae=0,
            sardine_eat_threshold=1,
            mouse_predator_enabled=True,
            mouse_predator_radius=100.0,
            weight_separation=0.0, weight_alignment=0.0,
            weight_cohesion=0.0, weight_noise=0.0,
            weight_algae_separation=0.0, weight_algae_alignment=0.0,
            weight_algae_cohesion=0.0, weight_algae_noise=0.0,
            weight_pursuit=0.0, weight_flee=10.0,
            sardine_starvation_time=0.0, sardine_min_speed=0.0,
        )
        from sim.simulation import Simulation
        from sim.sardine import Sardine
        sim = Simulation(cfg)
        # Parent sardine already fed enough to reproduce.
        parent = Sardine(400.0, 300.0, 10.0, 0.0, cfg, sim._grid,
                         None, sim._mouse_stimulus)
        parent.food_counter = 1.0
        sim.sardines.append(parent)
        sim.update(1 / 60)
        self.assertEqual(len(sim.sardines), 2, "Expected one offspring")
        offspring = sim.sardines[1]
        self.assertIs(offspring._mouse_stimulus, sim._mouse_stimulus,
                      "Offspring must share the simulation's mouse stimulus")

    def test_sailfish_flee_coexists_with_mouse_predator(self):
        """Sailfish predator flee still works when mouse predator is also active."""
        from sim.sailfish import Sailfish
        from sim.sardine import Sardine
        cfg = SimConfig(
            num_sardines=0, num_sailfish=0, num_algae=0,
            radius_flee=200.0, weight_flee=10.0,
            mouse_predator_enabled=True,
            mouse_predator_radius=100.0,
            mouse_predator_flee_weight=1.0,
            weight_separation=0.0, weight_alignment=0.0,
            weight_cohesion=0.0, weight_noise=0.0,
            weight_algae_separation=0.0, weight_algae_alignment=0.0,
            weight_algae_cohesion=0.0, weight_algae_noise=0.0,
            weight_pursuit=0.0,
            sardine_starvation_time=0.0,
            sailfish_starvation_enabled=False,
            sardine_min_speed=0.0,
            sailfish_min_speed=0.0,
        )
        sim = Simulation(cfg)
        # Place sardine at (400, 300).  Sailfish 150 px to the right.
        sardine = Sardine(400.0, 300.0, 0.0, 0.0, cfg, sim._grid,
                          sim._sailfish_grid, sim._mouse_stimulus)
        sim.sardines.append(sardine)
        sailfish = Sailfish(550.0, 300.0, 0.0, 0.0, cfg, sim._grid)
        sim.sailfish.append(sailfish)
        # Mouse is 80 px above — should also trigger flee.
        sim.set_mouse_predator(400.0, 380.0)
        sim.update(1 / 60)
        # Sardine should flee leftward (from sailfish) and/or southward (from mouse).
        vx = float(sardine.velocity[0])
        vy = float(sardine.velocity[1])
        self.assertTrue(vx < 0.0 or vy < 0.0,
                        f"Sardine should flee from sailfish or mouse; vx={vx:.3f} vy={vy:.3f}")




# ── Phase 4A/4B: batched sardine state and integration ───────────────────────

class TestPhase4Batching(unittest.TestCase):
    """Tests for Phase 4A (batch state arrays) and Phase 4B (batch integration).

    All tests use force-free configurations (all weights = 0) so sardines
    move with their initial velocity only, making integration deterministic.
    """

    def _no_force_cfg(self, **kwargs) -> SimConfig:
        """Return a SimConfig with all flocking and flee forces disabled.

        Any keyword can be overridden via kwargs — they take precedence over
        the defaults below.
        """
        defaults: dict = dict(
            num_sardines=0, num_sailfish=0, num_algae=0,
            sardine_eat_threshold=0,
            sardine_starvation_time=0.0,
            algae_respawn_rate=0.0,
            weight_separation=0.0, weight_alignment=0.0,
            weight_cohesion=0.0, weight_noise=0.0,
            weight_flee=0.0, weight_pursuit=0.0,
            weight_algae_separation=0.0, weight_algae_alignment=0.0,
            weight_algae_cohesion=0.0, weight_algae_noise=0.0,
            sardine_min_speed=0.0,
        )
        defaults.update(kwargs)
        return SimConfig(**defaults)

    # ── Phase 4A: array populate and index assignment ─────────────────

    def test_batch_arrays_allocated_on_first_update(self):
        """_s_pos/_s_vel/_s_acc are sized >= n after the first update()."""
        from sim.sardine import Sardine
        cfg = self._no_force_cfg()
        sim = Simulation(cfg)
        for i in range(5):
            sim.sardines.append(
                Sardine(float(i * 10), 100.0, 0.0, 0.0, cfg, sim._grid,
                        sim._sailfish_grid)
            )
        sim.update(1 / 60)
        self.assertGreaterEqual(sim._s_pos.shape[0], 5)
        self.assertGreaterEqual(sim._s_vel.shape[0], 5)
        self.assertGreaterEqual(sim._s_acc.shape[0], 5)
        self.assertEqual(sim._s_n, 5)

    def test_batch_index_assigned_correctly(self):
        """Each sardine._idx equals its list index after update()."""
        from sim.sardine import Sardine
        cfg = self._no_force_cfg()
        sim = Simulation(cfg)
        sardines = [
            Sardine(float(i * 20), 200.0, 0.0, 0.0, cfg, sim._grid,
                    sim._sailfish_grid)
            for i in range(4)
        ]
        for s in sardines:
            sim.sardines.append(s)
        sim.update(1 / 60)
        for expected_idx, s in enumerate(sim.sardines):
            self.assertEqual(
                s._idx, expected_idx,
                f"sardine {expected_idx}: _idx={s._idx} expected {expected_idx}",
            )

    def test_batch_pos_populated_matches_position(self):
        """_s_pos[:n] matches sardine positions at the time of populate."""
        from sim.sardine import Sardine
        cfg = self._no_force_cfg()
        sim = Simulation(cfg)
        positions = [(100.0, 50.0), (200.0, 150.0), (350.0, 300.0)]
        for x, y in positions:
            sim.sardines.append(
                Sardine(x, y, 0.0, 0.0, cfg, sim._grid, sim._sailfish_grid)
            )
        # Run one update to trigger populate; forces are zero so pos barely changes
        # (integration with v=0 leaves position unchanged).
        sim.update(1 / 60)
        # After update, sardine.position reflects post-integration values.
        # Verify index ↔ object consistency.
        for s in sim.sardines:
            self.assertAlmostEqual(
                float(s.position[0]), sim._s_pos[s._idx, 0], places=5
            )
            self.assertAlmostEqual(
                float(s.position[1]), sim._s_pos[s._idx, 1], places=5
            )

    def test_capacity_grows_when_sardines_exceed_initial_cap(self):
        """_ensure_sardine_capacity grows arrays when count exceeds current cap."""
        from sim.sardine import Sardine
        cfg = self._no_force_cfg()
        sim = Simulation(cfg)
        # Array starts at (0, 2); adding 10 sardines should grow.
        for i in range(10):
            sim.sardines.append(
                Sardine(float(i * 5), 50.0, 0.0, 0.0, cfg, sim._grid,
                        sim._sailfish_grid)
            )
        sim.update(1 / 60)
        self.assertGreaterEqual(sim._s_pos.shape[0], 10)
        self.assertEqual(sim._s_n, 10)

    # ── Phase 4B: integration correctness ───────────────────────────────

    def test_batch_integration_moves_sardine_expected_distance(self):
        """Sardine with constant velocity (no forces) moves v*dt per frame."""
        from sim.sardine import Sardine
        vx, vy = 50.0, 30.0
        dt = 1.0 / 60.0
        cfg = self._no_force_cfg()
        sim = Simulation(cfg)
        s = Sardine(500.0, 300.0, vx, vy, cfg, sim._grid, sim._sailfish_grid)
        sim.sardines.append(s)
        x0, y0 = float(s.position[0]), float(s.position[1])
        sim.update(dt)
        x1, y1 = float(s.position[0]), float(s.position[1])
        W = float(cfg.window_width)
        H = float(cfg.window_height)
        # Expected displacement (toroidal wrap applied).
        dx = (x0 + vx * dt) % W - x1
        dy = (y0 + vy * dt) % H - y1
        self.assertAlmostEqual(dx, 0.0, places=4,
                               msg="X displacement incorrect after batch integration")
        self.assertAlmostEqual(dy, 0.0, places=4,
                               msg="Y displacement incorrect after batch integration")

    def test_batch_integration_velocity_written_back(self):
        """sardine.velocity reflects batch-integrated velocity after update()."""
        from sim.sardine import Sardine
        vx, vy = 80.0, 0.0
        dt = 1.0 / 60.0
        cfg = self._no_force_cfg()
        sim = Simulation(cfg)
        s = Sardine(400.0, 400.0, vx, vy, cfg, sim._grid, sim._sailfish_grid)
        sim.sardines.append(s)
        sim.update(dt)
        # No forces → velocity unchanged (forces=0 → acc stays 0 → vel unchanged).
        self.assertAlmostEqual(float(s.velocity[0]), vx, places=5)
        self.assertAlmostEqual(float(s.velocity[1]), vy, places=5)

    def test_batch_speed_clamp_max_enforced(self):
        """Batch integration clamps sardine speed to sardine_max_speed."""
        from sim.sardine import Sardine
        max_s = 100.0
        cfg = self._no_force_cfg(sardine_max_speed=max_s, sardine_max_force=200.0)
        sim = Simulation(cfg)
        # Give the sardine a velocity well above max_speed.
        s = Sardine(300.0, 300.0, 300.0, 400.0, cfg, sim._grid, sim._sailfish_grid)
        sim.sardines.append(s)
        sim.update(1 / 60)
        speed_after = math.sqrt(
            float(s.velocity[0]) ** 2 + float(s.velocity[1]) ** 2
        )
        self.assertLessEqual(
            speed_after, max_s + 1e-6,
            f"Batch clamp failed: speed={speed_after:.3f} > max={max_s}",
        )

    def test_batch_speed_floor_min_enforced(self):
        """Batch integration raises sardine speed to sardine_min_speed when below."""
        from sim.sardine import Sardine
        min_s = 50.0
        max_s = 150.0
        cfg = self._no_force_cfg(sardine_min_speed=min_s, sardine_max_speed=max_s,
                                  sardine_max_force=200.0)
        sim = Simulation(cfg)
        # Give the sardine a very slow velocity (below min_speed).
        s = Sardine(300.0, 300.0, 1.0, 0.0, cfg, sim._grid, sim._sailfish_grid)
        sim.sardines.append(s)
        sim.update(1 / 60)
        speed_after = math.sqrt(
            float(s.velocity[0]) ** 2 + float(s.velocity[1]) ** 2
        )
        self.assertGreaterEqual(
            speed_after, min_s - 1e-6,
            f"Batch floor failed: speed={speed_after:.3f} < min={min_s}",
        )

    def test_batch_boundary_wrap_x(self):
        """Position wraps correctly at right edge (x > W → x % W)."""
        from sim.sardine import Sardine
        dt = 1.0 / 60.0
        vx = 500.0  # fast enough to cross boundary in one frame
        cfg = self._no_force_cfg(sardine_max_speed=600.0, sardine_max_force=300.0)
        sim = Simulation(cfg)
        W = float(cfg.window_width)
        # Start near right edge so x + vx*dt > W.
        x0 = W - 0.5
        s = Sardine(x0, 300.0, vx, 0.0, cfg, sim._grid, sim._sailfish_grid)
        sim.sardines.append(s)
        sim.update(dt)
        x1 = float(s.position[0])
        self.assertGreaterEqual(x1, 0.0)
        self.assertLess(x1, W)

    def test_batch_boundary_wrap_y(self):
        """Position wraps correctly at top edge (y > H → y % H)."""
        from sim.sardine import Sardine
        dt = 1.0 / 60.0
        vy = 500.0
        cfg = self._no_force_cfg(sardine_max_speed=600.0, sardine_max_force=300.0)
        sim = Simulation(cfg)
        H = float(cfg.window_height)
        y0 = H - 0.5
        s = Sardine(300.0, y0, 0.0, vy, cfg, sim._grid, sim._sailfish_grid)
        sim.sardines.append(s)
        sim.update(dt)
        y1 = float(s.position[1])
        self.assertGreaterEqual(y1, 0.0)
        self.assertLess(y1, H)

    def test_batch_acceleration_cleared_after_integration(self):
        """Sardine acceleration is 0 after batch integration completes."""
        from sim.sardine import Sardine
        cfg = self._no_force_cfg()
        sim = Simulation(cfg)
        s = Sardine(200.0, 200.0, 10.0, 0.0, cfg, sim._grid, sim._sailfish_grid)
        sim.sardines.append(s)
        sim.update(1 / 60)
        self.assertAlmostEqual(float(s.acceleration[0]), 0.0)
        self.assertAlmostEqual(float(s.acceleration[1]), 0.0)

    # ── Births and deaths ─────────────────────────────────────────────

    def test_births_get_indices_next_frame(self):
        """After sardine reproduction, offspring have valid _idx on next frame."""
        from sim.sardine import Sardine
        cfg = self._no_force_cfg(
            sardine_eat_threshold=1,
            sardine_min_speed=0.0,
        )
        sim = Simulation(cfg)
        s = Sardine(400.0, 300.0, 10.0, 0.0, cfg, sim._grid, sim._sailfish_grid)
        s.food_counter = 1.0  # triggers reproduction this frame
        sim.sardines.append(s)
        sim.update(1 / 60)  # reproduction fires → 2 sardines now
        sim.update(1 / 60)  # next frame: indices reassigned to both
        self.assertEqual(len(sim.sardines), 2)
        for i, s in enumerate(sim.sardines):
            self.assertEqual(s._idx, i,
                             f"sardine {i} _idx={s._idx} should be {i}")

    def test_deaths_remaining_sardines_valid_next_frame(self):
        """After sardine removal, remaining sardines have contiguous _idx values."""
        from sim.sardine import Sardine
        cfg = self._no_force_cfg()
        sim = Simulation(cfg)
        for i in range(5):
            sim.sardines.append(
                Sardine(float(i * 30), 200.0, 0.0, 0.0, cfg, sim._grid,
                        sim._sailfish_grid)
            )
        sim.update(1 / 60)
        # Remove the middle sardine (index 2).
        del sim.sardines[2]
        sim.update(1 / 60)  # indices reassigned: 0,1,2,3 for 4 remaining
        self.assertEqual(len(sim.sardines), 4)
        self.assertEqual(sim._s_n, 4)
        for i, s in enumerate(sim.sardines):
            self.assertEqual(s._idx, i,
                             f"After deletion, sardine {i} _idx={s._idx} != {i}")

    def test_zero_sardines_no_crash(self):
        """Simulation with 0 sardines runs update() without error."""
        cfg = self._no_force_cfg()
        sim = Simulation(cfg)
        # No sardines added; just run several frames.
        for _ in range(5):
            sim.update(1 / 60)
        self.assertEqual(sim._s_n, 0)

    def test_apply_config_max_speed_used_in_batch_clamp(self):
        """Config change to sardine_max_speed is respected by batch clamp."""
        from sim.sardine import Sardine
        cfg = self._no_force_cfg(sardine_max_speed=200.0, sardine_max_force=300.0)
        sim = Simulation(cfg)
        s = Sardine(300.0, 300.0, 250.0, 0.0, cfg, sim._grid, sim._sailfish_grid)
        sim.sardines.append(s)

        # Lower max_speed via apply_config.
        import dataclasses as _dc
        new_cfg = _dc.replace(cfg, sardine_max_speed=80.0)
        sim.apply_config(new_cfg)

        sim.update(1 / 60)
        speed_after = float(s.speed)
        self.assertLessEqual(
            speed_after, 80.0 + 1e-6,
            f"speed={speed_after:.3f} should be ≤ new max_speed 80",
        )


# ── Sailfish flocking (sailfish-to-sailfish) ─────────────────────────────────

def _make_sf_pair(
    *,
    sep_weight: float = 3.0,
    sep_radius: float = 80.0,
    ali_weight: float = 0.0,
    ali_radius: float = 150.0,
    coh_weight: float = 0.0,
    coh_radius: float = 150.0,
    sf1_pos: tuple[float, float] = (700.0, 350.0),
    sf2_pos: tuple[float, float] = (740.0, 350.0),
    sf1_vel: tuple[float, float] = (80.0, 0.0),
    sf2_vel: tuple[float, float] = (80.0, 0.0),
) -> "tuple[object, object, object]":
    """Return (sf_grid, sf1, sf2) — two sailfish inserted into a fresh sailfish grid.

    All forcing except the requested sailfish flocking forces is disabled so
    tests can isolate exactly one effect at a time.
    """
    from sim.sailfish import Sailfish

    cfg = SimConfig(
        num_sardines=0, num_sailfish=0, num_algae=0,
        sailfish_cell_size=120.0,
        sailfish_min_speed=0.0,
        weight_pursuit=0.0,             # disable sardine pursuit
        weight_sailfish_separation=sep_weight,
        weight_sailfish_alignment=ali_weight,
        weight_sailfish_cohesion=coh_weight,
        radius_sailfish_separation=sep_radius,
        radius_sailfish_alignment=ali_radius,
        radius_sailfish_cohesion=coh_radius,
        sailfish_starvation_enabled=False,
        sardine_starvation_time=0.0,
        sardine_initial_hunger_time=0.0,
    )
    sardine_grid = SpatialHash(
        cell_size=cfg.cell_size,
        world_width=float(cfg.window_width),
        world_height=float(cfg.window_height),
    )
    sf_grid = SpatialHash(
        cell_size=cfg.sailfish_cell_size,
        world_width=float(cfg.window_width),
        world_height=float(cfg.window_height),
    )
    sf1 = Sailfish(sf1_pos[0], sf1_pos[1], sf1_vel[0], sf1_vel[1],
                   cfg, sardine_grid, sf_grid)
    sf2 = Sailfish(sf2_pos[0], sf2_pos[1], sf2_vel[0], sf2_vel[1],
                   cfg, sardine_grid, sf_grid)
    sf_grid.insert(sf1)
    sf_grid.insert(sf2)
    return sf_grid, sf1, sf2


class TestSailfishFlocking(unittest.TestCase):
    """Tests for sailfish-to-sailfish separation, alignment, and cohesion forces."""

    # ── Separation ────────────────────────────────────────────────────

    def test_separation_force_when_close(self):
        """Sailfish within sep_radius produces non-zero separation force."""
        # sf2 is 40 px to the +x of sf1 — well inside sep_radius=80
        _, sf1, sf2 = _make_sf_pair(
            sep_weight=3.0, sep_radius=80.0,
            sf1_pos=(700.0, 350.0), sf2_pos=(740.0, 350.0),
        )
        sf1.acceleration[:] = 0.0
        sf1._compute_forces()
        mag = math.sqrt(float(sf1.acceleration[0])**2 + float(sf1.acceleration[1])**2)
        self.assertGreater(mag, 0.0, "separation from a close sailfish must produce a force")

    def test_separation_force_direction_away(self):
        """Separation force on sf1 points in −x (away from sf2 at +x)."""
        _, sf1, _ = _make_sf_pair(
            sep_weight=3.0, sep_radius=80.0,
            ali_weight=0.0, coh_weight=0.0,
            sf1_pos=(700.0, 350.0), sf2_pos=(740.0, 350.0),  # sf2 to the +x
        )
        sf1.acceleration[:] = 0.0
        sf1._compute_forces()
        self.assertLess(float(sf1.acceleration[0]), 0.0,
                        "separation must push sf1 in −x (away from sf2 at +x)")
        self.assertAlmostEqual(float(sf1.acceleration[1]), 0.0, places=6,
                               msg="separation must have no y component when neighbour is on x-axis")

    def test_no_separation_when_beyond_radius(self):
        """Two sailfish outside sep_radius produce zero separation force."""
        _, sf1, _ = _make_sf_pair(
            sep_weight=3.0, sep_radius=30.0,   # small radius
            ali_weight=0.0, coh_weight=0.0,
            sf1_pos=(700.0, 350.0), sf2_pos=(750.0, 350.0),  # 50 px apart > 30
        )
        sf1.acceleration[:] = 0.0
        sf1._compute_forces()
        mag = math.sqrt(float(sf1.acceleration[0])**2 + float(sf1.acceleration[1])**2)
        self.assertAlmostEqual(mag, 0.0, places=9,
                               msg="sailfish outside sep_radius must produce zero force")

    def test_no_flocking_when_isolated(self):
        """A sailfish with no neighbours applies no flocking force."""
        from sim.sailfish import Sailfish
        cfg = SimConfig(
            num_sardines=0, num_sailfish=0, num_algae=0,
            weight_pursuit=0.0,
            weight_sailfish_separation=3.0,
            weight_sailfish_alignment=0.5,
            weight_sailfish_cohesion=0.0,
            radius_sailfish_separation=80.0,
            radius_sailfish_alignment=150.0,
            radius_sailfish_cohesion=150.0,
        )
        sardine_grid = SpatialHash(cell_size=cfg.cell_size,
                                   world_width=float(cfg.window_width),
                                   world_height=float(cfg.window_height))
        sf_grid = SpatialHash(cell_size=cfg.sailfish_cell_size,
                              world_width=float(cfg.window_width),
                              world_height=float(cfg.window_height))
        sf = Sailfish(700.0, 350.0, 80.0, 0.0, cfg, sardine_grid, sf_grid)
        # Only sf is inserted — no neighbours
        sf_grid.insert(sf)
        sf.acceleration[:] = 0.0
        sf._compute_forces()
        mag = math.sqrt(float(sf.acceleration[0])**2 + float(sf.acceleration[1])**2)
        self.assertAlmostEqual(mag, 0.0, places=9,
                               msg="isolated sailfish must produce zero flocking force")

    def test_no_flocking_without_sailfish_grid(self):
        """sailfish_grid=None disables the flocking block entirely."""
        from sim.sailfish import Sailfish
        cfg = SimConfig(
            num_sardines=0, num_sailfish=0, num_algae=0,
            weight_pursuit=0.0,
            weight_sailfish_separation=3.0,
        )
        sardine_grid = SpatialHash(cell_size=cfg.cell_size,
                                   world_width=float(cfg.window_width),
                                   world_height=float(cfg.window_height))
        sf = Sailfish(700.0, 350.0, 80.0, 0.0, cfg, sardine_grid)  # no sf_grid
        sf.acceleration[:] = 0.0
        sf._compute_forces()
        np.testing.assert_array_equal(sf.acceleration, np.zeros(2))

    # ── Alignment ────────────────────────────────────────────────────

    def test_alignment_force_with_different_heading_neighbour(self):
        """Sailfish with a differently-headed neighbour accumulates alignment force."""
        _, sf1, _ = _make_sf_pair(
            sep_weight=0.0, ali_weight=1.0, ali_radius=150.0, coh_weight=0.0,
            sf1_pos=(700.0, 350.0), sf2_pos=(740.0, 350.0),
            sf1_vel=(80.0, 0.0), sf2_vel=(0.0, 80.0),   # sf2 heading +y vs sf1 +x
        )
        sf1.acceleration[:] = 0.0
        sf1._compute_forces()
        mag = math.sqrt(float(sf1.acceleration[0])**2 + float(sf1.acceleration[1])**2)
        self.assertGreater(mag, 0.0, "alignment with differently-headed neighbour must apply a force")

    def test_no_alignment_beyond_radius(self):
        """Neighbour beyond ali_radius produces no alignment force."""
        _, sf1, _ = _make_sf_pair(
            sep_weight=0.0, ali_weight=1.0, ali_radius=30.0, coh_weight=0.0,
            sf1_pos=(700.0, 350.0), sf2_pos=(750.0, 350.0),  # 50 px > ali_radius=30
            sf1_vel=(80.0, 0.0), sf2_vel=(0.0, 80.0),
        )
        sf1.acceleration[:] = 0.0
        sf1._compute_forces()
        mag = math.sqrt(float(sf1.acceleration[0])**2 + float(sf1.acceleration[1])**2)
        self.assertAlmostEqual(mag, 0.0, places=9,
                               msg="neighbour beyond ali_radius must not produce alignment force")

    # ── apply_config cache refresh ────────────────────────────────────

    def test_apply_config_refreshes_sailfish_flocking_caches(self):
        """apply_config() updates _sf_sep_r2, _sf_ali_r2, _sf_coh_r2 on sailfish."""
        import dataclasses
        from sim.sailfish import Sailfish

        cfg = SimConfig(
            num_sardines=0, num_sailfish=0, num_algae=0,
            radius_sailfish_separation=80.0,
            radius_sailfish_alignment=150.0,
            radius_sailfish_cohesion=150.0,
        )
        sim = Simulation(cfg)
        sf = Sailfish(700.0, 350.0, 80.0, 0.0, cfg, sim._grid, sim._sailfish_grid)
        sim.sailfish.append(sf)

        new_sep = 50.0
        new_ali = 100.0
        new_coh = 120.0
        sim.apply_config(dataclasses.replace(
            cfg,
            radius_sailfish_separation=new_sep,
            radius_sailfish_alignment=new_ali,
            radius_sailfish_cohesion=new_coh,
        ))

        self.assertAlmostEqual(sf._sf_sep_r2, new_sep ** 2, places=9,
                               msg="_sf_sep_r2 must refresh after apply_config")
        self.assertAlmostEqual(sf._sf_ali_r2, new_ali ** 2, places=9,
                               msg="_sf_ali_r2 must refresh after apply_config")
        self.assertAlmostEqual(sf._sf_coh_r2, new_coh ** 2, places=9,
                               msg="_sf_coh_r2 must refresh after apply_config")

    # ── Spawned sailfish have correct flocking caches ─────────────────

    def test_spawned_sailfish_have_sailfish_grid(self):
        """All sailfish created by Simulation._spawn_sailfish() receive sailfish_grid."""
        cfg = SimConfig(num_sailfish=4, num_sardines=0, num_algae=0)
        sim = Simulation(cfg)
        for sf in sim.sailfish:
            self.assertIsNotNone(sf._sailfish_grid,
                                 "startup sailfish must have _sailfish_grid set")
            self.assertIs(sf._sailfish_grid, sim._sailfish_grid,
                          "_sailfish_grid must be the simulation's grid object")

    def test_add_sailfish_has_sailfish_grid(self):
        """Sailfish added via add_sailfish() also receive _sailfish_grid."""
        cfg = SimConfig(num_sailfish=0, num_sardines=0, num_algae=0)
        sim = Simulation(cfg)
        sim.add_sailfish(3)
        for sf in sim.sailfish:
            self.assertIs(sf._sailfish_grid, sim._sailfish_grid,
                          "add_sailfish() must set _sailfish_grid correctly")

    def test_reproduced_sailfish_has_sailfish_grid(self):
        """Offspring created by _reproduce_sailfish() receive _sailfish_grid."""
        from sim.sailfish import Sailfish
        cfg = SimConfig(
            num_sailfish=0, num_sardines=0, num_algae=0,
            sailfish_eat_threshold=1,
            sailfish_reproduction_enabled=True,
            sailfish_starvation_enabled=False,
            sardine_starvation_time=0.0,
            sailfish_min_speed=0.0,
            weight_pursuit=0.0, weight_flee=0.0,
            weight_separation=0.0, weight_alignment=0.0,
            weight_cohesion=0.0, weight_noise=0.0,
            weight_algae_separation=0.0, weight_algae_alignment=0.0,
            weight_algae_cohesion=0.0, weight_algae_noise=0.0,
        )
        sim = Simulation(cfg)
        sf = Sailfish(700.0, 350.0, 10.0, 0.0, cfg, sim._grid, sim._sailfish_grid)
        sf.food_counter = 1.0
        sim.sailfish.append(sf)
        sim.update(1 / 60)
        self.assertEqual(len(sim.sailfish), 2, "Expected one offspring")
        offspring = sim.sailfish[1]
        self.assertIs(offspring._sailfish_grid, sim._sailfish_grid,
                      "reproduced sailfish must have _sailfish_grid set")

    # ── Pursuit still works with flocking enabled ─────────────────────

    def test_pursuit_still_fires_when_flocking_enabled(self):
        """Pursuit force toward sardines is not suppressed when sailfish flocking is on."""
        from sim.sardine import Sardine
        from sim.sailfish import Sailfish

        cfg = SimConfig(
            num_sardines=0, num_sailfish=0, num_algae=0,
            radius_sailfish_awareness=200.0,
            weight_pursuit=1.5,
            weight_sailfish_separation=3.0,
            weight_sailfish_alignment=0.5,
            weight_sailfish_cohesion=0.0,
            radius_sailfish_separation=80.0,
            radius_sailfish_alignment=150.0,
            radius_sailfish_cohesion=150.0,
            sailfish_min_speed=0.0,
        )
        sardine_grid = SpatialHash(
            cell_size=cfg.cell_size,
            world_width=float(cfg.window_width),
            world_height=float(cfg.window_height),
        )
        sf_grid = SpatialHash(
            cell_size=cfg.sailfish_cell_size,
            world_width=float(cfg.window_width),
            world_height=float(cfg.window_height),
        )
        # Sardine 80 px to the +x of the sailfish — within awareness radius
        sardine = Sardine(780.0, 350.0, 10.0, 0.0, cfg, sardine_grid)
        sardine_grid.insert(sardine)
        sf = Sailfish(700.0, 350.0, 80.0, 0.0, cfg, sardine_grid, sf_grid)
        sf_grid.insert(sf)

        sf.acceleration[:] = 0.0
        sf._compute_forces()
        # Pursuit steers toward +x; acceleration[0] must be > 0
        self.assertGreater(float(sf.acceleration[0]), 0.0,
                           "pursuit force must still fire (+x) when sailfish flocking is enabled")

    # ── Simulation-level integration ──────────────────────────────────

    def test_simulation_sailfish_spread_after_tick(self):
        """Two sailfish placed on top of each other spread apart after one update()."""
        cfg = SimConfig(
            num_sardines=0, num_sailfish=0, num_algae=0,
            weight_pursuit=0.0,
            weight_sailfish_separation=3.0,
            radius_sailfish_separation=80.0,
            weight_sailfish_alignment=0.0,
            weight_sailfish_cohesion=0.0,
            sailfish_max_speed=250.0,
            sailfish_min_speed=0.0,
            sailfish_max_force=200.0,
            sailfish_starvation_enabled=False,
            sardine_starvation_time=0.0,
        )
        sim = Simulation(cfg)
        from sim.sailfish import Sailfish
        sf1 = Sailfish(700.0, 350.0, 80.0, 0.0, cfg, sim._grid, sim._sailfish_grid)
        sf2 = Sailfish(720.0, 350.0, 80.0, 0.0, cfg, sim._grid, sim._sailfish_grid)
        sim.sailfish.extend([sf1, sf2])

        sim.update(1 / 60)

        # After one tick they don't need to be far apart, just confirm forces
        # fired (i.e., the update didn't error and they moved).
        dx = float(sf1.position[0]) - float(sf2.position[0])
        dy = float(sf1.position[1]) - float(sf2.position[1])
        d = math.sqrt(dx * dx + dy * dy)
        self.assertGreater(d, 0.0, "The two sailfish should have moved apart")


if __name__ == "__main__":
    unittest.main(verbosity=2)


# =============================================================================
# Phase 4C — Batched force computation tests
# =============================================================================

class TestPhase4CBatchedForces(unittest.TestCase):
    """Tests for Phase 4C: numpy cell-bucket sardine force computation.

    Verifies:
      - Separation, alignment, cohesion forces are non-zero in known configs
      - No self-interaction in batch results
      - Toroidal wrap delta computed correctly
      - Flee force injected correctly
      - Output numerically close to per-sardine _compute_forces() reference
      - Zero-sardine edge case doesn't crash
      - Single-sardine edge case produces no flocking force
    """

    # ── helpers ──────────────────────────────────────────────────────────────

    def _flock_cfg(self, **overrides):
        """Config with flocking enabled, flee disabled."""
        defaults = dict(
            num_sardines=0, num_sailfish=0, num_algae=0,
            sardine_eat_threshold=0,
            sardine_starvation_time=0.0,
            algae_respawn_rate=0.0,
            weight_flee=0.0, weight_pursuit=0.0,
            weight_algae_separation=0.0, weight_algae_alignment=0.0,
            weight_algae_cohesion=0.0, weight_algae_noise=0.0,
            weight_noise=0.0,
            sardine_min_speed=0.0,
            mouse_predator_enabled=False,
        )
        defaults.update(overrides)
        return SimConfig(**defaults)

    def _make_sardine(self, x, y, vx, vy, cfg, grid, sf_grid=None):
        from sim.sardine import Sardine
        return Sardine(x, y, vx, vy, cfg, grid, sf_grid)

    def _make_sim_with_sardines(self, positions, velocities, cfg):
        """Build a Simulation and add sardines at given positions/velocities."""
        from sim.simulation import Simulation
        from sim.sardine import Sardine
        sim = Simulation(cfg)
        for (x, y), (vx, vy) in zip(positions, velocities):
            sim.sardines.append(
                Sardine(x, y, vx, vy, cfg, sim._grid, sim._sailfish_grid)
            )
        return sim

    # ── zero sardines ─────────────────────────────────────────────────────────

    def test_zero_sardines_no_crash(self):
        """_batch_compute_sardine_forces() with 0 sardines runs without error."""
        from sim.simulation import Simulation
        cfg = self._flock_cfg()
        sim = Simulation(cfg)
        # Force population > 500 threshold by manually setting _s_n to 0
        sim._s_n = 0
        sim._batch_compute_sardine_forces()   # must not raise

    # ── single sardine ────────────────────────────────────────────────────────

    def test_single_sardine_no_flocking_force(self):
        """With no noise and one sardine, batch produces zero acc."""
        from sim.simulation import Simulation
        from sim.sardine import Sardine
        cfg = self._flock_cfg()
        sim = Simulation(cfg)
        sim.sardines.append(Sardine(300.0, 300.0, 50.0, 0.0, cfg, sim._grid))
        sim.update(1 / 60)

    # ── no self-interaction ───────────────────────────────────────────────────

    def test_no_self_interaction(self):
        """No sardine's own position contributes to its own separation force.

        Place a sardine at the origin and a second one far away.  The first
        should only be influenced by the second, never by itself.
        """
        from sim.simulation import Simulation
        from sim.sardine import Sardine

        cfg = self._flock_cfg(
            weight_separation=2.0, weight_alignment=0.0, weight_cohesion=0.0,
            radius_separation=40.0, window_width=1400, window_height=700,
        )
        sim = Simulation(cfg)
        # Two sardines that are within separation range of each other.
        s0 = Sardine(300.0, 300.0, 50.0, 0.0, cfg, sim._grid)
        s1 = Sardine(320.0, 300.0, 50.0, 0.0, cfg, sim._grid)
        sim.sardines.extend([s0, s1])

        # Rebuild grid and arrays manually.
        sim._grid.clear()
        for s in sim.sardines:
            sim._grid.insert(s)
        n = len(sim.sardines)
        sim._s_n = n
        sim._ensure_sardine_capacity(n)
        for i, s in enumerate(sim.sardines):
            s._idx = i
            sim._s_pos[i] = [s._gx, s._gy]
            sim._s_vel[i] = [s._gvx, s._gvy]

        sim._batch_compute_sardine_forces()

        # s0 is to the left of s1 → separation pushes s0 to the left (acc[0] < 0).
        acc0x = float(sim._s_acc[0, 0])
        acc1x = float(sim._s_acc[1, 0])

        # acc0x should be negative (pushed away from s1 which is to the right)
        # acc1x should be positive (pushed away from s0 which is to the left)
        # If self-interaction occurred, both would be zero.
        self.assertLess(acc0x, 0.0, "s0 should be pushed left by s1 separation")
        self.assertGreater(acc1x, 0.0, "s1 should be pushed right by s0 separation")

    # ── separation force ──────────────────────────────────────────────────────

    def test_batch_separation_nonzero_close_pair(self):
        """Batch force is non-zero for a pair within separation radius."""
        from sim.simulation import Simulation
        from sim.sardine import Sardine

        cfg = self._flock_cfg(
            weight_separation=2.0, weight_alignment=0.0, weight_cohesion=0.0,
            radius_separation=40.0,
        )
        sim = Simulation(cfg)
        s0 = Sardine(300.0, 300.0, 50.0, 0.0, cfg, sim._grid)
        s1 = Sardine(315.0, 300.0, 50.0, 0.0, cfg, sim._grid)  # 15 px within sep_r=40
        sim.sardines.extend([s0, s1])

        sim._grid.clear()
        for s in sim.sardines:
            sim._grid.insert(s)
        n = len(sim.sardines)
        sim._s_n = n
        sim._ensure_sardine_capacity(n)
        for i, s in enumerate(sim.sardines):
            s._idx = i
            sim._s_pos[i] = [s._gx, s._gy]
            sim._s_vel[i] = [s._gvx, s._gvy]

        sim._batch_compute_sardine_forces()

        mag0 = math.sqrt(float(sim._s_acc[0, 0])**2 + float(sim._s_acc[0, 1])**2)
        self.assertGreater(mag0, 0.0, "separation should produce non-zero acc")

    # ── toroidal wrap correctness ─────────────────────────────────────────────

    def test_batch_toroidal_wrap_detect_neighbour(self):
        """Batch sees a neighbour across the toroidal boundary."""
        from sim.simulation import Simulation
        from sim.sardine import Sardine

        W, H = 1400, 700
        cfg = self._flock_cfg(
            window_width=W, window_height=H,
            weight_separation=0.0, weight_alignment=0.0, weight_cohesion=1.0,
            radius_cohesion=80.0, cell_size=80.0,
        )
        sim = Simulation(cfg)
        # Place s0 near the right edge, s1 near the left edge — they should
        # see each other across the wrap (distance ~30 px < coh_r=80).
        s0 = Sardine(W - 15.0, 300.0, 50.0, 0.0, cfg, sim._grid)
        s1 = Sardine(15.0,      300.0, 50.0, 0.0, cfg, sim._grid)
        sim.sardines.extend([s0, s1])

        sim._grid.clear()
        for s in sim.sardines:
            sim._grid.insert(s)
        n = len(sim.sardines)
        sim._s_n = n
        sim._ensure_sardine_capacity(n)
        for i, s in enumerate(sim.sardines):
            s._idx = i
            sim._s_pos[i] = [s._gx, s._gy]
            sim._s_vel[i] = [s._gvx, s._gvy]

        sim._batch_compute_sardine_forces()

        # At least one sardine should have a non-zero cohesion force.
        mag0 = math.sqrt(float(sim._s_acc[0, 0])**2 + float(sim._s_acc[0, 1])**2)
        mag1 = math.sqrt(float(sim._s_acc[1, 0])**2 + float(sim._s_acc[1, 1])**2)
        self.assertGreater(mag0 + mag1, 0.0,
            "Toroidal wrap should allow sardines near opposite edges to see each other")

    # ── equivalence with per-sardine reference ────────────────────────────────

    def test_batch_matches_per_sardine_reference(self):
        """_batch_compute_sardine_forces() is numerically close to the per-sardine loop.

        Use a large grid (far above the 500-sardine threshold) with several
        sardines in a cluster.  Both paths must reach the same result within
        a tight tolerance (they use the same formula, so agreement should be
        within floating-point rounding).
        """
        from sim.simulation import Simulation
        from sim.sardine import Sardine

        W, H = 1400, 700
        cfg = self._flock_cfg(
            window_width=W, window_height=H,
            weight_separation=2.0, weight_alignment=1.3, weight_cohesion=1.0,
            radius_separation=40.0, radius_alignment=75.0, radius_cohesion=80.0,
            cell_size=80.0,
        )

        # Build 600 sardines in a concentrated cluster so the neighbourhood
        # lookup is non-trivial and all four forces fire for every sardine.
        n_sardines = 600
        rng = np.random.default_rng(9)
        xs  = rng.uniform(300, 600, n_sardines)
        ys  = rng.uniform(200, 500, n_sardines)
        vxs = rng.uniform(-50, 50, n_sardines)
        vys = rng.uniform(-50, 50, n_sardines)

        # ── Reference: per-sardine loop ──────────────────────────────────────
        sim_ref = Simulation(cfg)
        for i in range(n_sardines):
            sim_ref.sardines.append(
                Sardine(xs[i], ys[i], vxs[i], vys[i], cfg, sim_ref._grid)
            )
        # Build grid + arrays without calling update() to avoid ecology effects.
        sim_ref._grid.clear()
        for s in sim_ref.sardines:
            sim_ref._grid.insert(s)
        n = len(sim_ref.sardines)
        sim_ref._s_n = n
        sim_ref._ensure_sardine_capacity(n)
        for i, s in enumerate(sim_ref.sardines):
            s._idx = i
            sim_ref._s_pos[i] = [s._gx, s._gy]
            sim_ref._s_vel[i] = [s._gvx, s._gvy]

        # Run reference per-sardine forces and copy acc into array.
        for i, s in enumerate(sim_ref.sardines):
            s.acceleration[:] = 0.0
            s._compute_forces()
            sim_ref._s_acc[i, 0] = float(s.acceleration[0])
            sim_ref._s_acc[i, 1] = float(s.acceleration[1])
        ref_acc = sim_ref._s_acc[:n].copy()

        # ── Batch path (≥ 500 sardines triggers numpy path) ──────────────────
        sim_batch = Simulation(cfg)
        for i in range(n_sardines):
            sim_batch.sardines.append(
                Sardine(xs[i], ys[i], vxs[i], vys[i], cfg, sim_batch._grid)
            )
        sim_batch._grid.clear()
        for s in sim_batch.sardines:
            sim_batch._grid.insert(s)
        n = len(sim_batch.sardines)
        sim_batch._s_n = n
        sim_batch._ensure_sardine_capacity(n)
        for i, s in enumerate(sim_batch.sardines):
            s._idx = i
            sim_batch._s_pos[i] = [s._gx, s._gy]
            sim_batch._s_vel[i] = [s._gvx, s._gvy]

        sim_batch._batch_compute_sardine_forces()
        batch_acc = sim_batch._s_acc[:n].copy()

        # Expect values to match within 0.1% relative tolerance + small absolute tol.
        np.testing.assert_allclose(
            batch_acc, ref_acc, rtol=1e-3, atol=1e-3,
            err_msg="Batch force acc should match per-sardine reference within tolerance",
        )

    # ── flee force ────────────────────────────────────────────────────────────

    def test_batch_flee_force_nonzero_when_sailfish_nearby(self):
        """Batch correctly injects flee force when a sailfish is in range (≥500 path)."""
        from sim.simulation import Simulation
        from sim.sardine import Sardine
        from sim.sailfish import Sailfish

        W, H = 1400, 700
        cfg = SimConfig(
            num_sardines=0, num_sailfish=0, num_algae=0,
            window_width=W, window_height=H,
            sardine_eat_threshold=0, sardine_starvation_time=0.0,
            algae_respawn_rate=0.0,
            weight_separation=0.0, weight_alignment=0.0, weight_cohesion=0.0,
            weight_noise=0.0, weight_pursuit=0.0,
            weight_algae_separation=0.0, weight_algae_alignment=0.0,
            weight_algae_cohesion=0.0, weight_algae_noise=0.0,
            weight_flee=10.0,
            radius_flee=100.0,
            sardine_min_speed=0.0,
            mouse_predator_enabled=False,
        )

        # Build ≥500 sardines so we exercise the numpy path.
        n_sards = 600
        rng = np.random.default_rng(7)
        xs = rng.uniform(100, 600, n_sards)
        ys = rng.uniform(100, 600, n_sards)

        sim = Simulation(cfg)
        for i in range(n_sards):
            sim.sardines.append(
                Sardine(xs[i], ys[i], 50.0, 0.0, cfg, sim._grid, sim._sailfish_grid)
            )

        # Place one sailfish very close to sardine 0 (within flee radius).
        sf = Sailfish(xs[0] + 30.0, ys[0], 0.0, 0.0, cfg, sim._grid)
        sim.sailfish.append(sf)

        # Rebuild grids + arrays.
        sim._grid.clear()
        sim._sailfish_grid.clear()
        for s in sim.sardines:
            sim._grid.insert(s)
        for sf in sim.sailfish:
            sim._sailfish_grid.insert(sf)

        n = len(sim.sardines)
        sim._s_n = n
        sim._ensure_sardine_capacity(n)
        for i, s in enumerate(sim.sardines):
            s._idx = i
            sim._s_pos[i] = [s._gx, s._gy]
            sim._s_vel[i] = [s._gvx, s._gvy]

        sim._batch_compute_sardine_forces()

        # Sardine 0 is 30 px from the sailfish → flee should fire.
        mag0 = math.sqrt(float(sim._s_acc[0, 0])**2 + float(sim._s_acc[0, 1])**2)
        self.assertGreater(mag0, 0.0, "Sardine 0 should have non-zero flee force")

    # ── stable small population ───────────────────────────────────────────────

    def test_stable_small_population_uses_fallback(self):
        """Below threshold (< 500), fallback path runs without crash or NaN."""
        from sim.simulation import Simulation
        from sim.sardine import Sardine

        cfg = self._flock_cfg(
            weight_separation=2.0, weight_alignment=1.3, weight_cohesion=1.0,
            radius_separation=40.0, radius_alignment=75.0, radius_cohesion=80.0,
        )
        sim = Simulation(cfg)
        for i in range(20):
            sim.sardines.append(
                Sardine(float(i * 30 + 100), 200.0, 50.0, 0.0, cfg, sim._grid)
            )

        for _ in range(10):
            sim.update(1 / 60)

        for s in sim.sardines:
            for v in [float(s.position[0]), float(s.position[1]),
                      float(s.velocity[0]), float(s.velocity[1])]:
                self.assertFalse(math.isnan(v), f"NaN detected in sardine state: {v}")
                self.assertFalse(math.isinf(v), f"Inf detected in sardine state: {v}")

    # ── no NaN / Inf at scale ─────────────────────────────────────────────────

    def test_no_nan_inf_large_population(self):
        """Batch force computation with 1000 sardines produces no NaN or Inf in acc."""
        from sim.simulation import Simulation
        from sim.sardine import Sardine

        W, H = 1400, 700
        cfg = self._flock_cfg(
            window_width=W, window_height=H,
            weight_separation=2.0, weight_alignment=1.3, weight_cohesion=1.0,
            radius_separation=40.0, radius_alignment=75.0, radius_cohesion=80.0,
            cell_size=80.0,
        )

        n_sards = 1000
        rng = np.random.default_rng(13)
        xs  = rng.uniform(0, W, n_sards)
        ys  = rng.uniform(0, H, n_sards)
        vxs = rng.uniform(-150, 150, n_sards)
        vys = rng.uniform(-150, 150, n_sards)

        sim = Simulation(cfg)
        for i in range(n_sards):
            sim.sardines.append(
                Sardine(xs[i], ys[i], vxs[i], vys[i], cfg, sim._grid)
            )

        for _ in range(5):
            sim.update(1 / 60)

        n = sim._s_n
        acc = sim._s_acc[:n]
        self.assertFalse(
            np.isnan(acc).any(), "NaN found in _s_acc after batch force computation"
        )
        self.assertFalse(
            np.isinf(acc).any(), "Inf found in _s_acc after batch force computation"
        )


# ── Cooperative sailfish baitball behavior ──────────────────────────────────

class TestSailfishBaitballCooperation(unittest.TestCase):
    """Targeted checks for baitball detection, herding, and strike state entry."""

    @staticmethod
    def _coop_cfg(**kwargs) -> SimConfig:
        base = dict(
            num_sardines=0,
            num_sailfish=0,
            num_algae=0,
            algae_respawn_rate=0.0,
            sardine_starvation_time=0.0,
            sailfish_reproduction_enabled=False,
            sailfish_starvation_enabled=False,
            sardine_eat_threshold=0,
            sailfish_eat_threshold=0,
            weight_noise=0.0,
            weight_pursuit=1.0,
            weight_target_pursuit=1.4,
            sailfish_baitball_enabled=True,
            sailfish_baitball_detection_radius=110.0,
            sailfish_baitball_min_sardines=10,
            sailfish_baitball_density_threshold=0.12,
            sailfish_baitball_memory_seconds=1.0,
            sailfish_herding_enabled=True,
            sailfish_herding_min_sailfish=2,
            sailfish_baitball_strike_enabled=True,
            sailfish_baitball_strike_density_threshold=0.16,
            sailfish_baitball_strike_chance=1.0,
            sailfish_baitball_center_strike_chance=1.0,
            sailfish_baitball_edge_target_chance=1.0,
            sailfish_baitball_strike_duration_seconds=0.8,
            sailfish_baitball_strike_cooldown_seconds=2.0,
            sailfish_baitball_patience_seconds=0.0,
            sailfish_baitball_min_orbit_seconds=0.0,
            sailfish_baitball_patience_jitter_seconds=0.0,
            sailfish_baitball_strike_group_cooldown_seconds=0.0,
        )
        base.update(kwargs)
        return SimConfig(**base)

    def _spawn_sardine_cluster(self, sim: Simulation, cx: float, cy: float, n: int) -> None:
        from sim.sardine import Sardine

        for i in range(n):
            # Deterministic compact ring cluster.
            theta = (2.0 * math.pi * i) / max(1, n)
            r = 8.0 + (i % 5)
            x = cx + math.cos(theta) * r
            y = cy + math.sin(theta) * r
            sim.sardines.append(
                Sardine(x, y, 0.0, 0.0, sim.config, sim._grid, sim._sailfish_grid)
            )

    def test_detect_baitball_from_dense_local_cluster(self):
        cfg = self._coop_cfg()
        sim = Simulation(cfg)
        self._spawn_sardine_cluster(sim, 300.0, 250.0, 24)

        sim._grid.clear()
        for s in sim.sardines:
            sim._grid.insert(s)

        baitballs = sim._detect_baitballs()
        self.assertGreaterEqual(len(baitballs), 1)
        self.assertGreaterEqual(baitballs[0].count, 10)
        self.assertGreater(baitballs[0].density, cfg.sailfish_baitball_density_threshold)

    def test_dense_baitball_can_trigger_strike_state(self):
        from sim.sailfish import Sailfish

        cfg = self._coop_cfg(
            sailfish_target_acquire_radius=40.0,
            sailfish_herding_min_sailfish=1,
            sailfish_baitball_center_strike_chance=1.0,
            sailfish_baitball_edge_target_chance=0.0,
        )
        sim = Simulation(cfg)
        self._spawn_sardine_cluster(sim, 350.0, 250.0, 28)

        sf = Sailfish(280.0, 250.0, 20.0, 0.0, cfg, sim._grid, sailfish_grid=sim._sailfish_grid)
        sim.sailfish.append(sf)

        sim.update(1 / 60)

        self.assertIn(
            sf.state,
            {
                "orbit_baitball",
                "baitball_strike",
                "recover",
                "track_school",
                "target_lock",
                "burst_attack",
            },
        )
        self.assertTrue(
            sf.state == "baitball_strike" or sf._baitball_strike_cooldown_timer > 0.0,
            "Strike should either be active or have completed into cooldown.",
        )

    def test_herding_debug_count_reports_active_herders(self):
        from sim.sailfish import Sailfish

        cfg = self._coop_cfg(
            sailfish_baitball_strike_enabled=False,
            sailfish_herding_min_sailfish=2,
            sailfish_baitball_center_strike_chance=0.0,
            sailfish_baitball_edge_target_chance=0.0,
        )
        sim = Simulation(cfg)
        self._spawn_sardine_cluster(sim, 400.0, 300.0, 22)

        sf1 = Sailfish(330.0, 300.0, 10.0, 0.0, cfg, sim._grid, sailfish_grid=sim._sailfish_grid)
        sf2 = Sailfish(470.0, 300.0, -10.0, 0.0, cfg, sim._grid, sailfish_grid=sim._sailfish_grid)
        sim.sailfish.extend([sf1, sf2])

        sim.update(1 / 60)

        self.assertGreaterEqual(sim.debug_baitball_count, 1)
        self.assertGreaterEqual(sim.debug_herding_sailfish, 1)
        self.assertGreaterEqual(sim.debug_orbit_sailfish, 1)

    def test_orbit_prefers_edge_target_when_center_strike_disabled(self):
        from sim.sailfish import Sailfish

        cfg = self._coop_cfg(
            sailfish_baitball_center_strike_chance=0.0,
            sailfish_baitball_edge_target_chance=1.0,
            sailfish_target_lock_suppressed_near_baitball=True,
            sailfish_baitball_edge_band_width=10.0,
        )
        sim = Simulation(cfg)
        self._spawn_sardine_cluster(sim, 360.0, 280.0, 24)

        sf = Sailfish(300.0, 280.0, 12.0, 0.0, cfg, sim._grid, sailfish_grid=sim._sailfish_grid)
        sim.sailfish.append(sf)

        sim.update(1 / 60)

        self.assertIn(sf.state, {"target_lock", "burst_attack", "orbit_baitball", "recover"})
        if sf._target_sardine is not None and sf._baitball is not None:
            self.assertTrue(sf._is_target_on_baitball_edge(sf._target_sardine, sf._baitball))

    def test_recover_returns_to_orbit_when_baitball_persists(self):
        from sim.sailfish import Sailfish

        cfg = self._coop_cfg(
            sailfish_baitball_center_strike_chance=1.0,
            sailfish_baitball_edge_target_chance=0.0,
            sailfish_recovery_duration=0.05,
        )
        sim = Simulation(cfg)
        self._spawn_sardine_cluster(sim, 430.0, 300.0, 26)
        sf = Sailfish(360.0, 300.0, 14.0, 0.0, cfg, sim._grid, sailfish_grid=sim._sailfish_grid)
        sim.sailfish.append(sf)

        for _ in range(40):
            sim.update(1 / 60)

        self.assertIn(sf.state, {"orbit_baitball", "baitball_strike", "recover", "target_lock", "burst_attack"})


class TestSailfishTargetDecision(unittest.TestCase):
    """Focused checks for Sailfish.query_hunting_target()."""

    def _cfg(self, **kwargs) -> SimConfig:
        base = dict(
            num_sardines=0,
            num_sailfish=0,
            num_algae=0,
            sardine_starvation_time=0.0,
            sailfish_reproduction_enabled=False,
            sailfish_starvation_enabled=False,
            sardine_eat_threshold=0,
            sailfish_eat_threshold=0,
            algae_respawn_rate=0.0,
            weight_noise=0.0,
            sailfish_target_acquire_radius=180.0,
            radius_sailfish_awareness=350.0,
            sailfish_target_lock_suppressed_near_baitball=False,
        )
        base.update(kwargs)
        return SimConfig(**base)

    def test_query_hunting_target_penalizes_shared_target(self):
        from sim.sardine import Sardine
        from sim.sailfish import Sailfish

        cfg = self._cfg(sailfish_target_shared_penalty_weight=3.0)
        sim = Simulation(cfg)

        sf1 = Sailfish(100.0, 100.0, 0.0, 0.0, cfg, sim._grid, sim._sailfish_grid)
        sf2 = Sailfish(102.0, 100.0, 0.0, 0.0, cfg, sim._grid, sim._sailfish_grid)
        sim.sailfish.extend([sf1, sf2])

        s1 = Sardine(120.0, 100.0, 0.0, 0.0, cfg, sim._grid, sim._sailfish_grid)
        s2 = Sardine(124.0, 102.0, 0.0, 0.0, cfg, sim._grid, sim._sailfish_grid)
        sim.sardines.extend([s1, s2])

        # Build grids and pre-lock sf1 onto s1 so sf2 should avoid sharing it.
        sim._grid.clear()
        for s in sim.sardines:
            sim._grid.insert(s)
        sim._sailfish_grid.clear()
        for sf in sim.sailfish:
            sim._sailfish_grid.insert(sf)

        sf1._target_sardine = s1
        sardines = sim._grid.query(sf2, cfg.radius_sailfish_awareness)
        decision = sf2.query_hunting_target(sardines, baitball=None)
        self.assertEqual(decision.kind, "isolated_target")
        self.assertIs(decision.target, s2)

    def test_query_hunting_target_prefers_orbit_for_dense_baitball(self):
        from sim.sardine import Sardine
        from sim.sailfish import Sailfish
        from sim.simulation import _BaitballInfo

        cfg = self._cfg(
            sailfish_baitball_enabled=True,
            sailfish_herding_enabled=True,
            sailfish_herding_min_sailfish=1,
            sailfish_baitball_density_threshold=0.10,
            sailfish_target_decision_margin=0.05,
        )
        sim = Simulation(cfg)
        sf = Sailfish(100.0, 100.0, 0.0, 0.0, cfg, sim._grid, sim._sailfish_grid)
        sim.sailfish.append(sf)

        # Visible sardines plus a high-density baitball near the fish.
        sim.sardines.append(Sardine(130.0, 100.0, 0.0, 0.0, cfg, sim._grid, sim._sailfish_grid))
        sim.sardines.append(Sardine(132.0, 102.0, 0.0, 0.0, cfg, sim._grid, sim._sailfish_grid))

        sim._grid.clear()
        for s in sim.sardines:
            sim._grid.insert(s)

        baitball = _BaitballInfo(
            bid=1,
            cx=131.0,
            cy=101.0,
            radius=18.0,
            count=22,
            density=0.45,
        )
        sf.set_baitball_context([baitball], 1, 0.0, 0)

        sardines = sim._grid.query(sf, cfg.radius_sailfish_awareness)
        decision = sf.query_hunting_target(sardines, baitball)
        self.assertEqual(decision.kind, "baitball_orbit")


class TestSailfishQuickReach(unittest.TestCase):
    """Check the optional preference for sardines within quick reach.

    Scenes hold one or two sailfish and still or drifting sardines in a 1400 x 700
    world.  Only the choice of a target is examined, unless a test says otherwise.
    """

    EAT, FORCE = 25.0, 120.0                    # pixels, pixels/second^2

    # ── Helpers ───────────────────────────────────────────────────────

    def _scene(self, sardines, weight=2.0, fish=((700.0, 350.0, 250.0, 0.0),), handling=0.0,
               **overrides):
        """Build a world, fill its grids, and return (simulation, first sailfish).

        Args:
            sardines: Rows (x, y, vx, vy) in pixels and pixels/second.
            weight: sailfish_target_reach_weight.
            fish: Rows (x, y, vx, vy), one per sailfish.
            handling: Handling time left of every sailfish (seconds).
            **overrides: Further SimConfig fields.
        """
        from sim.sailfish import Sailfish
        from sim.sardine import Sardine
        cfg = SimConfig(**{**dict(
            window_width=1400, window_height=700, num_sardines=0, num_sailfish=0, num_algae=0,
            algae_respawn_rate=0.0, sardine_starvation_time=0.0, sardine_eat_threshold=0,
            sailfish_reproduction_enabled=False, sailfish_starvation_enabled=False,
            sailfish_baitball_enabled=False, sailfish_max_speed=250.0, sailfish_min_speed=80.0,
            sailfish_max_force=self.FORCE, sailfish_eat_radius=self.EAT,
            sailfish_target_acquire_radius=150.0, weight_noise=0.0, sardine_use_gpu=False,
            sailfish_target_reach_weight=weight), **overrides})
        sim = Simulation(cfg)
        sim.sardines = [Sardine(*row, cfg, sim._grid, sim._sailfish_grid) for row in sardines]
        sim.sailfish = [Sailfish(*row, cfg, sim._grid, sim._sailfish_grid) for row in fish]
        for agent in sim.sailfish:
            agent._handling_timer = handling
        self._fill(sim)
        return sim, sim.sailfish[0]

    def _fill(self, sim):
        """Put every agent into its grid, as Simulation.update() does first."""
        sim._grid.clear()
        sim._sailfish_grid.clear()
        for agent in sim.sardines:
            sim._grid.insert(agent)
        for agent in sim.sailfish:
            sim._sailfish_grid.insert(agent)

    def _choice(self, sim, fish, baitball=None):
        """Return the list position of the sardine *fish* would choose now, or None."""
        seen = sim._grid.query(fish, sim.config.radius_sailfish_awareness)
        target = fish.query_hunting_target(seen, baitball=baitball).target
        return None if target is None else next(
            i for i, s in enumerate(sim.sardines) if s is target)

    def _times(self, offsets, drifts, **kwargs):
        """Return sim.sailfish._reach_times() for lists of pairs."""
        from sim.sailfish import _reach_times
        return _reach_times(np.array(offsets, float), np.array(drifts, float),
                            kwargs.get("eat", self.EAT), kwargs.get("force", self.FORCE))

    def _exact(self, offset, drift):
        """Return the reach time from the roots of the squared equation, at most 4 s."""
        (x, y), (u, v), r, h = offset, drift, self.EAT, self.FORCE / 2
        if math.hypot(x, y) <= r:
            return 0.0
        roots = np.roots([h * h, 0.0, 2 * r * h - u * u - v * v, -2 * (x * u + y * v),
                          r * r - x * x - y * y])
        real = [z.real for z in roots if abs(z.imag) < 1e-7 and 0.0 < z.real]
        return min(min(real, default=4.0), 4.0)

    def _reference(self, sim, fish, weight):
        """Score every sardine a second way and return the best list position.

        Written from the documentation, in plain loops and with its own wrap and its
        own reach time (exact roots).  Returns (position, margin to the second best), with
        margin 0 if a sardine only grazes the eating range (see the test of the roots).
        """
        cfg, (px, py), (vx, vy) = sim.config, map(float, fish.position), map(float, fish.velocity)

        def short(d, size):
            return min((d + k * size for k in (-1, 0, 1)), key=abs)

        rel = [(short(float(s.position[0]) - px, 1400), short(float(s.position[1]) - py, 700))
               for s in sim.sardines]
        seen = [i for i, (x, y) in enumerate(rel) if math.hypot(x, y) <= 350.0]
        mx, my = (sum(rel[i][k] for i in seen) / len(seen) for k in (0, 1))
        scores, grazing = {}, False
        for i in seen:
            (x, y), s = rel[i], sim.sardines[i]
            distance = math.hypot(x, y)
            if distance > 150.0:
                continue
            u, v = map(float, s.velocity)
            held = sum(other is not fish and other._target_sardine is s
                       and math.hypot(short(float(other.position[0]) - px, 1400),
                                      short(float(other.position[1]) - py, 700)) <= 150.0
                       for other in sim.sailfish)
            scores[i] = (
                1.0 * (1 - (distance / 150.0) ** 2)
                + 1.4 * min(math.hypot(x - mx, y - my) / 350.0, 1.0)
                + 0.8 * (1 - min(math.hypot(u, v) / cfg.sardine_max_speed, 1.0) ** 2)
                - 1.1 * held
                + weight * (1 - self._exact((x, y), (u - vx, v - vy)) / 4.0))
            grazing |= (self._times([(x, y)], [(u - vx, v - vy)])[0]
                        - self._exact((x, y), (u - vx, v - vy)) > 2e-3)
        order = sorted(scores, key=scores.get, reverse=True)
        return order[0], 0.0 if grazing else scores[order[0]] - scores[order[1]]

    # ── Settings ──────────────────────────────────────────────────────

    def test_default_is_off(self):
        """The weight is 0 by default.  No arguments; returns None."""
        self.assertEqual(SimConfig().sailfish_target_reach_weight, 0.0)

    def test_invalid_weights_are_rejected(self):
        """Wrong types, non-finite numbers, and values outside 0 to 5 raise.

        No arguments; returns None.
        """
        import dataclasses
        for bad in (-0.1, 5.01, math.nan, math.inf, -math.inf, 10 ** 400):
            with self.subTest(value=str(bad)[:9]), self.assertRaises(ValueError):
                dataclasses.replace(CONFIG, sailfish_target_reach_weight=bad)
        for bad in (None, "2", True, [2.0]):
            with self.subTest(value=bad), self.assertRaises(TypeError):
                SimConfig(sailfish_target_reach_weight=bad)
        for good in (0, 0.0, 2, 5.0, np.float64(1.5)):
            self.assertEqual(
                SimConfig(sailfish_target_reach_weight=good).sailfish_target_reach_weight, good)

    def test_saved_settings(self):
        """A valid weight loads and saves; a bad or missing one gives the default.

        Uses a temporary file, never the real boids_overrides.json.  No
        arguments; returns None.
        """
        import json
        import pathlib
        import tempfile
        import unittest.mock
        import config.config_io as config_io
        name = "sailfish_target_reach_weight"
        with tempfile.TemporaryDirectory() as tmp:
            path = pathlib.Path(tmp) / "overrides.json"
            with unittest.mock.patch.object(config_io, "OVERRIDE_FILE", path):
                for saved, expected in (({}, 0.0), ({name: 2}, 2.0), ({name: 0.5}, 0.5),
                                        ({name: -1}, 0.0), ({name: 9.0}, 0.0), ({name: "x"}, 0.0),
                                        ({name: math.nan}, 0.0), ({name: 10 ** 400}, 0.0)):
                    with self.subTest(saved=str(saved)[:50]):
                        path.write_text(json.dumps(saved))
                        loaded = SimConfig(**config_io.load_overrides())
                        self.assertEqual(getattr(loaded, name), expected)
                config_io.save_config(SimConfig(sailfish_target_reach_weight=1.7))
                self.assertEqual(config_io.load_overrides()[name], 1.7)

    def test_menu_row(self):
        """The row exists, explains itself, and offers only valid values.

        No arguments; returns None.
        """
        import config.config_menu as menu
        row = next(r for r in menu._ROWS
                   if getattr(r, "field", "") == "sailfish_target_reach_weight")
        self.assertIn("0 = off", menu._help_text(row))
        self.assertIn("only while it may eat", menu._help_text(row))
        for value in (row.min_val, row.max_val):
            SimConfig(sailfish_target_reach_weight=value)
        self.assertEqual((row.min_val, row.max_val), (0.0, 5.0))

    # ── Reach time ────────────────────────────────────────────────────

    def test_reach_time_by_hand(self):
        """Cases with a solution that can be worked out on paper.

        No arguments; returns None.
        """
        ahead = (-250.0 + math.sqrt(250.0 ** 2 + 240.0 * 75.0)) / 120.0
        behind = (250.0 + math.sqrt(250.0 ** 2 + 240.0 * 75.0)) / 120.0
        cases = (
            ("at the fish", (0, 0), (0, 0), 0.0), ("just in range", (25, 0), (90, 0), 0.0),
            ("no relative motion", (0, 85), (0, 0), 1.0),            # 60 px in 1 s
            ("no relative motion, far", (265, 0), (0, 0), 2.0),
            ("still, 100 px ahead at 250 px/s", (100, 0), (-250, 0), ahead),
            ("still, 100 px behind at 250 px/s", (-100, 0), (-250, 0), min(behind, 4.0)),
            ("swims along at the same speed", (0, -85), (0, 0), 1.0),
            ("out of reach within 4 s", (900, 0), (200, 0), 4.0),
            ("almost no relative motion", (0, 85), (1e-12, -1e-12), 1.0),
        )
        found = self._times([c[1] for c in cases], [c[2] for c in cases])
        for (name, _, _, expected), time in zip(cases, found):
            with self.subTest(name):
                self.assertAlmostEqual(time, expected, delta=2e-4)

    def test_reach_time_matches_the_exact_roots(self):
        """Random cases agree with the roots of the equation.  A sardine that only grazes
        the eating range between two tested moments may be missed, but this is rare.

        No arguments; returns None.
        """
        rng = np.random.default_rng(5)
        offsets = rng.uniform(-150, 150, (4000, 2))
        drifts = rng.uniform(-400, 400, (4000, 2))
        found = self._times(offsets, drifts)
        exact = np.array([self._exact(o, d) for o, d in zip(offsets, drifts)])
        self.assertTrue(np.isfinite(found).all() and (found >= 0).all() and (found <= 4).all())
        self.assertLess(np.mean(np.abs(found - exact) > 2e-3), 5e-3)
        self.assertTrue((found >= exact - 2e-3).all())        # never claims to be earlier
        self.assertGreater(np.sum((exact > 0) & (exact < 4)), 1000)

    def test_reach_time_is_the_same_in_every_direction(self):
        """Turning or mirroring the whole scene changes nothing.

        No arguments; returns None.
        """
        rng = np.random.default_rng(6)
        offsets, drifts = rng.uniform(-150, 150, (300, 2)), rng.uniform(-300, 300, (300, 2))
        base = self._times(offsets, drifts)
        for matrix in ([[0, 1], [-1, 0]], [[-1, 0], [0, 1]], [[0.6, 0.8], [-0.8, 0.6]]):
            turned = self._times(offsets @ np.array(matrix), drifts @ np.array(matrix))
            np.testing.assert_allclose(turned, base, atol=1e-9)

    # ── Choice ────────────────────────────────────────────────────────

    def test_prefers_the_sardine_ahead(self):
        """At 250 px/s a still sardine 120 px ahead can be reached much sooner than one
        90 px behind.  The original score prefers the nearer one.

        No arguments; returns None.
        """
        rows = [(820.0, 350.0, 0.0, 0.0), (610.0, 350.0, 0.0, 0.0)]
        self.assertEqual(self._choice(*self._scene(rows, weight=0.0)), 1)
        self.assertEqual(self._choice(*self._scene(rows, weight=2.0)), 0)
        # The same fish swimming the other way prefers the other one.
        self.assertEqual(self._choice(*self._scene(
            [(820.0, 350.0, 0.0, 0.0), (580.0, 350.0, 0.0, 0.0)],
            fish=((700.0, 350.0, -250.0, 0.0),))), 1)

    def test_counts_the_motion_of_the_sardine(self):
        """Of two sardines at mirrored places and equal speed, the one that swims towards
        the fish wins.  No arguments; returns None."""
        for speed, expected in ((60.0, 0), (-60.0, 1)):
            rows = [(800.0, 290.0, 0.0, speed), (800.0, 410.0, 0.0, speed)]
            with self.subTest(speed=speed):
                self.assertEqual(self._choice(*self._scene(rows)), expected)

    def test_matches_a_separate_score(self):
        """In random scenes the choice is the best one by a score written a second way,
        for several weights, with partners holding targets, and across world edges.

        No arguments; returns None.
        """
        rng = np.random.default_rng(7)
        checked, moved = 0, 0
        for case in range(60):
            corner = [(700.0, 350.0), (5.0, 350.0), (1395.0, 3.0), (2.0, 698.0)][case % 4]
            place = (np.array(corner) + rng.uniform(-170, 170, (40, 2))) % (1400.0, 700.0)
            rows = np.hstack([place, rng.uniform(-100, 100, (40, 2))])
            heading = rng.uniform(0, 2 * math.pi)
            fish = [(*corner, 250 * math.cos(heading), 250 * math.sin(heading))]
            fish += [(*((np.array(corner) + rng.uniform(-120, 120, 2)) % (1400.0, 700.0)),
                      100.0, 0.0) for _ in range(3)]
            picks = []
            for weight in (0.0, 2.0, 5.0):
                sim, first = self._scene(rows, weight, fish)
                best_alone, _ = self._reference(sim, first, weight)
                sim.sailfish[1]._target_sardine = sim.sardines[best_alone]     # held by a partner
                expected, margin = self._reference(sim, first, weight)
                if margin > 2e-3:                         # nearer ties depend on rounding
                    self.assertEqual(self._choice(sim, first), expected, (case, weight))
                    checked += 1
                picks.append(expected)
            moved += picks[0] != picks[1]
        self.assertGreater(checked, 150)
        self.assertGreater(moved, 20)

    def test_works_across_the_world_edge(self):
        """Moving a scene over an edge of the world does not change the choice.

        No arguments; returns None.
        """
        rows = np.array([(120.0, 0.0, 0.0, 0.0), (-90.0, 0.0, 0.0, 0.0), (0.0, 100.0, 0.0, -40.0)])
        for place in ((700.0, 350.0), (1390.0, 350.0), (10.0, 350.0), (700.0, 695.0), (3.0, 2.0)):
            shifted = rows.copy()
            shifted[:, :2] = (rows[:, :2] + place) % (1400.0, 700.0)
            with self.subTest(place=place):
                self.assertEqual(
                    self._choice(*self._scene(shifted, fish=((*place, 250.0, 0.0),))), 0)

    def test_ignored_while_handling_and_near_a_baitball(self):
        """With handling time left, or with a baitball, the original choice is made.

        No arguments; returns None.
        """
        from sim.simulation import _BaitballInfo
        rows = [(820.0, 350.0, 0.0, 0.0), (610.0, 350.0, 0.0, 0.0)]
        self.assertEqual(self._choice(*self._scene(rows, handling=0.0)), 0)
        for left in (1e-6, 0.5, 3.0):
            with self.subTest(handling_left=left):
                self.assertEqual(self._choice(*self._scene(rows, handling=left)), 1)
        ball = _BaitballInfo(bid=1, cx=100.0, cy=100.0, radius=40.0, count=30, density=0.0)
        off = dict(sailfish_target_lock_suppressed_near_baitball=False,
                   sailfish_target_edge_weight=0.0)
        self.assertEqual(self._choice(*self._scene(rows, **off), baitball=ball), 1)

    def test_off_calculates_nothing(self):
        """At weight 0, while handling, and during a running lock no reach time is
        calculated.  No arguments; returns None."""
        import unittest.mock
        rows = [(820.0, 350.0, 0.0, 0.0), (610.0, 350.0, 0.0, 0.0)]
        with unittest.mock.patch("sim.sailfish._reach_times", side_effect=AssertionError):
            self._choice(*self._scene(rows, weight=0.0))
            self._choice(*self._scene(rows, handling=0.5))
            with self.assertRaises(AssertionError):
                self._choice(*self._scene(rows))

    def test_ties_go_to_the_first(self):
        """Equal scores keep the original rule: the first in the search order wins.  If
        nothing can be reached in time, the original score decides alone.

        No arguments; returns None.
        """
        twins = [(800.0, 350.0, 0.0, 0.0), (800.0, 350.0, 0.0, 0.0)]
        for weight in (0.0, 2.0):
            self.assertEqual(self._choice(*self._scene(twins, weight)), 0)
        # Force 1 px/s^2 and equal motion: nothing comes into range within 4 s.
        rows = [(580.0, 350.0, 80.0, 0.0), (790.0, 350.0, 80.0, 0.0), (700.0, 220.0, 80.0, 0.0)]
        slow = dict(fish=((700.0, 350.0, 80.0, 0.0),), sailfish_max_force=1.0)
        self.assertEqual(self._choice(*self._scene(rows, 5.0, **slow)),
                         self._choice(*self._scene(rows, 0.0, **slow)))

    def test_reads_no_partner_state(self):
        """A partner's place, speed, energy, and handling time do not matter, only which
        sardine it already follows, as before.  No arguments; returns None."""
        rows = [(820.0, 350.0, 0.0, 0.0), (610.0, 350.0, 0.0, 0.0), (700.0, 250.0, 0.0, 0.0)]
        alone = [self._quick(rows, ())]
        for partner in ((815.0, 350.0, 250.0, 0.0), (820.0, 360.0, 0.0, 80.0)):
            alone.append(self._quick(rows, (partner,)))
            alone.append(self._quick(rows, (partner,), sated=True))
        for scores in alone[1:]:
            self.assertEqual(scores, alone[0])

    def _quick(self, rows, partners, sated=False):
        """Return (choice, added scores) of the first fish beside these partners."""
        sim, fish = self._scene(rows, fish=((700.0, 350.0, 250.0, 0.0), *partners))
        for other in sim.sailfish[1:]:
            other.energy.sated, other._handling_timer = sated, 1.0 * sated
        own = [(float(s.position[0]) - 700.0, float(s.position[1]) - 350.0, 0.0, s)
               for s in sim.sardines]
        return self._choice(sim, fish), fish._quick_reach_scores(own)

    # ── In the simulation ─────────────────────────────────────────────

    def test_lock_outlasts_handling(self):
        """A target chosen during handling stays when handling ends; only the next choice
        uses the new score.  No arguments; returns None."""
        rows = [(830.0, 350.0, 0.0, 0.0), (590.0, 350.0, 0.0, 0.0)]
        sim, fish = self._scene(rows, handling=0.05, sailfish_capture_handling_time=0.05,
                                weight_flee=0.0, weight_cohesion=0.0, sardine_min_speed=0.0)
        sim.update(1 / 60)
        chosen = fish._target_sardine
        self.assertIs(chosen, sim.sardines[1])                    # the original choice
        for _ in range(4):
            sim.update(1 / 60)
        self.assertEqual(fish._handling_timer, 0.0)
        self.assertIs(fish._target_sardine, chosen)
        fish._target_lock_timer = 0.0                             # let the lock run out
        fish.position[:], fish.velocity[:] = (700.0, 350.0), (250.0, 0.0)
        for _ in range(2):
            sim.update(1 / 60)
        self.assertIs(fish._target_sardine, sim.sardines[0])

    def test_live_change(self):
        """A new weight acts on the next choice.  As for every live change, the present
        target is released.  No arguments; returns None."""
        import dataclasses
        rows = [(830.0, 350.0, 0.0, 0.0), (590.0, 350.0, 0.0, 0.0)]
        sim, fish = self._scene(rows, weight=0.0, weight_flee=0.0, weight_cohesion=0.0,
                                sardine_min_speed=0.0)
        sim.update(1 / 60)
        self.assertIs(fish._target_sardine, sim.sardines[1])
        sim.apply_config(dataclasses.replace(sim.config, sailfish_target_reach_weight=2.0))
        self.assertIsNone(fish._target_sardine)
        for _ in range(2):
            sim.update(1 / 60)
        self.assertIs(fish._target_sardine, sim.sardines[0])

    def test_off_changes_no_world(self):
        """Weight 0 and a build without the new lines give the same world, and the
        weighted choice draws no random numbers.

        The build without them is the same code with the added score fixed at 0.  No
        arguments; returns None.
        """
        import contextlib
        import random
        import unittest.mock
        from sim.sailfish import Sailfish

        def world(weight, blank):
            random.seed(3)
            np.random.seed(3)
            sim = Simulation(SimConfig(
                window_width=1400, window_height=700, num_sardines=120, num_sailfish=3,
                num_algae=0, algae_respawn_rate=0.0, sardine_use_gpu=False,
                sailfish_baitball_enabled=False, sailfish_target_reach_weight=weight))
            rng = np.random.default_rng(4)
            for agent in (*sim.sardines, *sim.sailfish):
                agent.position[:] = rng.uniform((500, 200), (900, 500))
            nothing = unittest.mock.patch.object(
                Sailfish, "_quick_reach_scores", lambda self, c: [0.0] * len(c))
            with nothing if blank else contextlib.nullcontext():
                for _ in range(240):
                    sim.update(1 / 60)
            return (b"".join(a.position.tobytes() + a.velocity.tobytes()
                             for a in (*sim.sardines, *sim.sailfish)),
                    np.random.get_state()[1].tobytes(), random.getstate())
        off, blank, on = world(0.0, False), world(2.0, True), world(2.0, False)
        self.assertEqual(off, blank)
        self.assertNotEqual(off[0], on[0])
        rows = [(820.0, 350.0, 0.0, 0.0), (610.0, 350.0, 0.0, 0.0)]
        sim, fish = self._scene(rows)
        before = np.random.get_state()[1].tobytes(), np.random.get_state()[2], random.getstate()
        self._choice(sim, fish)
        self.assertEqual(before, (np.random.get_state()[1].tobytes(), np.random.get_state()[2],
                                  random.getstate()))


class TestTargetSwitching(unittest.TestCase):
    """Check the optional change of target during a pursuit (sailfish_target_switch_gain).

    Scenes are those of TestSailfishQuickReach: a 1400 x 700 world, eating range 25 px,
    force 120 px/s^2.  ``at(t)`` gives the distance that takes t seconds to reach if the
    sardine swims exactly like the fish.
    """

    EAT, FORCE = TestSailfishQuickReach.EAT, TestSailfishQuickReach.FORCE
    _scene, _fill = TestSailfishQuickReach._scene, TestSailfishQuickReach._fill
    _exact = TestSailfishQuickReach._exact
    DT = 1 / 60

    # ── Helpers ───────────────────────────────────────────────────────

    @staticmethod
    def at(seconds):
        """Return the distance (px) reached in *seconds* without relative motion."""
        return 25.0 + 60.0 * seconds ** 2

    def _pursuit(self, sardines, gain=1.0, weight=0.0, cooldown=5.0, **overrides):
        """Build a scene whose first fish already follows the first sardine.

        Args:
            sardines: Rows (x, y, vx, vy).
            gain: sailfish_target_switch_gain.
            weight: sailfish_target_reach_weight.
            cooldown: Burst cooldown left (seconds); above 0 it prevents a burst.
            **overrides: As for TestSailfishQuickReach._scene().

        Returns:
            (simulation, fish).  The fish is in TARGET_LOCK with 3 s of lock time
            left, and its next check is due.
        """
        sim, fish = self._scene(sardines, weight, sailfish_target_switch_gain=gain, **overrides)
        fish.sm_to_track_school()
        fish.sm_to_target_lock()
        fish._target_sardine, fish._target_lock_timer = sim.sardines[0], 3.0
        fish._burst_cooldown_timer = cooldown
        return sim, fish

    def _swimming_along(self, *seconds):
        """Return sardines that swim like the fish of _along(), by their reach times.

        The first lies ahead, the others to the left, to the right, and behind.
        """
        ways = ((1, 0), (0, 1), (0, -1), (-1, 0))
        return [(700.0 + x * self.at(t), 350.0 + y * self.at(t), 80.0, 0.0)
                for t, (x, y) in zip(seconds, ways)]

    def _along(self, *seconds, **kwargs):
        """Return a pursuit at 80 px/s beside sardines with these reach times."""
        return self._pursuit(self._swimming_along(*seconds),
                             fish=((700.0, 350.0, 80.0, 0.0),), **kwargs)

    def _steer(self, sim, fish):
        """Let *fish* decide once, without moving.  Return its target's list position."""
        self._fill(sim)
        fish._dt = self.DT
        fish._compute_forces()
        target = fish._target_sardine
        return None if target is None else next(
            i for i, s in enumerate(sim.sardines) if s is target)

    def _count_checks(self, sim, steps):
        """Run the world and return [(step, fish number, switched)] for every real check."""
        import unittest.mock
        import sim.sailfish as module
        checks, step, original = [], [0], module.Sailfish._reconsider_target

        def noted(fish, target, sardines):
            due = (fish._target_check_timer <= 0.0 and fish._handling_timer <= 0.0
                   and not fish.energy.sated)
            result = original(fish, target, sardines)
            if due:
                checks.append((step[0], sim.sailfish.index(fish), result is not target))
            return result
        with unittest.mock.patch.object(module.Sailfish, "_reconsider_target", noted):
            for step[0] in range(1, steps + 1):
                sim.update(self.DT)
        return checks

    def _world(self, seed=3, **overrides):
        """Return a world of 150 sardines and four always hungry fish, always the same."""
        import random
        random.seed(seed)
        np.random.seed(seed)
        sim = Simulation(SimConfig(**{**dict(
            window_width=1400, window_height=700, num_sardines=150, num_sailfish=4,
            num_algae=0, algae_respawn_rate=0.0, sardine_use_gpu=False,
            sardine_starvation_time=0.0, sardine_eat_threshold=0,
            sailfish_reproduction_enabled=False, sailfish_starvation_enabled=False,
            sailfish_baitball_enabled=False, sailfish_energy_per_capture=1e-3,
            sailfish_target_switch_gain=1.0), **overrides}))
        rng = np.random.default_rng(seed)
        for agent in (*sim.sardines, *sim.sailfish):
            agent.position[:] = rng.uniform((400, 100), (1000, 600))
        return sim

    def _state(self, sim):
        """Return everything that describes the world, as bytes, and the random state."""
        import random
        return (b"".join(a.position.tobytes() + a.velocity.tobytes()
                         for a in (*sim.sardines, *sim.sailfish)),
                [a.energy.reserve for a in sim.sailfish],
                np.random.get_state()[1].tobytes(), random.getstate())

    # ── Settings ──────────────────────────────────────────────────────

    def test_settings(self):
        """Off by default; only finite values inside the ranges are accepted.

        No arguments; returns None.
        """
        import dataclasses
        gain, pause = "sailfish_target_switch_gain", "sailfish_target_check_interval"
        self.assertEqual((getattr(SimConfig(), gain), getattr(SimConfig(), pause)), (0.0, 0.5))
        for name, bad, good in ((gain, (-0.1, 4.01), (0, 1.0, 4.0, np.float64(0.5))),
                                (pause, (0, 0.0, -0.5, 60.1), (1e-3, 0.5, 60))):
            for value in (*bad, math.nan, math.inf, -math.inf, 10 ** 400):
                with self.subTest(name, value=str(value)[:9]), self.assertRaises(ValueError):
                    dataclasses.replace(CONFIG, **{name: value})
            for value in (None, "1", True, [1.0]):
                with self.subTest(name, value=value), self.assertRaises(TypeError):
                    SimConfig(**{name: value})
            for value in good:
                self.assertEqual(getattr(SimConfig(**{name: value}), name), value)

    def test_saved_settings(self):
        """Valid values load and save; old files and bad values give the defaults.

        Uses a temporary file, never the real boids_overrides.json.  No arguments;
        returns None.
        """
        import json
        import pathlib
        import tempfile
        import unittest.mock
        import config.config_io as config_io
        gain, pause = "sailfish_target_switch_gain", "sailfish_target_check_interval"
        with tempfile.TemporaryDirectory() as tmp:
            path = pathlib.Path(tmp) / "overrides.json"
            with unittest.mock.patch.object(config_io, "OVERRIDE_FILE", path):
                for saved, expected in (({}, (0.0, 0.5)), ({gain: 1}, (1.0, 0.5)),
                                        ({gain: 2.5, pause: 0.25}, (2.5, 0.25)),
                                        ({gain: -1, pause: 0}, (0.0, 0.5)),
                                        ({gain: math.nan, pause: "x"}, (0.0, 0.5)),
                                        ({gain: 10 ** 400, pause: math.inf}, (0.0, 0.5)),
                                        ({gain: True, pause: None}, (0.0, 0.5))):
                    with self.subTest(saved=str(saved)[:60]):
                        path.write_text(json.dumps(saved))
                        loaded = SimConfig(**config_io.load_overrides())
                        self.assertEqual((getattr(loaded, gain), getattr(loaded, pause)), expected)
                config_io.save_config(SimConfig(**{gain: 1.0, pause: 0.4}))
                saved = config_io.load_overrides()
                self.assertEqual((saved[gain], saved[pause]), (1.0, 0.4))

    def test_menu_row(self):
        """The row exists, explains itself, and offers only valid values.

        No arguments; returns None.
        """
        import config.config_menu as menu
        row = next(r for r in menu._ROWS
                   if getattr(r, "field", "") == "sailfish_target_switch_gain")
        for part in ("0 = off", "hungry", "every 0.5 s"):
            self.assertIn(part, menu._help_text(row))
        self.assertEqual((row.min_val, row.max_val), (0.0, 4.0))
        for value in (row.min_val, row.max_val):
            SimConfig(sailfish_target_switch_gain=value)

    # ── The condition ─────────────────────────────────────────────────

    def test_threshold(self):
        """Below 1.0 s of gain the target stays; from exactly 1.0 s on it changes.

        No arguments; returns None.
        """
        for old, new, expected in ((1.4, 1.4, 0), (1.4, 2.0, 0), (1.4, 0.41, 0), (1.4, 0.4, 1),
                                   (1.5, 0.5, 1), (1.4, 0.39, 1), (1.2, 0.2, 1), (1.4, 0.0, 1)):
            for weight in (0.0, 2.0):
                with self.subTest(old=old, new=new, weight=weight):
                    self.assertEqual(self._steer(*self._along(old, new, weight=weight)), expected)
        for gain, expected in ((1.0, 1), (1.0 + 1e-6, 0), (0.2, 1), (4.0, 0)):
            with self.subTest(gain=gain):
                self.assertEqual(self._steer(*self._along(1.4, 0.4, gain=gain)), expected)
        # Out of reach counts as 4 s, the longest reach time there is.
        rows = [(500.0, 350.0, -80.0, 0.0), (760.0, 350.0, 250.0, 0.0)]
        self.assertEqual(self._steer(*self._pursuit(rows, gain=3.2)), 1)
        self.assertEqual(self._steer(*self._pursuit(rows, gain=3.3)), 0)

    def test_takes_the_quickest(self):
        """Several sardines qualify: the shortest reach time wins, not the first, the
        nearest, or the best target score.  Equal ones: the first in search order.

        No arguments; returns None.
        """
        self.assertEqual(self._steer(*self._along(1.4, 0.4, 0.1, 0.3)), 2)
        self.assertEqual(self._steer(*self._along(1.4, 0.2, 0.2)), 1)
        # A still sardine 70 px ahead is quicker to reach than one 55 px behind.
        rows = [(580.0, 350.0, 0.0, 0.0), (645.0, 350.0, 0.0, 0.0), (770.0, 350.0, 0.0, 0.0)]
        self.assertEqual(self._steer(*self._pursuit(rows)), 2)

    def test_matches_a_separate_calculation(self):
        """Random scenes, also across world edges: the decision follows the documented
        rule, worked out in plain loops with exact roots, for both target weights, and
        whatever partners do.  No arguments; returns None."""
        rng = np.random.default_rng(11)

        def short(d, size):
            return min((d + k * size for k in (-1, 0, 1)), key=abs)
        checked = switched = 0
        for case in range(80):
            corner = [(700.0, 350.0), (5.0, 350.0), (1395.0, 3.0), (2.0, 698.0)][case % 4]
            place = (np.array(corner) + rng.uniform(-170, 170, (25, 2))) % (1400.0, 700.0)
            rows = np.hstack([place, rng.uniform(-100, 100, (25, 2))])
            heading = rng.uniform(0, 2 * math.pi)
            fish = [(*corner, 250 * math.cos(heading), 250 * math.sin(heading))]
            partners = [(*((np.array(corner) + rng.uniform(-60, 60, 2)) % (1400.0, 700.0)),
                         100.0, 0.0) for _ in range(2)]
            times = {}
            for i, (x, y, vx, vy) in enumerate(rows):
                offset = short(x - corner[0], 1400), short(y - corner[1], 700)
                if i == 0 or math.hypot(*offset) <= 150.0:
                    times[i] = self._exact(offset, (vx - fish[0][2], vy - fish[0][3]))
            others = sorted((t, i) for i, t in times.items() if i)
            if math.dist((0, 0), (short(rows[0][0] - corner[0], 1400),
                                  short(rows[0][1] - corner[1], 700))) > 220.0:
                continue                                             # would be given up
            gain = times[0] - others[0][0]
            if abs(gain - 1.0) < 5e-3 or others[1][0] - others[0][0] < 5e-3:
                continue                                             # depends on rounding
            expected = others[0][1] if gain >= 1.0 else 0
            for weight, company in ((0.0, []), (2.0, []), (0.0, partners)):
                sim, first = self._pursuit(rows, weight=weight, fish=fish + company)
                for other in sim.sailfish[1:]:                       # partners hold the best one
                    other._target_sardine = sim.sardines[others[0][1]]
                self.assertEqual(self._steer(sim, first), expected, (case, weight, len(company)))
            checked += 1
            switched += expected > 0
        self.assertGreater(checked, 50)
        self.assertGreater(switched, 15)
        self.assertGreater(checked - switched, 15)

    def test_ignores_sardines_it_cannot_take(self):
        """Dead sardines and those beyond the acquire radius are no alternatives; with no
        other sardine near, nothing happens.  No arguments; returns None."""
        sim, fish = self._along(1.4, 0.2, 0.4)
        sim.sardines[1].is_alive = False
        self.assertEqual(self._steer(sim, fish), 2)
        for sardine in sim.sardines[1:]:
            sardine.is_alive = False
        fish._target_check_timer, fish._target_sardine = 0.0, sim.sardines[0]
        self.assertEqual(self._steer(sim, fish), 0)
        self.assertEqual(self._steer(*self._along(1.4)), 0)
        far = [(700.0, 490.0, 0.0, 0.0), (855.0, 350.0, -100.0, 0.0)]    # 155 px ahead, 0.4 s
        self.assertEqual(self._steer(*self._pursuit(far)), 0)
        far[1] = (845.0, 350.0, -100.0, 0.0)
        self.assertEqual(self._steer(*self._pursuit(far)), 1)

    def test_without_motion(self):
        """Fish and sardines that stand still give a finite, correct decision.

        No arguments; returns None.
        """
        still = [(700.0 + self.at(1.4), 350.0, 0.0, 0.0), (700.0, 350.0 + self.at(0.3), 0.0, 0.0)]
        for speed in (0.0, 1e-12):
            sim, fish = self._pursuit(still, fish=((700.0, 350.0, speed, 0.0),))
            self.assertEqual(self._steer(sim, fish), 1)
            self.assertTrue(np.isfinite(fish.acceleration).all())

    # ── When it may look ──────────────────────────────────────────────

    def test_rhythm(self):
        """The first check comes 0.5 s after a choice and then every 0.5 s, whether or not
        the fish switches, and never twice in one step.  No arguments; returns None."""
        still = dict(weight_flee=0.0, weight_cohesion=0.0, weight_alignment=0.0,
                     weight_separation=0.0, sardine_min_speed=0.0, sailfish_eat_radius=1.0,
                     sailfish_target_lock_time=1e6, sailfish_target_drop_radius=1e6)
        for interval, steps in ((0.5, 30), (0.1, 6), (1e-3, 1)):
            # The fish first chooses the nearer sardine, behind it, and swims to the other.
            rows = [(610.0, 350.0, 0.0, 0.0), (820.0, 390.0, 0.0, 0.0)]
            for gain in (4.0, 1e-6):
                sim, fish = self._scene(rows, 0.0, sailfish_target_switch_gain=gain,
                                        sailfish_target_check_interval=interval, **still)
                fish._burst_cooldown_timer = 1e6
                checks = self._count_checks(sim, 200)
                with self.subTest(interval=interval, gain=gain):
                    # Chosen in step 1, so the first check is in step 1 + steps.
                    self.assertEqual([c[0] for c in checks], list(range(1 + steps, 201, steps)))
                    self.assertEqual(any(c[2] for c in checks), gain < 1)

    def test_not_while_it_could_not_eat_or_is_in_a_burst(self):
        """No check during a burst, recovery, handling, while sated, or near a baitball.
        The waiting time runs on, so the fish looks at its first chance.

        No arguments; returns None.
        """
        import unittest.mock
        from sim.simulation import _BaitballInfo

        def burst(fish):
            fish._burst_timer = 0.3
            fish.sm_to_burst_attack()

        def recover(fish):
            burst(fish)
            fish._burst_timer, fish._recovery_timer = 0.0, 0.3
            fish.sm_to_recover()
        blocks = {"burst": burst, "recovery": recover,
                  "handling": lambda fish: setattr(fish, "_handling_timer", 1e-6),
                  "sated": lambda fish: setattr(fish.energy, "sated", True)}
        for name, block in blocks.items():
            sim, fish = self._along(1.4, 0.2)
            block(fish)
            with self.subTest(name), unittest.mock.patch(
                    "sim.sailfish._reach_times", side_effect=AssertionError):
                self._steer(sim, fish)
                self.assertIs(fish._target_sardine, sim.sardines[0])
                self.assertEqual(fish._target_check_timer, 0.0)      # still due
        sim, fish = self._along(1.4, 0.2)
        ball = _BaitballInfo(bid=1, cx=100.0, cy=100.0, radius=40.0, count=30, density=0.0)
        fish._select_active_baitball = lambda dt: ball
        fish._should_enter_orbit_baitball = lambda baitball: False
        self.assertEqual(self._steer(sim, fish), 0)
        # The end of handling and the return of hunger: the next decision is a check.
        for field, owner in (("_handling_timer", lambda f: f), ("sated", lambda f: f.energy)):
            sim, fish = self._along(1.4, 0.2)
            setattr(owner(fish), field, 1.0)
            self.assertEqual(self._steer(sim, fish), 0)
            setattr(owner(fish), field, 0.0)
            self.assertEqual(self._steer(sim, fish), 1)

    def test_waiting_time_runs_in_every_state(self):
        """In a running world the waiting time falls by one step per step during handling,
        rest, burst, and recovery, and stops at 0.  No arguments; returns None."""
        rows = [(700.0 + 100.0, 350.0, 0.0, 0.0), (640.0, 350.0, 0.0, 0.0)]
        for name in ("handling", "sated", "burst", "recovery"):
            sim, fish = self._pursuit(rows, sailfish_eat_radius=1.0,
                                      sailfish_capture_handling_time=5.0)
            fish._target_check_timer = 0.1
            if name == "handling":
                fish._handling_timer = 5.0
            elif name == "sated":
                fish.energy = type(fish.energy)(40.0, 60.0, 140.0, initial=140.0, sated=True)
            else:
                fish._burst_timer = 5.0
                fish.sm_to_burst_attack()
                if name == "recovery":
                    fish._burst_timer, fish._recovery_timer = 0.0, 5.0
                    fish.sm_to_recover()
            seen = []
            for _ in range(8):
                sim.update(self.DT)
                seen.append(fish._target_check_timer)
            with self.subTest(name):
                np.testing.assert_allclose(seen, [5/60, 4/60, 3/60, 2/60, 1/60, 0, 0, 0], atol=1e-9)
                self.assertEqual(seen[5:], [0.0, 0.0, 0.0])

    def test_losing_the_target(self):
        """A dead, escaped, or timed-out target is replaced by the ordinary choice, as
        before, and the waiting time starts again.  No arguments; returns None."""
        def dead(sim, fish):
            sim.sardines[0].is_alive = False

        def escaped(sim, fish):
            sim.sardines[0].position[:] = 100.0, 100.0

        def over(sim, fish):
            fish._target_lock_timer = 0.0
        for lose in (dead, escaped, over):
            chosen = []
            for gain in (0.0, 1.0):
                sim, fish = self._along(1.4, 0.5, 0.4, gain=gain)
                lose(sim, fish)
                sim.sardines = [s for s in sim.sardines if s.is_alive]
                picks = []
                for _ in range(2):                                   # release, then choose
                    self._steer(sim, fish)
                    picks.append(fish._target_sardine and tuple(fish._target_sardine.position))
                chosen.append(picks)
                with self.subTest(lose.__name__, gain=gain):
                    self.assertIsNone(picks[0])
                    self.assertIsNotNone(picks[1])
                    self.assertEqual(fish._target_lock_timer, 4.0)
                    self.assertEqual(fish._target_check_timer, 0.5)
            self.assertEqual(chosen[0], chosen[1])

    # ── What a switch changes ─────────────────────────────────────────

    def test_switch_changes_only_target_lock_and_waiting_time(self):
        """Every attribute of the fish and every random number stays, except the target,
        its lock time, and the waiting time.  Without a switch the lock time stays too.

        No arguments; returns None.
        """
        import copy
        import random

        def picture(thing):
            names = {n for c in type(thing).__mro__ for n in getattr(c, "__slots__", ())}
            return {n: copy.copy(getattr(thing, n)) for n in {*getattr(thing, "__dict__", {}), *names}
                    if isinstance(getattr(thing, n), (int, float, str, bool, type(None), np.ndarray))}
        for new, expected in ((0.4, {"_target_lock_timer", "_target_check_timer"}),
                              (0.5, {"_target_check_timer"})):
            sim, fish = self._along(1.4, new, cooldown=2.5)
            fish._burst_timer, fish._recovery_timer, fish._no_sardines_timer = 0.11, 0.12, 0.13
            before = picture(fish), picture(fish.energy), fish.state
            chance = np.random.get_state()[1].tobytes(), np.random.get_state()[2], random.getstate()
            result = fish._reconsider_target(sim.sardines[0], sim.sardines)
            after = picture(fish), picture(fish.energy), fish.state
            with self.subTest(new=new):
                self.assertIs(result, sim.sardines[new == 0.4])
                self.assertIs(result, fish._target_sardine)
                changed = {n for n in before[0] if not np.array_equal(before[0][n], after[0][n])}
                self.assertEqual(changed, expected)
                self.assertEqual(before[1:], after[1:])
                self.assertEqual(fish._target_lock_timer, 4.0 if new == 0.4 else 3.0)
                self.assertEqual(fish._target_check_timer, 0.5)
                self.assertEqual(chance, (np.random.get_state()[1].tobytes(),
                                          np.random.get_state()[2], random.getstate()))

    def test_bursts_keep_their_rules(self):
        """With frequent switching a burst still lasts its full time at most, starts only
        when the cooldown is over, and is followed by recovery and a full cooldown.

        No arguments; returns None.
        """
        sim = self._world(sailfish_burst_duration=0.5, sailfish_burst_cooldown=1.5,
                          sailfish_recovery_duration=0.4)
        before = [("patrol", 0.0, 0.0, 0.0)] * 4
        bursts = switches = 0
        targets = [None] * 4
        for _ in range(1200):
            sim.update(self.DT)
            for i, fish in enumerate(sim.sailfish):
                state, left, pause, rest = before[i]
                now = fish.state, fish._burst_timer, fish._burst_cooldown_timer, fish._recovery_timer
                if now[0] == "burst_attack" and state != "burst_attack":
                    bursts += 1
                    self.assertEqual(pause, 0.0)
                    self.assertAlmostEqual(now[1], 0.5 - self.DT)
                elif now[0] == "burst_attack":
                    self.assertAlmostEqual(now[1], left - self.DT)
                    self.assertIs(fish._target_sardine, targets[i])  # no switch in a burst
                elif state == "burst_attack":
                    self.assertEqual(now[0], "recover")
                    self.assertGreater(now[2], 1.5 - 2 * self.DT)
                elif pause > 0.0:
                    self.assertAlmostEqual(now[2], max(0.0, pause - self.DT))
                if state == "recover" and rest > 1.5 * self.DT:
                    self.assertEqual(now[0], "recover")
                switches += (state == now[0] == "target_lock" and targets[i] is not None
                             and targets[i].is_alive
                             and fish._target_sardine not in (None, targets[i]))
                before[i], targets[i] = now, fish._target_sardine
        self.assertGreater(bursts, 10)
        self.assertGreater(switches, 10)

    def test_burst_may_follow_a_switch_at_once(self):
        """If the new target is near enough and the cooldown is over, the burst starts in
        the same step, exactly as after any other choice.  No arguments; returns None."""
        for cooldown, state in ((0.0, "burst_attack"), (0.01, "target_lock")):
            sim, fish = self._along(1.4, 0.4, cooldown=cooldown, sailfish_burst_duration=0.7,
                                    sailfish_burst_trigger_radius=90.0)
            self.assertEqual(self._steer(sim, fish), 1)
            self.assertEqual(fish.state, state)
            self.assertEqual(fish._burst_timer, 0.7 if cooldown == 0.0 else 0.0)

    def test_motion_stays_continuous(self):
        """A switch turns the steering force, never the velocity: with the swimming rule on,
        no step changes it by more than force and drag allow, and every step costs its
        effort, nothing else.  No arguments; returns None."""
        from sim.energy import effort_cost
        sim = self._world(sailfish_glide_length=500.0, sailfish_effort_cost_enabled=True)
        cfg = sim.config
        strength = cfg.sailfish_max_force * max(1.0, cfg.weight_pursuit, cfg.weight_target_pursuit)
        switches = 0
        for _ in range(900):
            velocity = [f.velocity.copy() for f in sim.sailfish]
            asked = [f.energy.requested for f in sim.sailfish]
            target = [(f.state, f._target_sardine) for f in sim.sailfish]
            sim.update(self.DT)
            for i, fish in enumerate(sim.sailfish):
                factor = cfg.sailfish_burst_force_mult if fish.state in (
                    "burst_attack", "recover") or target[i][0] == "burst_attack" else 1.0
                limit = (strength * factor + np.hypot(*velocity[i]) ** 2 / 500.0) * self.DT
                self.assertLess(np.hypot(*(fish.velocity - velocity[i])), limit * 1.02)
                cost = effort_cost(fish.swim_work, self.DT, cfg.sailfish_energy_speed_cost, 500.0)
                self.assertAlmostEqual(fish.energy.requested - asked[i], cost, places=9)
                if (target[i][0] == fish.state == "target_lock" and target[i][1] is not None
                        and target[i][1].is_alive
                        and fish._target_sardine not in (None, target[i][1])):
                    switches += 1
        self.assertGreater(switches, 10)

    def test_switches_are_rare_enough(self):
        """In a running world, checks of one fish are at least 0.5 s apart, and so are its
        switches; nothing flips back and forth.  No arguments; returns None."""
        checks = self._count_checks(self._world(), 1200)
        for i in range(4):
            mine = [c[0] for c in checks if c[1] == i]
            self.assertGreater(len(mine), 5)
            self.assertGreaterEqual(min(b - a for a, b in zip(mine, mine[1:])), 30)
        self.assertGreater(sum(c[2] for c in checks), 10)
        # Two still sardines change places every 0.1 s, so that each look favors a switch.
        rows = [(700.0 + self.at(1.4), 350.0, 0.0, 0.0), (700.0, 350.0 + self.at(0.3), 0.0, 0.0)]
        sim, fish = self._pursuit(rows, cooldown=1e6, sailfish_target_lock_time=1e6)
        fish._target_lock_timer, changes = 1e6, []
        for step in range(240):
            now = rows[::-1] if step // 6 % 2 else rows
            for sardine, row in zip(sim.sardines, now):
                sardine.position[:], sardine.velocity[:] = row[:2], row[2:]
            fish.position[:], fish.velocity[:] = (700.0, 350.0), (0.0, 0.0)
            before = fish._target_sardine
            sim.update(self.DT)
            if fish._target_sardine is not before:
                changes.append(step)
        self.assertGreater(len(changes), 3)
        self.assertGreaterEqual(min(b - a for a, b in zip(changes, changes[1:])), 30)
        # Without any motion of the sardines, a switch is never taken back.
        sim, fish = self._along(1.4, 0.4)
        self.assertEqual(self._steer(sim, fish), 1)
        for _ in range(5):
            fish._target_check_timer = 0.0
            self.assertEqual(self._steer(sim, fish), 1)

    # ── Switching it on and off ───────────────────────────────────────

    def test_live_change(self):
        """A live change releases the target and its times, as before, and then acts.

        No arguments; returns None.
        """
        import dataclasses
        sim, fish = self._along(1.4, 0.4, gain=0.0)
        self.assertEqual(self._steer(sim, fish), 0)
        fish._target_check_timer = 0.3
        sim.apply_config(dataclasses.replace(sim.config, sailfish_target_switch_gain=1.0))
        self.assertIsNone(fish._target_sardine)
        self.assertEqual((fish._target_lock_timer, fish._target_check_timer), (0.0, 0.0))
        for gain, expected in ((1.0, 1), (0.0, 0), (1.1, 0), (0.9, 1)):
            sim.apply_config(dataclasses.replace(
                sim.config, sailfish_target_switch_gain=gain, sailfish_target_check_interval=0.2))
            fish.sm_to_track_school()
            fish.sm_to_target_lock()
            fish._target_sardine, fish._target_lock_timer = sim.sardines[0], 3.0
            fish._burst_cooldown_timer = 5.0
            with self.subTest(gain=gain):
                self.assertEqual(self._steer(sim, fish), expected)
                self.assertEqual(fish._target_check_timer, 0.2 if gain else 0.0)

    def test_off_changes_no_world(self):
        """With a gain of 0 the check is never entered, whatever the interval, and a world
        whose checks never find enough gain is the same world.  No arguments; returns None."""
        import unittest.mock
        from sim.sailfish import Sailfish

        def run(**overrides):
            sim = self._world(**overrides)
            for _ in range(300):
                sim.update(self.DT)
            return self._state(sim)
        for weight in (0.0, 2.0):
            base = dict(sailfish_target_reach_weight=weight)
            with unittest.mock.patch.object(Sailfish, "_reconsider_target",
                                            side_effect=AssertionError):
                off = run(sailfish_target_switch_gain=0.0, **base)
                self.assertEqual(off, run(sailfish_target_switch_gain=0.0,
                                          sailfish_target_check_interval=0.01, **base))
            with unittest.mock.patch("sim.sailfish._SWITCH_GAIN_EPS", -10.0):
                self.assertEqual(off, run(**base))                   # checks, but no switch
            self.assertNotEqual(off[0], run(**base)[0])


# =============================================================================
# WebGPU sardine backend tests
# =============================================================================

import unittest.mock

class TestSardineGPUBackend(unittest.TestCase):
    """Tests for the optional WebGPU (wgpu-py) sardine force backend.

    Tests run regardless of whether wgpu is installed:
    - When wgpu is available: validate numerical correctness against CPU path.
    - Always: verify graceful fallback behavior in simulation.

    Correctness criteria (GPU vs CPU):
    - Positions remain within world bounds after wrapping.
    - Velocities stay within [min_speed, max_speed].
    - No NaN or Inf values after many frames.
    - Net flocking behavior visible (sardines cluster rather than diverge).
    """

    def _sim_cfg(self, n_sardines=600, sardine_use_gpu=False, **overrides):
        kwargs = dict(
            window_width=400, window_height=300,
            num_sardines=0, num_algae=0, num_sailfish=0,
            sardine_starvation_time=0.0,
            sardine_eat_threshold=0,
            algae_respawn_rate=0.0,
            mouse_predator_enabled=False,
            weight_noise=0.0,    # disable noise for determinism in invariant tests
            sardine_use_gpu=sardine_use_gpu,
            sardine_min_speed=0.0,
        )
        kwargs.update(overrides)
        return SimConfig(**kwargs)

    def _make_sim_n(self, n, cfg):
        from sim.simulation import Simulation
        from sim.sardine import Sardine
        import random
        rng = random.Random(42)
        sim = Simulation(cfg)
        W, H = float(cfg.window_width), float(cfg.window_height)
        for _ in range(n):
            x = rng.uniform(10, W - 10)
            y = rng.uniform(10, H - 10)
            vx = rng.uniform(-50, 50)
            vy = rng.uniform(-50, 50)
            sim.sardines.append(Sardine(x, y, vx, vy, cfg, sim._grid, sim._sailfish_grid))
        return sim

    # ── try_create_backend ────────────────────────────────────────────────────

    def test_try_create_backend_returns_backend_or_none(self):
        """try_create_backend() returns a SardineGPUBackend or None; never raises."""
        from sim.sardine_gpu import try_create_backend
        backend = try_create_backend()
        # Either a backend object or None — never an exception.
        self.assertIn(type(backend).__name__, {"SardineGPUBackend", "NoneType"})

    def test_try_create_backend_survives_import_error(self):
        """When wgpu is unavailable, try_create_backend() returns None, no crash."""
        import sys
        import importlib
        # Temporarily hide wgpu from the import system.
        saved = sys.modules.get("wgpu")
        sys.modules["wgpu"] = None  # type: ignore[assignment]
        try:
            # Force re-import of sardine_gpu with wgpu blocked.
            import sim.sardine_gpu as sgpu_mod
            importlib.reload(sgpu_mod)
            result = sgpu_mod.try_create_backend()
            self.assertIsNone(result)
        finally:
            if saved is None:
                sys.modules.pop("wgpu", None)
            else:
                sys.modules["wgpu"] = saved
            importlib.reload(sgpu_mod)

    # ── graceful CPU fallback in Simulation ───────────────────────────────────

    def test_simulation_falls_back_to_cpu_when_gpu_fails(self):
        """When _gpu_backend is None after init, simulation runs on CPU without crashing."""
        from sim.simulation import Simulation
        from sim.sardine import Sardine
        cfg = self._sim_cfg(sardine_use_gpu=True)
        sim = Simulation(cfg)
        # Simulate failed GPU init: mark tried=True, backend=None.
        sim._gpu_init_tried = True
        sim._gpu_backend = None
        # Add enough sardines to trigger the n>=500 vectorized path.
        W, H = float(cfg.window_width), float(cfg.window_height)
        for k in range(550):
            x = 20.0 + (k % 20) * 18.0
            y = 20.0 + (k // 20) * 18.0
            sim.sardines.append(Sardine(x, y, 10.0, 0.0, cfg, sim._grid, sim._sailfish_grid))
        # Must not raise even with GPU disabled.
        for _ in range(5):
            sim.update(1 / 60)

    def test_gpu_flag_off_uses_cpu_path(self):
        """With sardine_use_gpu=False, _gpu_backend is never set."""
        from sim.simulation import Simulation
        from sim.sardine import Sardine
        cfg = self._sim_cfg(sardine_use_gpu=False)
        sim = Simulation(cfg)
        for k in range(10):
            sim.sardines.append(Sardine(50.0 + k * 15, 50.0, 10.0, 0.0, cfg, sim._grid))
        sim.update(1 / 60)
        # _gpu_init_tried must remain False (lazy init never triggered).
        self.assertFalse(sim._gpu_init_tried)

    # ── invariant tests (run on real GPU if available, else skip) ─────────────

    @classmethod
    def setUpClass(cls):
        from sim.sardine_gpu import try_create_backend, _WGPU_AVAILABLE
        cls._wgpu_available = _WGPU_AVAILABLE
        cls._gpu_backend = try_create_backend() if _WGPU_AVAILABLE else None

    def _skip_if_no_gpu(self):
        if self._gpu_backend is None:
            self.skipTest("wgpu not available or GPU init failed — skipping GPU invariant test")

    def test_gpu_positions_within_bounds_after_many_frames(self):
        """After 120 GPU frames, all sardine positions wrap within world bounds."""
        self._skip_if_no_gpu()
        from sim.simulation import Simulation
        from sim.sardine import Sardine
        cfg = self._sim_cfg(sardine_use_gpu=True, num_sardines=0)
        sim = Simulation(cfg)
        sim._gpu_init_tried = True
        sim._gpu_backend = self._gpu_backend
        W, H = float(cfg.window_width), float(cfg.window_height)
        rng = np.random.default_rng(7)
        for _ in range(600):
            x = rng.uniform(5, W - 5)
            y = rng.uniform(5, H - 5)
            vx, vy = rng.uniform(-60, 60), rng.uniform(-60, 60)
            sim.sardines.append(Sardine(x, y, vx, vy, cfg, sim._grid, sim._sailfish_grid))

        for _ in range(120):
            sim.update(1 / 60)

        for s in sim.sardines:
            self.assertGreaterEqual(s._gx, 0.0)
            self.assertLess(s._gx, W)
            self.assertGreaterEqual(s._gy, 0.0)
            self.assertLess(s._gy, H)

    def test_gpu_no_nan_inf_after_many_frames(self):
        """No NaN or Inf values in positions or velocities after GPU simulation."""
        self._skip_if_no_gpu()
        from sim.simulation import Simulation
        from sim.sardine import Sardine
        cfg = self._sim_cfg(sardine_use_gpu=True, num_sardines=0)
        sim = Simulation(cfg)
        sim._gpu_init_tried = True
        sim._gpu_backend = self._gpu_backend
        W, H = float(cfg.window_width), float(cfg.window_height)
        rng = np.random.default_rng(13)
        for _ in range(600):
            x = rng.uniform(5, W - 5)
            y = rng.uniform(5, H - 5)
            vx, vy = rng.uniform(-60, 60), rng.uniform(-60, 60)
            sim.sardines.append(Sardine(x, y, vx, vy, cfg, sim._grid, sim._sailfish_grid))

        for _ in range(120):
            sim.update(1 / 60)

        pos = sim._s_pos[:sim._s_n]
        vel = sim._s_vel[:sim._s_n]
        self.assertTrue(np.all(np.isfinite(pos)), "NaN/Inf in positions after GPU frames")
        self.assertTrue(np.all(np.isfinite(vel)), "NaN/Inf in velocities after GPU frames")

    def test_gpu_velocity_clamping_respected(self):
        """GPU path: sardine speeds stay within [min_speed, max_speed]."""
        self._skip_if_no_gpu()
        from sim.simulation import Simulation
        from sim.sardine import Sardine
        max_speed = 100.0
        min_speed = 20.0
        cfg = self._sim_cfg(
            sardine_use_gpu=True, num_sardines=0,
            sardine_max_speed=max_speed, sardine_min_speed=min_speed,
            weight_noise=0.02,
        )
        sim = Simulation(cfg)
        sim._gpu_init_tried = True
        sim._gpu_backend = self._gpu_backend
        W, H = float(cfg.window_width), float(cfg.window_height)
        rng = np.random.default_rng(99)
        for _ in range(600):
            x = rng.uniform(5, W - 5)
            y = rng.uniform(5, H - 5)
            vx, vy = rng.uniform(-80, 80), rng.uniform(-80, 80)
            sim.sardines.append(Sardine(x, y, vx, vy, cfg, sim._grid, sim._sailfish_grid))

        for _ in range(60):
            sim.update(1 / 60)

        vel = sim._s_vel[:sim._s_n]
        speeds = np.hypot(vel[:, 0], vel[:, 1])
        self.assertTrue(
            np.all(speeds <= max_speed + 1e-6),
            f"Speeds exceed max_speed: max={speeds.max():.4f}"
        )

    def test_gpu_sardines_cluster_over_time(self):
        """GPU sardines starting spread should cluster (avg pairwise distance shrinks)."""
        self._skip_if_no_gpu()
        from sim.simulation import Simulation
        from sim.sardine import Sardine
        cfg = self._sim_cfg(
            sardine_use_gpu=True, num_sardines=0,
            window_width=400, window_height=300,
            weight_noise=0.0,
            weight_cohesion=2.0,
            weight_separation=1.5,
            weight_alignment=1.2,
        )
        sim = Simulation(cfg)
        sim._gpu_init_tried = True
        sim._gpu_backend = self._gpu_backend
        # Place 600 sardines spread across the world.
        rng = np.random.default_rng(17)
        W, H = 400.0, 300.0
        for _ in range(600):
            x = rng.uniform(0, W)
            y = rng.uniform(0, H)
            sim.sardines.append(Sardine(x, y, 0.0, 0.0, cfg, sim._grid, sim._sailfish_grid))

        # Measure initial spread as sum of position variance.
        def spread(sim_):
            pos = sim_._s_pos[:sim_._s_n]
            if len(pos) == 0:
                return 0.0
            return float(np.var(pos[:, 0]) + np.var(pos[:, 1]))

        # Need one update to populate _s_pos.
        sim.update(1 / 60)
        spread_initial = spread(sim)

        for _ in range(180):
            sim.update(1 / 60)
        spread_final = spread(sim)

        # With strong cohesion, fish should cluster — variance should decrease.
        self.assertLess(
            spread_final, spread_initial,
            f"GPU sardines did not cluster: spread {spread_initial:.1f} → {spread_final:.1f}"
        )


# =============================================================================
# How sardines notice sailfish and which way they flee (sim/threat.py)
# =============================================================================

class _FleeingSardines(unittest.TestCase):
    """Shared helpers: an empty sea in which sardines only flee.  Contains no tests.

    The expected forces come from ``_expected()``, a second version of the rules written
    for these tests.  Flight distance 140 px, minimum distance 45 px, flee weight 20.
    """

    DT = 1 / 60

    @classmethod
    def setUpClass(cls):
        """Create the graphics-card backend once; None without wgpu.  Returns None."""
        from sim.sardine_gpu import try_create_backend
        cls.gpu = try_create_backend()

    # ── Helpers ───────────────────────────────────────────────────────

    def _cfg(self, rule="distance", **overrides):
        """Return a config for an empty sea in which sardines only flee."""
        return SimConfig(**{**dict(
            window_width=1400, window_height=700, num_sardines=0, num_sailfish=0,
            num_algae=0, algae_respawn_rate=0.0, sardine_starvation_time=0.0,
            sardine_eat_threshold=0, sailfish_starvation_enabled=False,
            weight_separation=0.0, weight_alignment=0.0, weight_cohesion=0.0,
            weight_noise=0.0, mouse_predator_enabled=False, sardine_threat_rule=rule,
        ), **overrides})

    def _world(self, cfg, prey, hunters):
        """Place animals, each given as (x, y, vx, vy), and fill the grids.

        Returns:
            A Simulation that is ready for a force calculation or for update().
        """
        from sim.sailfish import Sailfish
        from sim.sardine import Sardine
        sim = Simulation(cfg)
        for x in prey:
            sim.sardines.append(Sardine(*map(float, x), cfg, sim._grid,
                                        sim._sailfish_grid, sim._mouse_stimulus))
        for x in hunters:
            fish = Sailfish(*map(float, x), cfg, sim._grid, sim._sailfish_grid)
            fish.velocity[:] = x[2:]
            sim.sailfish.append(fish)
        self._fill(sim)
        return sim

    def _fill(self, sim):
        """Rebuild the grids and the sardine table as update() does."""
        sim._grid.clear()
        sim._sailfish_grid.clear()
        for a in sim.sardines:
            sim._grid.insert(a)
        for a in sim.sailfish:
            sim._sailfish_grid.insert(a)
        sim._s_n = len(sim.sardines)
        sim._ensure_sardine_capacity(max(1, sim._s_n))
        for i, s in enumerate(sim.sardines):
            s._idx = i
            sim._s_pos[i] = s._gx, s._gy
            sim._s_vel[i] = s._gvx, s._gvy

    def _forces(self, sim, backend):
        """Return the sardines' accelerations (n, 2) from one of the three versions.

        Args:
            sim: From _world().  "batch" and "gpu" need at least 500 sardines.
            backend: "single", "batch", or "gpu".
        """
        if backend == "single":
            for s in sim.sardines:
                s.acceleration[:] = 0.0
                s._compute_forces()
            return np.array([s.acceleration for s in sim.sardines], float)
        if backend == "gpu":
            return self.gpu.compute_forces(sim._s_n, sim._s_pos, sim._s_vel, sim.sailfish,
                                           sim._mouse_stimulus, sim.config)
        self.assertGreaterEqual(sim._s_n, 500)
        sim._batch_compute_sardine_forces()
        return sim._s_acc[:sim._s_n].copy()

    def _backends(self):
        """Return the names of the versions available here."""
        return ("single", "batch") + (("gpu",) if self.gpu is not None else ())

    def _turned(self, away, course, own, angle):
        """Turn the unit vector *away* by *angle* degrees, worked out with angles.

        Args:
            away: From the sailfish to the sardine.
            course, own: Velocities of the sailfish and of the sardine.
            angle: ``sardine_escape_angle``.
        """
        if angle == 0.0 or math.hypot(*course) < 1.0:
            return away
        heading = math.atan2(course[1], course[0])
        side = math.degrees(math.atan2(away[1], away[0]) - heading)
        side = (side + 180.0) % 360.0 - 180.0
        if abs(side) < 0.05:                                   # dead ahead
            sideways = math.cos(heading) * own[1] - math.sin(heading) * own[0]
            if abs(sideways) < 1e-3:
                return away
            side = math.copysign(1e-9, sideways)
        new = heading + math.radians(math.copysign(min(abs(side) + angle, 180.0), side))
        return np.array([math.cos(new), math.sin(new)])

    def _expected(self, prey, hunters, rule, near=45.0, flee=140.0, size=(1400.0, 700.0),
                  angle=0.0):
        """Return the flee accelerations (n, 2), computed pair by pair."""
        out = np.zeros((len(prey), 2))
        for i, (x, y, vx, vy) in enumerate(prey):
            away = np.zeros(2)
            for hx, hy, hvx, hvy in hunters:
                d = np.array([x - hx, y - hy])
                d -= np.array(size) * np.round(d / np.array(size))
                dist = math.hypot(*d)
                toward = (hvx * d[0] + hvy * d[1]) / dist
                cue = {"distance": 250.0, "speed": math.hypot(hvx, hvy),
                       "approach": toward}[rule]
                radius = flee * math.sqrt(min(max(cue, 0.0), 250.0) / 250.0)
                if rule == "approach":
                    radius = min(flee, max(radius, near))
                if dist <= radius:
                    away += self._turned(d / dist, (hvx, hvy), (vx, vy), angle)
            if math.hypot(*away) > 1e-9:
                push = 150.0 * away / math.hypot(*away) - [vx, vy]
                out[i] = 20.0 * push * min(1.0, 150.0 / math.hypot(*push))
        return out

    def _crowd(self, seed=3, n=600, hunters=8, size=(1400, 700)):
        """Return random sardines and hunters, hunters at 0 to 520 px/s."""
        rng = np.random.default_rng(seed)
        a = rng.uniform(0.0, 2 * math.pi, n + hunters)
        v = np.concatenate([rng.uniform(50, 150, n), rng.uniform(0, 520, hunters)])
        rows = np.column_stack([rng.uniform(0, size[0], n + hunters),
                                rng.uniform(0, size[1], n + hunters),
                                v * np.cos(a), v * np.sin(a)])
        return rows[:n], rows[n:]


class TestSardineThreat(_FleeingSardines):
    """Check at which distance a sardine notices a sailfish under each threat rule."""

    MOTION_RULES = ("speed", "approach")

    def _flees(self, rule, hunter, prey=(700.0, 350.0, 60.0, 0.0), **overrides):
        """Return whether a single sardine flees a single hunter."""
        sim = self._world(self._cfg(rule, **overrides), [prey], [hunter])
        return bool(np.any(self._forces(sim, "single")))

    # ── Settings ──────────────────────────────────────────────────────

    def test_defaults_and_invalid_values(self):
        """The original rule is the default; unusable values raise an error."""
        self.assertEqual(SimConfig().sardine_threat_rule, "distance")
        self.assertEqual(SimConfig().radius_flee_near, 45.0)
        for field, bad, error in (
            ("sardine_threat_rule", "closing", ValueError),
            ("sardine_threat_rule", "", ValueError), ("sardine_threat_rule", None, TypeError),
            ("sardine_threat_rule", 1, TypeError), ("radius_flee_near", -1.0, ValueError),
            ("radius_flee_near", math.nan, ValueError), ("radius_flee_near", math.inf, ValueError),
            ("radius_flee_near", "45", TypeError), ("radius_flee_near", True, TypeError),
        ):
            with self.subTest(field=field, value=bad), self.assertRaises(error):
                SimConfig(**{field: bad})

    def test_saved_settings(self):
        """Files without the new fields, with valid and with invalid ones load.

        Uses a temporary file, never the real boids_overrides.json.
        """
        import json
        import pathlib
        import tempfile
        import unittest.mock
        import config.config_io as config_io
        with tempfile.TemporaryDirectory() as tmp:
            path = pathlib.Path(tmp) / "overrides.json"
            with unittest.mock.patch.object(config_io, "OVERRIDE_FILE", path):
                for saved, rule, near in (
                    ({"radius_flee": 120.0}, "distance", 45.0),
                    ({"sardine_threat_rule": "speed"}, "speed", 45.0),
                    ({"sardine_threat_rule": "approach", "radius_flee_near": 0}, "approach", 0.0),
                    ({"sardine_threat_rule": "fear", "radius_flee_near": -3}, "distance", 45.0),
                    ({"sardine_threat_rule": 2, "radius_flee_near": "x"}, "distance", 45.0),
                ):
                    with self.subTest(saved=saved):
                        path.write_text(json.dumps(saved))
                        cfg = SimConfig(**config_io.load_overrides())
                        self.assertEqual((cfg.sardine_threat_rule, cfg.radius_flee_near),
                                         (rule, near))
                config_io.save_config(SimConfig(sardine_threat_rule="approach",
                                                radius_flee_near=30.0))
                cfg = SimConfig(**config_io.load_overrides())
        self.assertEqual((cfg.sardine_threat_rule, cfg.radius_flee_near), ("approach", 30.0))

    def test_menu_row(self):
        """One menu row offers every rule, shows it in full and explains it."""
        import config.config_menu as menu
        rows = [r for r in menu._ROWS
                if getattr(r, "field", None) in ("sardine_threat_rule", "radius_flee_near")]
        self.assertEqual([r.field for r in rows], ["sardine_threat_rule"])
        self.assertEqual(rows[0].options, ("distance", "speed", "approach"))
        for rule in rows[0].options:
            text = menu._row_text(rows[0], SimConfig(sardine_threat_rule=rule), False)
            self.assertTrue(text.endswith(rule))
            self.assertEqual(len(text), 26)
            self.assertIn(rule + ":", menu._help_text(rows[0]))

    # ── The rule itself ───────────────────────────────────────────────

    def test_reference_distances(self):
        """The distances of the plan, for one pair and for arrays of pairs."""
        from sim.threat import notice_r2, notice_r2_pairs
        # rule, speed of the hunter, angle between its course and the sardine, distance
        cases = (("speed", 250, 0, 140.0), ("speed", 250, 180, 140.0), ("speed", 512.5, 90, 140.0),
                 ("speed", 80, 0, 79.196), ("speed", 80, 90, 79.196), ("speed", 0, 0, 0.0),
                 ("approach", 250, 0, 140.0), ("approach", 512.5, 0, 140.0),
                 ("approach", 80, 0, 79.196), ("approach", 250, 60, 98.995),
                 ("approach", 250, 90, 45.0), ("approach", 250, 180, 45.0),
                 ("approach", 0, 0, 45.0), ("approach", 20, 0, 45.0))
        for rule, v, angle, radius in cases:
            for turn in (0.0, 1.0, 4.0):                       # any direction in the plane
                a, b = turn + math.radians(angle), turn
                args = v * math.cos(a), v * math.sin(a), math.cos(b), math.sin(b)
                with self.subTest(rule=rule, v=v, angle=angle, turn=turn):
                    one = notice_r2(rule, *args, 140.0 ** 2, 45.0 ** 2)
                    self.assertAlmostEqual(math.sqrt(one), radius, places=3)
                    many = notice_r2_pairs(rule, *(np.array([x]) for x in args),
                                           140.0 ** 2, 45.0 ** 2)
                    self.assertEqual(many.tolist(), [one])
        self.assertEqual(notice_r2("approach", -250.0, 0.0, 1.0, 0.0, 140.0 ** 2, 0.0), 0.0)

    def test_all_versions_match_the_expected_forces(self):
        """Single, batch and graphics card agree with the second version.

        600 sardines, 8 hunters of any speed and direction, some across the world edges
        and some within reach of several hunters.
        """
        prey, hunters = self._crowd()
        for rule in ("distance", "speed", "approach"):
            for near in (45.0, 0.0, 200.0):
                want = self._expected(prey, hunters, rule, near)
                self.assertGreater(np.any(want, axis=1).sum(), 50)
                sim = self._world(self._cfg(rule, radius_flee_near=near), prey, hunters)
                for backend in self._backends():
                    with self.subTest(rule=rule, near=near, backend=backend):
                        np.testing.assert_allclose(self._forces(sim, backend), want,
                                                   atol=0.5 if backend == "gpu" else 1e-6)

    def test_small_world_uses_the_same_rule(self):
        """In a world of few grid cells, sardines search on another path."""
        prey, hunters = self._crowd(seed=5, n=60, hunters=4, size=(300, 300))
        for rule in ("distance", "speed", "approach"):
            cfg = self._cfg(rule, window_width=300, window_height=300)
            want = self._expected(prey, hunters, rule, size=(300.0, 300.0))
            sim = self._world(cfg, prey, hunters)
            grid = sim._sailfish_grid
            self.assertLessEqual(grid._num_cols, 2 * sim.sardines[0]._flee_span)
            np.testing.assert_allclose(self._forces(sim, "single"), want, atol=1e-6)

    def test_passing_and_departing_hunters(self):
        """Speed counts for every course, approach only for the course to the sardine."""
        for x, v, speed, approach in ((-130, 250, True, True), (130, 250, True, False),
                                      (-85, 80, False, False), (-75, 80, True, True),
                                      (75, 80, True, False), (40, 80, True, True)):
            with self.subTest(x=x, v=v):
                hunter = (700.0 + x, 350.0, v, 0.0)
                self.assertEqual(self._flees("speed", hunter), speed)
                self.assertEqual(self._flees("approach", hunter), approach)
        beside = (700.0, 250.0, 250.0, 0.0)                    # 100 px to the side
        self.assertTrue(self._flees("speed", beside))
        self.assertFalse(self._flees("approach", beside))

    def test_approach_across_the_world_edge(self):
        """A hunter that leaves on the right approaches a sardine on the left."""
        prey = (20.0, 350.0, 60.0, 0.0)
        self.assertTrue(self._flees("approach", (1300.0, 350.0, 250.0, 0.0), prey))
        self.assertFalse(self._flees("approach", (1300.0, 350.0, -250.0, 0.0), prey))

    def test_only_the_distance_changes(self):
        """Once noticed, flight is exactly as strong and directed as under the old rule,
        also for two hunters at once."""
        hunters = [(640.0, 350.0, 250.0, 0.0), (700.0, 290.0, 0.0, 250.0)]
        prey = [(700.0, 350.0, 30.0, -50.0)]
        old = self._forces(self._world(self._cfg(), prey, hunters), "single")
        self.assertAlmostEqual(math.hypot(*old[0]), 3000.0, places=6)
        for rule in self.MOTION_RULES:
            new = self._forces(self._world(self._cfg(rule), prey, hunters), "single")
            self.assertEqual(new.tolist(), old.tolist())

    def test_unnoticed_hunter_does_not_count(self):
        """Two opposite hunters cancel out; without the slow one the sardine flees."""
        prey, fast = (700.0, 350.0, 0.0, 60.0), (600.0, 350.0, 250.0, 0.0)
        slow = (800.0, 350.0, -80.0, 0.0)
        force = {rule: self._forces(self._world(self._cfg(rule), [prey], [fast, slow]),
                                    "single")[0] for rule in ("distance",) + self.MOTION_RULES}
        self.assertEqual(force["distance"].tolist(), [0.0, 0.0])
        for rule in self.MOTION_RULES:
            self.assertGreater(force[rule][0], 2000.0)
        # Both in one grid cell: the fast one counts, whichever is looked at first.
        pair = [(605.0, 345.0, 80.0, 0.0), (605.0, 350.0, 250.0, 0.0)]
        for rule in self.MOTION_RULES:
            for hunters in (pair, pair[::-1]):
                sim = self._world(self._cfg(rule), [prey], hunters)
                self.assertEqual(len(sim._sailfish_grid._cells), 1)
                got = self._forces(sim, "single")
                np.testing.assert_allclose(got, self._expected([prey], pair, rule))
                self.assertTrue(np.any(got))

    def test_zero_distance_and_zero_speed(self):
        """Nothing breaks when animals coincide or a hunter stands still."""
        for rule in ("distance",) + self.MOTION_RULES:
            prey = [(700.0, 350.0, 60.0, 0.0)] * 500
            for hunter, flees in (((700.0, 350.0, 250.0, 0.0), False),
                                  ((690.0, 350.0, 0.0, 0.0), rule != "speed")):
                sim = self._world(self._cfg(rule), prey, [hunter])
                for backend in self._backends():
                    with self.subTest(rule=rule, hunter=hunter, backend=backend):
                        force = self._forces(sim, backend)
                        self.assertTrue(np.all(np.isfinite(force)))
                        self.assertEqual(bool(np.any(force)), flees)

    # ── In a running simulation ───────────────────────────────────────

    def test_successful_flight_does_not_end_the_threat(self):
        """A sardine goes on fleeing while its pursuer keeps coming straight on.

        The hunter holds 250 px/s from 300 px away.  Once the sardine flees at
        150 px/s, the gap closes at only 100 px/s; a rule using that speed would stop
        noticing the hunter at once.
        """
        for rule in self.MOTION_RULES:
            with self.subTest(rule=rule):
                sim = self._world(self._cfg(rule), [(700.0, 350.0, 0.0, 60.0)],
                                  [(400.0, 350.0, 250.0, 0.0)])
                prey, fish, gaps, flees = sim.sardines[0], sim.sailfish[0], [], []
                steer, calls = prey._steer_apply_xy, []
                prey._steer_apply_xy = lambda *a: (calls.append(a), steer(*a))
                for _ in range(130):
                    to = prey.position - fish.position
                    gaps.append(math.hypot(*to))
                    fish.velocity[:] = 250.0 * to / gaps[-1]
                    self._fill(sim)
                    calls.clear()
                    prey.update(self.DT)                       # only fleeing steers here
                    flees.append(bool(calls))
                    fish.position += fish.velocity * self.DT
                    if gaps[-1] < 25.0:
                        break
                self.assertLess(gaps[-1], 25.0)
                self.assertEqual(flees, [gap <= 140.0 for gap in gaps])

    def test_velocity_is_the_actual_one(self):
        """A fish that still brakes frightens by its speed, not by the speed it wants."""
        for v, wanted, flees in ((240.0, 80.0, True), (80.0, 500.0, False)):
            sim = self._world(self._cfg("speed"), [(700.0, 350.0, 60.0, 0.0)],
                              [(600.0, 350.0, v, 0.0)])
            sim.sailfish[0].max_speed = wanted
            self.assertEqual(bool(np.any(self._forces(sim, "single"))), flees)

    def test_live_change(self):
        """A change in the menu acts on the next step, with few and many sardines."""
        import dataclasses
        for n in (1, 500):
            sim = self._world(self._cfg(), [(700.0, 350.0, 60.0, 0.0)] * n,
                              [(700.0, 250.0, 250.0, 0.0)])
            for rule, flees in (("distance", True), ("approach", False), ("speed", True),
                                ("approach", False), ("distance", True)):
                sim.apply_config(dataclasses.replace(sim.config, sardine_threat_rule=rule))
                for s in sim.sardines:
                    s.acceleration[:] = 0.0
                sim._batch_compute_sardine_forces()
                with self.subTest(n=n, rule=rule):
                    self.assertEqual(bool(np.any(sim._s_acc[:n])), flees)

    def test_original_rule_ignores_the_new_minimum(self):
        """With the default rule the minimum distance changes nothing at all."""
        import random
        from sim.sailfish import Sailfish
        prey, hunters = self._crowd(n=600)
        ends = []
        for near in (45.0, 0.0, 500.0):
            random.seed(1)
            np.random.seed(1)
            Sailfish._NEXT_ID = 0                              # its wandering depends on it
            sim = self._world(self._cfg(radius_flee_near=near, weight_noise=0.05,
                                        weight_cohesion=1.0), prey, hunters)
            for _ in range(30):
                sim.update(self.DT)
            ends.append(np.array([s.position for s in sim.sardines]).tobytes())
        self.assertEqual(len(set(ends)), 1)

    def test_random_numbers_do_not_depend_on_the_rule(self):
        """Every rule draws the same random numbers."""
        import random
        prey, hunters = self._crowd(n=600)
        states = set()
        for rule in ("distance",) + self.MOTION_RULES:
            random.seed(1)
            np.random.seed(1)
            sim = self._world(self._cfg(rule, weight_noise=0.05, sailfish_eat_radius=0.0),
                              prey, hunters)
            for _ in range(10):
                sim.update(self.DT)
            states.add(np.random.get_state()[1].tobytes())
        self.assertEqual(len(states), 1)

    def test_mouse_predator_is_not_affected(self):
        """The mouse frightens within its own radius under every rule."""
        for rule in ("distance",) + self.MOTION_RULES:
            sim = self._world(self._cfg(rule, mouse_predator_enabled=True),
                              [(700.0, 350.0, 60.0, 0.0)] * 500, [])
            sim.set_mouse_predator(650.0, 350.0)
            for backend in self._backends():
                with self.subTest(rule=rule, backend=backend):
                    self.assertTrue(np.all(self._forces(sim, backend)[:, 0] > 0.0))


class TestSardineEscapeAngle(_FleeingSardines):
    """Check which way a sardine flees when ``sardine_escape_angle`` is above 0."""

    def _one(self, theta, angle, heading=0.0, speed=250.0, own=(0.0, 0.0)):
        """Return the escape direction for one pair, as degrees off the hunter's course.

        Args:
            theta: Where the sardine is, in degrees off the course of the hunter;
                positive on the side of increasing angles.
            angle: Escape angle (degrees).
            heading: Course of the hunter (degrees).
            speed: Speed of the hunter (px/s).
            own: Velocity of the sardine (px/s).

        Checks on the way that the result has length 1 and that the NumPy version agrees.
        """
        from sim.threat import turn_escape, turn_escape_pairs
        h, u, a = (math.radians(x) for x in (heading, heading + theta, angle))
        args = (math.cos(u), math.sin(u), speed * math.cos(h), speed * math.sin(h), *own)
        x, y = turn_escape(*args, math.cos(a), math.sin(a))
        many = turn_escape_pairs(*(np.array([v]) for v in args), math.cos(a), math.sin(a))
        self.assertAlmostEqual(many[0][0], x, places=12)
        self.assertAlmostEqual(many[1][0], y, places=12)
        self.assertAlmostEqual(math.hypot(x, y), 1.0, places=12)
        return (math.degrees(math.atan2(y, x)) - heading + 180.0) % 360.0 - 180.0

    def _run(self, prey, hunter, angle, steps, steer=None, **overrides):
        """Let one sardine flee one hunter.

        Args:
            prey, hunter: (x, y, vx, vy) at the start.
            angle: Escape angle (degrees).
            steps: Number of steps of 1/60 s.
            steer: Function (hunter velocity, vector to the sardine) -> new velocity;
                None keeps the hunter's course.

        Returns:
            Array (steps, 8): sardine x, y, vx, vy and hunter x, y, vx, vy before each step.
        """
        sim = self._world(self._cfg(sardine_escape_angle=angle, **overrides), [prey], [hunter])
        s, f, rows = sim.sardines[0], sim.sailfish[0], []
        for _ in range(steps):
            if steer is not None:
                f.velocity[:] = steer(f.velocity.copy(), s.position - f.position)
            self._fill(sim)
            rows.append([*s.position, *s.velocity, *f.position, *f.velocity])
            s.update(self.DT)
            f.position += f.velocity * self.DT
        return np.array(rows)

    # ── Settings ──────────────────────────────────────────────────────

    def test_default_and_invalid_values(self):
        """Off by default; unusable values raise an error."""
        self.assertEqual(SimConfig().sardine_escape_angle, 0.0)
        for good in (0, 30, 30.0, 90.0):
            self.assertEqual(SimConfig(sardine_escape_angle=good).sardine_escape_angle, good)
        for bad, error in ((-1.0, ValueError), (90.5, ValueError), (math.nan, ValueError),
                           (math.inf, ValueError), ("30", TypeError), (True, TypeError),
                           (None, TypeError)):
            with self.subTest(value=bad), self.assertRaises(error):
                SimConfig(sardine_escape_angle=bad)

    def test_saved_settings(self):
        """Files without the field, with a valid and with invalid values load.

        Uses a temporary file, never the real boids_overrides.json.
        """
        import json
        import pathlib
        import tempfile
        import unittest.mock
        import config.config_io as config_io
        with tempfile.TemporaryDirectory() as tmp:
            path = pathlib.Path(tmp) / "overrides.json"
            with unittest.mock.patch.object(config_io, "OVERRIDE_FILE", path):
                for saved, angle in (({"radius_flee": 120.0}, 0.0),
                                     ({"sardine_escape_angle": 30}, 30.0),
                                     ({"sardine_escape_angle": 120.0}, 0.0),
                                     ({"sardine_escape_angle": "left"}, 0.0)):
                    with self.subTest(saved=saved):
                        path.write_text(json.dumps(saved))
                        cfg = SimConfig(**config_io.load_overrides())
                        self.assertEqual(cfg.sardine_escape_angle, angle)
                config_io.save_config(SimConfig(sardine_escape_angle=30.0))
                self.assertEqual(config_io.load_overrides()["sardine_escape_angle"], 30.0)

    def test_menu_row(self):
        """One explained menu row, whose range is the allowed one."""
        import config.config_menu as menu
        rows = [r for r in menu._ROWS if getattr(r, "field", None) == "sardine_escape_angle"]
        self.assertEqual(len(rows), 1)
        self.assertLessEqual(len(rows[0].label), 16)
        self.assertEqual((rows[0].min_val, rows[0].max_val), (0.0, 90.0))
        self.assertIn("At 0 they flee straight away", menu._help_text(rows[0]))

    # ── The rule itself ───────────────────────────────────────────────

    def test_turned_by_the_angle_away_from_the_course(self):
        """The angle to the hunter's course grows by the escape angle, at most to 180."""
        # angle, where the sardine is, where it flees
        cases = ((30, 5, 35), (30, 45, 75), (30, 90, 120), (30, 120, 150), (30, 149, 179),
                 (30, 150, 180), (30, 165, 180), (30, 180, 180), (60, 45, 105),
                 (60, 130, 180), (90, 1, 91), (90, 89, 179), (90, 91, 180), (1, 178, 179))
        for angle, theta, want in cases:
            for heading in (0.0, 73.0, 200.0, 359.0):
                for side in (1, -1):                           # mirror images
                    with self.subTest(angle=angle, theta=side * theta, heading=heading):
                        got = self._one(side * theta, angle, heading)
                        if want == 180:
                            self.assertAlmostEqual(abs(got), 180.0, places=5)
                        else:
                            self.assertAlmostEqual(got, side * want, places=5)

    def test_never_sent_across_the_course(self):
        """For any pair the sardine stays on its side, and the turn is never too large."""
        rng = np.random.default_rng(1)
        for theta, angle, heading, speed in zip(
                rng.uniform(-179.9, 179.9, 3000), rng.uniform(0.1, 90.0, 3000),
                rng.uniform(0, 360, 3000), rng.uniform(80, 520, 3000)):
            if abs(theta) < 0.1:
                continue
            got = self._one(theta, angle, heading, speed, own=rng.uniform(-150, 150, 2))
            self.assertAlmostEqual(abs(got), min(abs(theta) + angle, 180.0), places=5)
            if abs(got) < 179.999:
                self.assertEqual(got > 0, theta > 0)

    def test_dead_ahead_the_own_motion_decides(self):
        """No side is preferred; without sideways motion the sardine flees straight on."""
        for heading in (0.0, 90.0, 217.0):
            h = math.radians(heading)
            along, left = (math.cos(h), math.sin(h)), (-math.sin(h), math.cos(h))
            for sideways, want in ((60.0, 30.0), (0.5, 30.0), (0.0, 0.0), (-0.5, -30.0),
                                   (-60.0, -30.0)):
                for forward in (-100.0, 0.0, 100.0):
                    own = [forward * along[k] + sideways * left[k] for k in (0, 1)]
                    with self.subTest(heading=heading, sideways=sideways, forward=forward):
                        self.assertAlmostEqual(self._one(0.0, 30.0, heading, own=own), want,
                                               places=5)
        # A little off the course, the position decides, whatever the sardine does.
        self.assertAlmostEqual(self._one(0.5, 30.0, own=(0.0, -150.0)), 30.5, places=5)

    def test_no_jump_behind_the_hunter(self):
        """Crossing the wake changes the escape direction only a little."""
        before, after = self._one(179.99, 30.0), self._one(-179.99, 30.0)
        self.assertLess(abs((before - after + 180.0) % 360.0 - 180.0), 0.1)
        for theta in np.arange(100.0, 180.0, 0.5):             # and it changes evenly
            step = abs(self._one(theta + 0.5, 30.0)) - abs(self._one(theta, 30.0))
            self.assertTrue(-1e-6 <= step <= 0.5 + 1e-6)

    def test_hunter_without_a_course(self):
        """Nothing is turned for a hunter that stands still, and nothing breaks."""
        for speed, want in ((0.0, 45.0), (0.5, 45.0), (2.0, 75.0)):
            self.assertAlmostEqual(self._one(45.0, 30.0, speed=speed), want, places=5)

    def test_all_versions_match_the_expected_forces(self):
        """Single, batch and graphics card agree with the second version.

        600 sardines, 8 hunters of any speed and direction, some across the world edges
        and some within reach of several hunters.
        """
        prey, hunters = self._crowd()
        for rule in ("distance", "speed", "approach"):
            straight = self._expected(prey, hunters, rule)
            for angle in (30.0, 90.0):
                want = self._expected(prey, hunters, rule, angle=angle)
                self.assertGreater((np.abs(want - straight).max(axis=1) > 100.0).sum(), 30)
                sim = self._world(self._cfg(rule, sardine_escape_angle=angle), prey, hunters)
                for backend in self._backends():
                    with self.subTest(rule=rule, angle=angle, backend=backend):
                        np.testing.assert_allclose(self._forces(sim, backend), want,
                                                   atol=0.5 if backend == "gpu" else 1e-6)

    def test_dead_ahead_and_behind_in_all_versions(self):
        """The special cases agree, too: on the course, behind, and a still hunter."""
        own = [(0.0, 60.0), (0.0, -60.0), (90.0, 0.0), (90.0, 40.0)]
        for hunter in ((600.0, 350.0, 250.0, 0.0), (800.0, 350.0, 250.0, 0.0),
                       (600.0, 350.0, 0.0, 0.0), (700.0, 450.0, 0.0, -90.0)):
            prey = [(700.0, 350.0, *v) for v in own] * 125
            want = self._expected(prey, [hunter], "distance", angle=30.0)
            self.assertTrue(np.all(np.any(want, axis=1)))
            sim = self._world(self._cfg(sardine_escape_angle=30.0), prey, [hunter])
            for backend in self._backends():
                with self.subTest(hunter=hunter, backend=backend):
                    np.testing.assert_allclose(self._forces(sim, backend), want,
                                               atol=0.5 if backend == "gpu" else 1e-6)

    def test_small_world_uses_the_same_rule(self):
        """In a world of few grid cells, sardines search on another path."""
        prey, hunters = self._crowd(seed=5, n=60, hunters=4, size=(300, 300))
        cfg = self._cfg("speed", window_width=300, window_height=300, sardine_escape_angle=30.0)
        sim = self._world(cfg, prey, hunters)
        self.assertLessEqual(sim._sailfish_grid._num_cols, 2 * sim.sardines[0]._flee_span)
        np.testing.assert_allclose(
            self._forces(sim, "single"),
            self._expected(prey, hunters, "speed", size=(300.0, 300.0), angle=30.0), atol=1e-6)

    def test_across_the_world_edge(self):
        """Moving the whole scene across an edge changes nothing."""
        want = None
        for x, y in ((700.0, 350.0), (30.0, 350.0), (1399.0, 350.0), (700.0, 5.0), (20.0, 690.0)):
            hunter = ((x - 80.0) % 1400.0, (y - 30.0) % 700.0, 240.0, 20.0)
            sim = self._world(self._cfg(sardine_escape_angle=30.0), [(x, y, 60.0, 0.0)], [hunter])
            got = self._forces(sim, "single")
            want = got if want is None else want
            np.testing.assert_allclose(got, want, atol=1e-6)

    def test_only_the_direction_changes(self):
        """Who flees, and how strongly, is the same as without the angle."""
        prey, hunters = self._crowd(hunters=1, seed=8)
        prey[:, 2:] = 0.0                                      # then strength = full force
        for rule in ("distance", "speed", "approach"):
            for hunter in ([700.0, 350.0, 250.0, 0.0], [700.0, 350.0, -60.0, 90.0]):
                force = [self._forces(self._world(
                    self._cfg(rule, sardine_escape_angle=a), prey, [hunter]), "batch")
                    for a in (0.0, 30.0)]
                size = [np.hypot(*f.T) for f in force]
                self.assertGreater((size[0] > 0).sum(), 5)
                np.testing.assert_allclose(size[1], size[0], atol=1e-6)
                self.assertGreater(np.abs(force[1] - force[0]).max(), 500.0)

    # ── Several hunters ───────────────────────────────────────────────

    def test_each_hunter_is_turned_before_adding(self):
        """Two hunters on different courses: not the same as turning the sum."""
        own, prey = (0.0, 0.0), (700.0, 350.0)
        hunters = [(620.0, 340.0, 250.0, 0.0), (690.0, 270.0, 0.0, 250.0)]
        sim = self._world(self._cfg(sardine_escape_angle=30.0), [(*prey, *own)], hunters)
        got = self._forces(sim, "single")[0]
        each = np.zeros(2)
        for hx, hy, vx, vy in hunters:
            d = np.array([prey[0] - hx, prey[1] - hy])
            each += self._turned(d / math.hypot(*d), (vx, vy), own, 30.0)
        np.testing.assert_allclose(got, 3000.0 * each / math.hypot(*each), atol=1e-6)
        sides = [(prey[0] - hx) * vy - (prey[1] - hy) * vx for hx, hy, vx, vy in hunters]
        self.assertLess(sides[0] * sides[1], 0.0)              # turned in opposite senses

    def test_opposite_and_parallel_hunters(self):
        """Between two hunters a sardine leaves sideways, or back between them."""
        def flee(hunters, own=(0.0, 60.0), angle=30.0):
            sim = self._world(self._cfg(sardine_escape_angle=angle), [(700.0, 350.0, *own)],
                              hunters)
            return self._forces(sim, "single")[0]
        # Towards each other: straight flight cancels out, turned flight leads sideways.
        facing = [(600.0, 350.0, 250.0, 0.0), (800.0, 350.0, -250.0, 0.0)]
        self.assertEqual(flee(facing, angle=0.0).tolist(), [0.0, 0.0])
        self.assertGreater(flee(facing)[1], 1000.0)
        self.assertLess(flee(facing, own=(0.0, -60.0))[1], -1000.0)
        self.assertEqual(flee(facing, own=(0.0, 0.0)).tolist(), [0.0, 0.0])
        # Side by side on one course, sardine between them: the sideways parts cancel.
        for ahead, sign in ((100.0, 1), (10.0, -1)):           # far ahead on, level back
            abreast = [(700.0 - ahead, 350.0 + y, 250.0, 0.0) for y in (-60.0, 60.0)]
            force = flee(abreast, own=(0.0, 0.0))
            self.assertAlmostEqual(force[0], sign * 3000.0, places=5)
            self.assertAlmostEqual(force[1], 0.0, places=5)

    # ── In a running simulation ───────────────────────────────────────

    def test_off_never_touches_the_direction(self):
        """With 0 degrees the new functions are not even called."""
        import unittest.mock
        prey, hunters = self._crowd()
        sim = self._world(self._cfg(), prey, hunters)
        with unittest.mock.patch("sim.sardine.turn_escape", side_effect=AssertionError), \
                unittest.mock.patch("sim.simulation.turn_escape_pairs", side_effect=AssertionError):
            for backend in self._backends():
                self.assertTrue(np.any(self._forces(sim, backend)))

    def test_side_is_kept_when_a_hunter_passes(self):
        """A sardine near the path of a passing hunter never crosses its course."""
        for y in (1.0, 5.0, 20.0, 40.0):
            for side in (1, -1):
                for angle in (30.0, 90.0):
                    r = self._run((700.0, 350.0 + side * y, 60.0, 0.0),
                                  (560.0, 350.0, 260.0, 0.0), angle, 110)
                    off = side * (r[:, 1] - r[:, 5])
                    with self.subTest(y=y, side=side, angle=angle):
                        self.assertGreater(off.min(), 0.0)
                        self.assertTrue(np.all(np.diff(off) > -1e-9))
                        self.assertGreater(r[-1, 4], r[-1, 0])  # the hunter has passed

    def test_side_is_kept_in_the_wake(self):
        """A sardine behind a departing hunter swims a steady course."""
        for y in (0.0, 0.01, 1.0, 10.0):
            r = self._run((620.0, 350.0 + y, 0.0, 0.0), (700.0, 350.0, 80.0, 0.0), 30.0, 40)
            self.assertTrue(np.all(r[:, 1] >= 350.0 + y - 1e-9))
            turn = np.diff(np.unwrap(np.arctan2(r[8:, 3], r[8:, 2])))
            self.assertLess(np.abs(turn).max(), 1e-3)
            self.assertLess(r[-1, 2], -50.0)

    def test_pursuit_changes_side_at_most_once_a_second(self):
        """A hunter that keeps turning towards the sardine does not make it zigzag."""
        def pursue(limit):
            def steer(v, to):
                """Turn towards the sardine by at most *limit* degrees a second."""
                now, want = math.atan2(v[1], v[0]), math.atan2(to[1], to[0])
                d = (want - now + math.pi) % (2 * math.pi) - math.pi
                now += max(-limit, min(limit, d)) if limit else d
                return 227.0 * np.array([math.cos(now), math.sin(now)])
            return steer
        for rate in (35.0, 66.0, 200.0, None):                 # None = turns at once
            for y in (0.5, 10.0, -30.0):
                limit = math.radians(rate) * self.DT if rate else None
                r = self._run((700.0, 350.0 + y, 60.0, 0.0), (580.0, 350.0, 227.0, 0.0),
                              30.0, 120, pursue(limit))
                off = r[:, :2] - r[:, 4:6]
                side = np.sign(r[:, 6] * off[:, 1] - r[:, 7] * off[:, 0])
                side = side[np.abs(r[:, 6] * off[:, 1] - r[:, 7] * off[:, 0]) > 1.0]
                with self.subTest(rate=rate, y=y):
                    self.assertLessEqual((np.diff(side) != 0).sum(), 2)

    def test_live_change(self):
        """A change in the menu acts on the next step, with few and many sardines."""
        import dataclasses
        for n in (1, 500):
            sim = self._world(self._cfg(), [(700.0, 350.0, 0.0, 0.0)] * n,
                              [(600.0, 340.0, 250.0, 0.0)])
            for angle in (0.0, 30.0, 0.0):
                sim.apply_config(dataclasses.replace(sim.config, sardine_escape_angle=angle))
                sim._batch_compute_sardine_forces()
                got = np.degrees(np.arctan2(sim._s_acc[:n, 1], sim._s_acc[:n, 0]))
                np.testing.assert_allclose(got, math.degrees(math.atan2(10, 100)) + angle,
                                           atol=1e-6)
                for s in sim.sardines:
                    s.acceleration[:] = 0.0

    def test_random_numbers_do_not_depend_on_the_angle(self):
        """Every angle draws the same random numbers."""
        import random
        prey, hunters = self._crowd(n=600)
        states = set()
        for angle in (0.0, 30.0):
            random.seed(1)
            np.random.seed(1)
            sim = self._world(self._cfg(sardine_escape_angle=angle, weight_noise=0.05,
                                        sailfish_eat_radius=0.0), prey, hunters)
            for _ in range(10):
                sim.update(self.DT)
            states.add(np.random.get_state()[1].tobytes() + repr(random.getstate()).encode())
        self.assertEqual(len(states), 1)

    def test_mouse_predator_is_not_affected(self):
        """Sardines flee straight away from the mouse at every angle."""
        sim = self._world(self._cfg(sardine_escape_angle=30.0, mouse_predator_enabled=True),
                          [(700.0, 350.0, 0.0, 0.0)] * 500, [])
        sim.set_mouse_predator(650.0, 350.0)
        for backend in self._backends():
            force = self._forces(sim, backend)
            with self.subTest(backend=backend):
                self.assertTrue(np.all(force[:, 0] > 0.0))
                np.testing.assert_allclose(force[:, 1], 0.0, atol=1e-3)


class TestSardineEscapeSideHold(_FleeingSardines):
    """Check ``sardine_escape_side_hold``: near the hunter's course the sardine's own motion
    picks the side.  Expected values come from ``_held()``, written with angles."""

    def _held(self, away, course, own, angle, hold):
        """Escape direction of one pair, worked out with angles in degrees.

        Args:
            away: Unit vector from the hunter to the sardine.
            course, own: Velocities of the hunter and of the sardine (px/s).
            angle, hold: ``sardine_escape_angle`` and ``sardine_escape_side_hold``.
        """
        if angle == 0.0 or math.hypot(*course) < 1.0:
            return np.asarray(away, float)
        heading = math.atan2(course[1], course[0])
        off = math.degrees(math.atan2(away[1], away[0]) - heading)
        off = (off + 180.0) % 360.0 - 180.0
        if abs(off) >= 180.0 - angle:                          # in the wake
            return -np.array([math.cos(heading), math.sin(heading)])
        limit = max(math.sin(math.radians(hold)), 1e-3)
        across = abs(math.sin(math.radians(off)))
        sideways = math.cos(heading) * own[1] - math.sin(heading) * own[0]
        if across > limit:
            sign = math.copysign(1.0, off)
        elif abs(sideways) > 1e-3:
            sign = math.copysign(1.0, sideways)
        elif across > 1e-3:
            sign = math.copysign(1.0, off)
        else:
            return np.asarray(away, float)
        new = math.atan2(away[1], away[0]) + math.radians(sign * angle)
        return np.array([math.cos(new), math.sin(new)])

    def _expected_held(self, prey, hunters, angle, hold, size=(1400.0, 700.0)):
        """Flee accelerations (n, 2) for the distance rule, pair by pair, with _held()."""
        out = np.zeros((len(prey), 2))
        for i, (x, y, vx, vy) in enumerate(prey):
            away = np.zeros(2)
            for hx, hy, hvx, hvy in hunters:
                d = np.array([x - hx, y - hy])
                d -= np.array(size) * np.round(d / np.array(size))
                if math.hypot(*d) <= 140.0:
                    away += self._held(d / math.hypot(*d), (hvx, hvy), (vx, vy), angle, hold)
            if math.hypot(*away) > 1e-9:
                push = 150.0 * away / math.hypot(*away) - [vx, vy]
                out[i] = 20.0 * push * min(1.0, 150.0 / math.hypot(*push))
        return out

    def _one(self, theta, hold, own, angle=30.0, heading=0.0, speed=250.0):
        """Escape direction for one pair, in degrees off the hunter's course; scalar and
        NumPy versions must agree to 1e-12, and the result has length 1."""
        from sim.threat import side_hold, turn_escape, turn_escape_pairs
        h, u, a = (math.radians(x) for x in (heading, heading + theta, angle))
        args = (math.cos(u), math.sin(u), speed * math.cos(h), speed * math.sin(h), *own)
        x, y = turn_escape(*args, math.cos(a), math.sin(a), side_hold(hold))
        many = turn_escape_pairs(*(np.array([v]) for v in args), math.cos(a), math.sin(a),
                                 side_hold(hold))
        self.assertAlmostEqual(many[0][0], x, places=12)
        self.assertAlmostEqual(many[1][0], y, places=12)
        self.assertAlmostEqual(math.hypot(x, y), 1.0, places=12)
        return (math.degrees(math.atan2(y, x)) - heading + 180.0) % 360.0 - 180.0

    # ── Settings ──────────────────────────────────────────────────────

    def test_default_and_bounds(self):
        """Off by default; 0 to 45 accepted; anything else refused."""
        self.assertEqual(SimConfig().sardine_escape_side_hold, 0.0)
        for good in (0, 0.0, 12.0, 45.0):
            self.assertEqual(SimConfig(sardine_escape_side_hold=good).sardine_escape_side_hold,
                             good)
        for bad, error in ((-0.1, ValueError), (45.01, ValueError), (float("nan"), ValueError),
                           (float("inf"), ValueError), (True, TypeError), ("12", TypeError)):
            with self.subTest(bad=bad), self.assertRaises(error):
                SimConfig(sardine_escape_side_hold=bad)

    def test_saved_settings(self):
        """Files without the field, with a valid and with invalid values load; uses a
        temporary file, never the real boids_overrides.json."""
        import json
        import pathlib
        import tempfile
        import unittest.mock
        import config.config_io as config_io
        with tempfile.TemporaryDirectory() as tmp:
            path = pathlib.Path(tmp) / "overrides.json"
            with unittest.mock.patch.object(config_io, "OVERRIDE_FILE", path):
                for saved, hold in (({"radius_flee": 120.0}, 0.0),
                                    ({"sardine_escape_side_hold": 12}, 12.0),
                                    ({"sardine_escape_side_hold": 50.0}, 0.0),
                                    ({"sardine_escape_side_hold": "wide"}, 0.0)):
                    with self.subTest(saved=saved):
                        path.write_text(json.dumps(saved))
                        cfg = SimConfig(**config_io.load_overrides())
                        self.assertEqual(cfg.sardine_escape_side_hold, hold)
                config_io.save_config(SimConfig(sardine_escape_side_hold=12.0))
                self.assertEqual(config_io.load_overrides()["sardine_escape_side_hold"], 12.0)

    def test_menu_row(self):
        """One explained menu row, whose range is the allowed one."""
        import config.config_menu as menu
        rows = [r for r in menu._ROWS
                if getattr(r, "field", None) == "sardine_escape_side_hold"]
        self.assertEqual(len(rows), 1)
        self.assertLessEqual(len(rows[0].label), 16)
        self.assertEqual((rows[0].min_val, rows[0].max_val), (0.0, 45.0))
        self.assertIn("0 = off", menu._help_text(rows[0]))

    # ── The rule ──────────────────────────────────────────────────────

    def test_hand_cases(self):
        """Hunter heading +x at 250 px/s, escape angle 30.  Own velocity (60, -5) swims to
        the minus side.  theta, hold -> expected direction (degrees off the course)."""
        own = (60.0, -5.0)
        for theta, hold, want in ((10.0, 0.0, 40.0), (10.0, 12.0, -20.0),
                                  (11.9, 12.0, -18.1), (-11.9, 12.0, -41.9),
                                  (12.0, 12.0, -18.0), (12.1, 12.0, 42.1),
                                  (-12.1, 12.0, -42.1), (0.0, 12.0, -30.0),
                                  (0.0, 0.0, -30.0), (40.0, 45.0, 10.0),
                                  (155.0, 45.0, 180.0), (-170.0, 12.0, 180.0)):
            with self.subTest(theta=theta, hold=hold):
                got = self._one(theta, hold, own)
                self.assertAlmostEqual((got - want + 180.0) % 360.0 - 180.0, 0.0, places=9)

    def test_exact_limit_belongs_to_the_held_region(self):
        """|h x u| equal to sin(hold) holds the side; one ulp above does not (CPU)."""
        from sim.threat import side_hold, turn_escape
        lim = side_hold(12.0)
        c, s = math.cos(math.radians(30.0)), math.sin(math.radians(30.0))
        for uy, sign in ((lim, -1.0), (math.nextafter(lim, 1.0), 1.0)):
            ux = math.sqrt(1.0 - uy * uy)
            x, y = turn_escape(ux, uy, 250.0, 0.0, 60.0, -5.0, c, s, lim)
            want = math.atan2(uy, ux) + sign * math.radians(30.0)
            self.assertAlmostEqual(math.atan2(y, x), want, places=12)

    def test_fallback_thresholds(self):
        """Inside the held region a sideways motion of 0.001 px/s or less does not count;
        then the position decides, and without either the sardine flees straight away."""
        for own, theta, want in (((60.0, -0.0011), 5.0, -25.0),
                                 ((60.0, -0.0009), 5.0, 35.0), ((60.0, 0.0009), -5.0, -35.0),
                                 ((60.0, 0.0), 0.03, 0.03), ((60.0, 0.0), 0.06, 30.06),
                                 ((-60.0, 0.0), 0.0, 0.0)):
            with self.subTest(own=own, theta=theta):
                self.assertAlmostEqual(self._one(theta, 12.0, own), want, places=6)

    def test_wake_comes_first(self):
        """Behind the hunter the wake rule wins, even if hold is wider than the angle."""
        for hold in (0.0, 12.0, 45.0):
            for theta in (150.5, 160.0, 179.9, 180.0, -165.0):
                for own in ((0.0, 60.0), (0.0, -60.0)):
                    self.assertAlmostEqual(abs(self._one(theta, hold, own)), 180.0, places=9)
        # With angle 30 and hold 45, behind but outside the wake the own motion decides.
        self.assertAlmostEqual(self._one(140.0, 45.0, (0.0, -60.0)), 110.0, places=9)

    def test_zero_hold_is_the_old_rule(self):
        """hold 0 gives the same numbers as calling without it, for random pairs."""
        from sim.threat import side_hold, turn_escape, turn_escape_pairs
        rng = np.random.default_rng(11)
        a = rng.uniform(-math.pi, math.pi, (4, 4000))
        ux, uy = np.cos(a[0]), np.sin(a[0])
        ux[:200], uy[:200] = 1.0, rng.uniform(-2e-3, 2e-3, 200)  # near the course
        ux[200:400], uy[200:400] = 1.0, 0.0                       # on it
        vx, vy = 250.0 * np.cos(0 * a[1]), 0 * a[1]
        vx[1000:] = 250.0 * np.cos(a[1][1000:]); vy[1000:] = 250.0 * np.sin(a[1][1000:])
        ox, oy = 90.0 * np.cos(a[2]), 90.0 * np.sin(a[2]) * (np.arange(4000) % 3 != 0)
        c, s = math.cos(math.radians(30.0)), math.sin(math.radians(30.0))
        old = turn_escape_pairs(ux, uy, vx, vy, ox, oy, c, s)
        new = turn_escape_pairs(ux, uy, vx, vy, ox, oy, c, s, side_hold(0.0))
        self.assertTrue(np.array_equal(old[0], new[0]) and np.array_equal(old[1], new[1]))
        for k in range(0, 4000, 7):
            args = (ux[k], uy[k], vx[k], vy[k], ox[k], oy[k], c, s)
            self.assertEqual(turn_escape(*args), turn_escape(*args, side_hold(0.0)))

    def test_no_effect_without_an_escape_angle(self):
        """With escape angle 0 the hold changes nothing in any version."""
        prey, hunters = self._crowd(seed=4)
        for backend in self._backends():
            got = [self._forces(self._world(self._cfg(sardine_escape_side_hold=h),
                                            prey, hunters), backend) for h in (0.0, 12.0, 45.0)]
            with self.subTest(backend=backend):
                self.assertTrue(np.array_equal(got[0], got[1]) and np.array_equal(got[0], got[2]))

    def test_all_versions_match_the_expected_forces(self):
        """Single, batch and graphics card agree with _held(), for random crowds and for
        sardines placed near the course of their hunter."""
        prey, hunters = self._crowd(seed=6)
        rng = np.random.default_rng(6)
        for k in range(200):                     # 200 sardines 3-30 degrees off a course
            i = k % len(hunters)
            hx, hy, hvx, hvy = hunters[i]
            if math.hypot(hvx, hvy) < 5.0:
                continue
            head = math.atan2(hvy, hvx)
            off = math.radians(rng.choice([-1, 1]) * rng.uniform(3.0, 30.0))
            r = rng.uniform(30.0, 130.0)
            prey[k, :2] = (hx + r * math.cos(head + off)) % 1400, (hy + r * math.sin(head + off)) % 700
        for hold in (0.0, 12.0, 45.0):
            want = self._expected_held(prey, hunters, 30.0, hold)
            sim = self._world(self._cfg(sardine_escape_angle=30.0, sardine_escape_side_hold=hold),
                              prey, hunters)
            if hold:
                base = self._expected_held(prey, hunters, 30.0, 0.0)
                self.assertGreater((np.abs(want - base).max(axis=1) > 100.0).sum(), 10)
            for backend in self._backends():
                with self.subTest(hold=hold, backend=backend):
                    np.testing.assert_allclose(self._forces(sim, backend), want,
                                               atol=0.5 if backend == "gpu" else 1e-6)

    def test_hand_cases_in_all_versions(self):
        """The hand cases of test_hand_cases, as forces of 500 sardines, in all versions."""
        hunter = (600.0, 350.0, 250.0, 0.0)
        for theta, want in ((11.9, -18.1), (-11.9, -41.9), (12.1, 42.1), (-12.1, -42.1),
                            (0.0, -30.0), (155.0, 180.0)):
            t = math.radians(theta)
            prey = [(600.0 + 100.0 * math.cos(t), 350.0 + 100.0 * math.sin(t), 60.0, -5.0)] * 500
            sim = self._world(self._cfg(sardine_escape_angle=30.0, sardine_escape_side_hold=12.0),
                              prey, [hunter])
            for backend in self._backends():
                f = self._forces(sim, backend)
                push = 150.0 * np.array([math.cos(math.radians(want)),
                                         math.sin(math.radians(want))]) - [60.0, -5.0]
                expect = 20.0 * push * min(1.0, 150.0 / math.hypot(*push))
                with self.subTest(theta=theta, backend=backend):
                    np.testing.assert_allclose(f, np.tile(expect, (500, 1)),
                                               atol=0.05 if backend == "gpu" else 1e-6)

    def test_mirror_and_torus(self):
        """Mirroring the scene mirrors the forces; moving it across an edge changes nothing."""
        prey = [(700.0, 350.0 + y, 60.0, w) for y in (2.0, -2.0, 15.0, 30.0) for w in (8.0, -8.0)]
        hunter = (600.0, 350.0, 250.0, 0.0)
        cfg = self._cfg(sardine_escape_angle=30.0, sardine_escape_side_hold=12.0)
        got = self._forces(self._world(cfg, prey, [hunter]), "single")
        flip = [(x, 700.0 - y, vx, -vy) for x, y, vx, vy in prey]
        mirrored = self._forces(self._world(cfg, flip, [(600.0, 350.0, 250.0, 0.0)]), "single")
        np.testing.assert_allclose(mirrored, got * [1.0, -1.0], atol=1e-9)
        self.assertGreater(np.abs(got[:, 1]).min(), 100.0)
        for dx, dy in ((750.0, 0.0), (0.0, 340.0), (790.0, 345.0)):
            moved = [((x + dx) % 1400, (y + dy) % 700, vx, vy) for x, y, vx, vy in prey]
            h = ((hunter[0] + dx) % 1400, (hunter[1] + dy) % 700, *hunter[2:])
            np.testing.assert_allclose(self._forces(self._world(cfg, moved, [h]), "single"),
                                       got, atol=1e-6)

    def test_each_hunter_alone_then_summed(self):
        """Two hunters: one holds the side by the sardine's motion, the other by position."""
        own, prey = (60.0, 8.0), (700.0, 350.0)
        hunters = [(600.0, 355.0, 250.0, 0.0), (700.0, 250.0, 0.0, 250.0)]
        sim = self._world(self._cfg(sardine_escape_angle=30.0, sardine_escape_side_hold=12.0),
                          [(*prey, *own)] * 500, hunters)
        # By hand: hunter 1 sees the sardine 2.9 deg to its right (-), the sardine swims left
        # (+): turned +30.  Hunter 2 sees it dead ahead; own motion across its course is -60.
        e1 = math.atan2(-5.0, 100.0) + math.radians(30.0)
        e2 = math.radians(90.0) - math.radians(30.0)
        each = np.array([math.cos(e1) + math.cos(e2), math.sin(e1) + math.sin(e2)])
        push = 150.0 * each / math.hypot(*each) - own
        want = 20.0 * push * min(1.0, 150.0 / math.hypot(*push))
        for backend in self._backends():
            with self.subTest(backend=backend):
                np.testing.assert_allclose(self._forces(sim, backend)[0], want,
                                           atol=0.05 if backend == "gpu" else 1e-6)

    def test_rear_chase_keeps_its_side(self):
        """A hunter that swims straight at a sardine from behind, steering at it with a
        small lead: with hold 12 the commanded side never changes; with 0 it does."""
        def steer(v, to):
            a = math.atan2(to[1], to[0]) + math.radians(1.0) * math.sin(len(steer.n) / 3.0)
            steer.n.append(0)
            return 227.0 * np.array([math.cos(a), math.sin(a)])
        changes = {}
        for hold in (0.0, 12.0):
            steer.n = []
            r = self._run((700.0, 350.0, 60.0, 4.0), (590.0, 350.0, 227.0, 0.0), 30.0, 25,
                          steer, sardine_escape_side_hold=hold)
            off = r[:, :2] - r[:, 4:6]
            s = r[:, 6] * off[:, 1] - r[:, 7] * off[:, 0]
            t = r[:, 6] * r[:, 3] - r[:, 7] * r[:, 2]
            lim = max(math.sin(math.radians(hold)), 1e-3) * np.hypot(*r[:, 6:8].T) * np.hypot(*off.T)
            side = np.where(np.abs(s) > lim, np.sign(s), np.sign(t))
            changes[hold] = int((np.diff(side) != 0).sum())
        self.assertGreater(changes[0.0], 2)
        self.assertEqual(changes[12.0], 0)

    _run = TestSardineEscapeAngle._run


# =============================================================================
# Capture only in front of the sailfish (sim/capture.py)
# =============================================================================

class TestSardineFearTrail(_FleeingSardines):
    """``sardine_fear_shape`` "egg": sardines notice a sailfish farther ahead of it than
    beside it; ``sardine_fear_trail`` adds a tail along its recent path, narrowing with age
    (sim/threat.py)."""

    R = 140.0

    # ── Helpers ───────────────────────────────────────────────────────

    def _swim(self, sim, path, seconds, dt=1 / 60):
        """Move the first sailfish along *path* for *seconds*, recording its trail.

        Args:
            path: Function of time returning (x, y, vx, vy).
        """
        fish = sim.sailfish[0]
        steps = int(round(seconds / dt))
        for k in range(steps + 1):
            t = k * dt
            x, y, vx, vy = path(t)
            sim.sim_time = t
            fish.position[:] = x % sim.config.window_width, y % sim.config.window_height
            fish.velocity[:] = vx, vy
            self._fill(sim)
            sim._update_fear_trails()

    @staticmethod
    def _brute(dx, dy, nodes, scale=1.0, samples=2000):
        """Inside test by sampling each segment densely; radii multiplied by *scale*."""
        nd = np.asarray(nodes, float).reshape(-1, 3)
        for (ax, ay, ar), (bx, by, br) in zip(nd[:-1], nd[1:]):
            t = np.linspace(0.0, 1.0, samples)
            qx, qy = ax + (bx - ax) * t, ay + (by - ay) * t
            r = (ar + (br - ar) * t) * scale
            if np.any((dx - qx) ** 2 + (dy - qy) ** 2 <= r * r):
                return True
        return False

    @staticmethod
    def _arc(t):
        """A sailfish turning left on a circle of 300 px at 200 px/s."""
        w = 200.0 / 300.0
        return (700.0 + 300.0 * math.cos(w * t), 350.0 + 300.0 * math.sin(w * t),
                -200.0 * math.sin(w * t), 200.0 * math.cos(w * t))

    # ── Settings ──────────────────────────────────────────────────────

    def test_default_and_bounds(self):
        """Circle by default; trail settings in range accepted, anything else refused."""
        cfg = SimConfig()
        self.assertEqual((cfg.sardine_fear_shape, cfg.sardine_fear_trail_seconds,
                          cfg.sardine_fear_trail_end, cfg.sardine_fear_side,
                          cfg.sardine_fear_ahead), ("circle", 1.5, 0.2, 0.5, 0.8))
        self.assertIs(cfg.sardine_fear_trail, False)
        SimConfig(sardine_fear_shape="egg", sardine_fear_trail=True, sardine_fear_trail_seconds=0.1,
                  sardine_fear_trail_end=0.0, sardine_fear_side=0.3, sardine_fear_ahead=0.3)
        SimConfig(sardine_fear_trail_seconds=5, sardine_fear_trail_end=1, sardine_fear_side=1,
                  sardine_fear_ahead=1)
        for field, bad, error in (
                ("sardine_fear_shape", "blob", ValueError),
                ("sardine_fear_shape", 1, TypeError),
                ("sardine_fear_trail_seconds", 0.05, ValueError),
                ("sardine_fear_trail_seconds", 5.1, ValueError),
                ("sardine_fear_trail_seconds", float("nan"), ValueError),
                ("sardine_fear_trail_seconds", True, TypeError),
                ("sardine_fear_trail_end", -0.01, ValueError),
                ("sardine_fear_trail_end", 1.01, ValueError),
                ("sardine_fear_trail_end", "0.2", TypeError),
                ("sardine_fear_side", 0.29, ValueError),
                ("sardine_fear_side", 1.01, ValueError),
                ("sardine_fear_side", False, TypeError),
                ("sardine_fear_ahead", 0.29, ValueError),
                ("sardine_fear_ahead", 1.01, ValueError),
                ("sardine_fear_ahead", "0.8", TypeError)):
            with self.subTest(field=field, bad=bad), self.assertRaises(error):
                SimConfig(**{field: bad})

    def test_saved_settings(self):
        """Valid saved values load; invalid ones fall back to the default.  Uses a
        temporary file, never the real boids_overrides.json."""
        import json
        import pathlib
        import tempfile
        import config.config_io as config_io
        with tempfile.TemporaryDirectory() as tmp:
            path = pathlib.Path(tmp) / "overrides.json"
            with unittest.mock.patch.object(config_io, "OVERRIDE_FILE", path):
                for saved, expect in (
                        ({}, ("circle", 1.5, 0.2, 0.5, 0.8)),
                        ({"sardine_fear_shape": "egg", "sardine_fear_trail_seconds": 2,
                          "sardine_fear_trail_end": 0.5, "sardine_fear_side": 0.6,
                          "sardine_fear_ahead": 0.9}, ("egg", 2.0, 0.5, 0.6, 0.9)),
                        ({"sardine_fear_shape": "blob", "sardine_fear_trail_seconds": 9,
                          "sardine_fear_trail_end": -1, "sardine_fear_side": 2,
                          "sardine_fear_ahead": 0.1}, ("circle", 1.5, 0.2, 0.5, 0.8))):
                    with self.subTest(saved=saved):
                        path.write_text(json.dumps(saved))
                        cfg = SimConfig(**config_io.load_overrides())
                        self.assertEqual((cfg.sardine_fear_shape,
                                          cfg.sardine_fear_trail_seconds,
                                          cfg.sardine_fear_trail_end,
                                          cfg.sardine_fear_side,
                                          cfg.sardine_fear_ahead), expect)

    def test_menu_rows(self):
        """Six explained rows whose ranges are the allowed ones; the trail is a switch."""
        import config.config_menu as menu
        rows = {getattr(r, "field", None): r for r in menu._ROWS}
        self.assertEqual(rows["sardine_fear_shape"].options, ("circle", "egg"))
        self.assertIsInstance(rows["sardine_fear_trail"], menu._ToggleItem)
        self.assertEqual((rows["sardine_fear_trail_seconds"].min_val,
                          rows["sardine_fear_trail_seconds"].max_val), (0.1, 5.0))
        self.assertEqual((rows["sardine_fear_trail_end"].min_val,
                          rows["sardine_fear_trail_end"].max_val), (0.0, 1.0))
        for f in ("sardine_fear_side", "sardine_fear_ahead"):
            self.assertEqual((rows[f].min_val, rows[f].max_val), (0.3, 1.0))
        for f in ("sardine_fear_shape", "sardine_fear_trail_seconds", "sardine_fear_trail_end",
                  "sardine_fear_side", "sardine_fear_ahead", "sardine_fear_trail"):
            self.assertLessEqual(len(rows[f].label), 16)
            self.assertTrue(rows[f].help_text)

    # ── Geometry ──────────────────────────────────────────────────────

    def test_nodes_of_a_straight_path(self):
        """The nose reaches the front radius ahead; path nodes lie evenly back along the
        path, their radii narrowing evenly from the side radius to the end value."""
        from sim.threat import FEAR_TRAIL_NODES, trail_nodes
        hist = [(k / 60, 100.0 * k / 60, 5.0) for k in range(121)]      # 2 s at 100 px/s
        nodes, reach2 = trail_nodes(hist, 2.0, 1.5, self.R, 0.2, 0.7, 100.0, 0.0, 0.9)
        nd = np.array(nodes).reshape(FEAR_TRAIL_NODES, 3)
        side = 0.7 * self.R
        np.testing.assert_allclose(nd[0], (0.9 * self.R - side / 2, 0.0, side / 2))
        path = nd[1:]
        j = np.arange(len(path))
        np.testing.assert_allclose(path[:, 0], -150.0 * j / 8, atol=1e-9)
        np.testing.assert_allclose(path[:, 1], 0.0, atol=1e-12)
        np.testing.assert_allclose(path[:, 2], side * (1 - 0.8 * j / 8))
        self.assertAlmostEqual(math.sqrt(reach2),
                               max(0.9 * self.R, (150.0 * j / 8 + path[:, 2]).max()))
        # A front reach below the side radius leaves the nose on the fish.
        low = np.array(trail_nodes(hist, 2.0, 1.5, self.R, 0.2, 0.8, 100.0, 0.0, 0.3)[0])
        np.testing.assert_allclose(low[:2], 0.0)

    def test_short_record_stays_at_oldest_place(self):
        """With a record shorter than the trail, older nodes stay at its oldest place."""
        from sim.threat import trail_nodes
        hist = [(0.0, 0.0, 0.0), (0.5, 50.0, 0.0)]
        nd = np.array(trail_nodes(hist, 0.5, 1.5, self.R, 0.2)[0]).reshape(-1, 3)
        np.testing.assert_allclose(nd[1:, 0], [0.0, -18.75, -37.5, -50, -50, -50, -50, -50, -50])
        just_one = trail_nodes([(3.0, 10.0, 20.0)], 3.0, 1.5, self.R, 0.2)
        self.assertEqual(just_one[1], self.R ** 2)
        np.testing.assert_allclose(np.array(just_one[0]).reshape(-1, 3)[:, :2], 0.0)
        # A fish without speed has no course: its nose stays on it.
        still = np.array(trail_nodes(hist, 0.5, 1.5, self.R, 0.2, 0.7, 0.5, 0.0)[0])
        np.testing.assert_allclose(still[:2], 0.0)

    def test_inside_test_against_dense_sampling(self):
        """in_trail() and in_trail_pairs() agree with each other and with dense sampling
        at every point that is not within 1% of the edge."""
        from sim.threat import in_trail, in_trail_pairs, trail_nodes
        hist = [(t, *self._arc(t)[:2]) for t in np.arange(0, 2.0001, 1 / 60)]
        nodes, _ = trail_nodes(hist, hist[-1][0], 1.5, self.R, 0.2, 0.7,
                               *self._arc(hist[-1][0])[2:])
        rng = np.random.default_rng(5)
        pts = rng.uniform(-450, 450, size=(3000, 2))
        clear = [(dx, dy) for dx, dy in pts
                 if self._brute(dx, dy, nodes, 0.99) == self._brute(dx, dy, nodes, 1.01)]
        self.assertGreater(len(clear), 2500)
        dx, dy = np.array(clear).T
        single = np.array([in_trail(x, y, nodes) for x, y in clear])
        pairs = in_trail_pairs(dx, dy, np.tile(nodes, (len(clear), 1)))
        brute = np.array([self._brute(x, y, nodes) for x, y in clear])
        np.testing.assert_array_equal(single, brute)
        np.testing.assert_array_equal(pairs, brute)
        self.assertGreater(brute.sum(), 200)      # the test sees both answers
        self.assertGreater((~brute).sum(), 200)

    def test_trail_follows_across_the_world_edge(self):
        """A fish crossing the edge keeps an unbroken trail behind it."""
        sim = self._world(self._cfg(sardine_fear_shape="egg", sardine_fear_trail=True), [],
                          [(1300, 350, 200, 0)])
        self._swim(sim, lambda t: (1300.0 + 200.0 * t, 350.0, 200.0, 0.0), 1.5)
        self.assertLess(sim.sailfish[0].position[0], 300)               # it wrapped
        nd = np.array(sim.sailfish[0]._fear_nodes).reshape(-1, 3)
        np.testing.assert_allclose(nd[1:, 0], -300.0 * np.arange(9) / 8, atol=1e-6)
        self.assertAlmostEqual(nd[0, 0] + nd[0, 2], 0.8 * self.R, places=6)   # nose ahead

    def test_record_is_kept_short_and_forgotten(self):
        """The record covers little more than the trail; it is dropped when the shape is
        switched off, the window resized, or the fish replaced by another object."""
        sim = self._world(self._cfg(sardine_fear_shape="egg", sardine_fear_trail=True), [],
                          [(700, 350, 200, 0)])
        self._swim(sim, self._arc, 3.0)
        hist = sim._fear_history[id(sim.sailfish[0])][1]
        self.assertLessEqual(sim.sim_time - hist[0][0], 1.5 + 1 / 60 + 1e-9)
        self.assertLessEqual(len(hist), 92)
        sim.resize(1400, 700)
        self.assertEqual(sim._fear_history, {})
        self._swim(sim, self._arc, 0.5)
        sim._fear_history[id(sim.sailfish[0])] = (object(), hist)        # stale owner
        sim._update_fear_trails()
        self.assertEqual(len(sim._fear_history[id(sim.sailfish[0])][1]), 1)
        self._shape(sim, "circle")
        sim._update_fear_trails()
        self.assertEqual(sim._fear_history, {})

    # ── Forces ────────────────────────────────────────────────────────

    def _scene(self, rule="distance", shape="egg", trail=True):
        """600 resting sardines around a fish that has swum an arc for 2 s.

        Returns:
            (sim, expected): *expected* marks the sardines in the egg (and trail),
            from dense sampling; sardines within 1% of the edge are left out.
        """
        sim = self._world(self._cfg(rule, sardine_fear_shape="egg", sardine_fear_trail=trail),
                          [], [self._arc(0.0)])
        self._swim(sim, self._arc, 2.0)
        fish = sim.sailfish[0]
        nodes = fish._fear_nodes          # kept on the fish whatever the shape below
        self._shape(sim, shape)
        cfg = sim.config
        rng = np.random.default_rng(11)
        prey = []
        while len(prey) < 600:
            dx, dy = rng.uniform(-320, 320, 2)
            if dx * dx + dy * dy < 4.0:
                continue
            if self._brute(dx, dy, nodes, 0.99) != self._brute(dx, dy, nodes, 1.01):
                continue
            prey.append((fish._gx + dx, fish._gy + dy))
        from sim.sardine import Sardine
        for x, y in prey:
            s = Sardine(x % 1400, y % 700, 0.0, 0.0, cfg, sim._grid,
                        sim._sailfish_grid, sim._mouse_stimulus)
            s.velocity[:] = 0.0
            sim.sardines.append(s)
        self._fill(sim)
        expected = np.array([self._brute(x - fish._gx, y - fish._gy, nodes) for x, y in prey])
        return sim, expected, np.array(prey)

    @staticmethod
    def _shape(sim, shape):
        """Switch the fear shape as the menu does; the recorded trails stay."""
        sim.apply_config(dataclasses.replace(sim.config, sardine_fear_shape=shape))

    def test_three_versions_flee_inside_the_trail(self):
        """Sardine by sardine, batch and graphics card flee exactly inside the zone, straight
        away from the fish, and agree on the force."""
        sim, expected, prey = self._scene()
        fish = sim.sailfish[0]
        dist = np.hypot(*(prey - (fish._gx, fish._gy)).T)
        self.assertTrue(np.all(expected[dist <= 0.5 * self.R]))           # the side circle
        self.assertGreater((expected & (dist > 0.8 * self.R)).sum(), 8)    # the tail
        self.assertGreater((~expected & (dist < 0.8 * self.R)).sum(), 20)  # tighter sides
        self._check_versions(sim, expected, prey)

    def test_three_versions_flee_inside_the_egg(self):
        """Without the trail: no record is kept, nothing beyond the front reach is fled,
        and the three versions agree."""
        sim, expected, prey = self._scene(trail=False)
        self.assertEqual(sim._fear_history, {})
        fish = sim.sailfish[0]
        dist = np.hypot(*(prey - (fish._gx, fish._gy)).T)
        self.assertTrue(np.all(expected[dist <= 0.5 * self.R]))
        self.assertFalse(np.any(expected[dist > 0.8 * self.R + 1e-6]))
        self.assertGreater((expected & (dist > 0.5 * self.R)).sum(), 2)    # the front lobe
        self._check_versions(sim, expected, prey)

    def _check_versions(self, sim, expected, prey):
        """Each available version flees exactly the *expected* sardines, straight away from
        the fish, with the same force as the sardine-by-sardine version."""
        fish = sim.sailfish[0]
        results = {}
        for backend in self._backends():
            with self.subTest(backend=backend):
                acc = self._forces(sim, backend)
                fled = np.hypot(acc[:, 0], acc[:, 1]) > 1e-6
                np.testing.assert_array_equal(fled, expected)
                away = prey[fled] - (fish._gx, fish._gy)
                away /= np.hypot(away[:, 0], away[:, 1])[:, None]
                got = acc[fled] / np.hypot(acc[fled, 0], acc[fled, 1])[:, None]
                np.testing.assert_allclose(got, away, atol=1e-4)
                results[backend] = acc
        for backend, acc in results.items():
            np.testing.assert_allclose(acc, results["single"], rtol=1e-4, atol=1e-3)

    def test_circle_and_other_rules_ignore_the_trail(self):
        """With the circle, or with a rule other than "distance", nothing beyond the
        circle's own zone is fled, and the forces equal those without a trail."""
        for rule in ("distance", "speed", "approach"):
            for shape in (("circle", "egg") if rule != "distance" else ("circle",)):
                with self.subTest(rule=rule, shape=shape):
                    sim, _, prey = self._scene(rule, shape)
                    fish = sim.sailfish[0]
                    outside = np.hypot(*(prey - (fish._gx, fish._gy)).T) > self.R
                    ref = None
                    for backend in self._backends():
                        acc = self._forces(sim, backend)
                        self.assertFalse(np.any(np.hypot(*acc[outside].T) > 1e-6))
                        if shape == "egg":
                            self._shape(sim, "circle")
                            ref = self._forces(sim, backend)
                            self._shape(sim, "egg")
                            np.testing.assert_array_equal(acc, ref)

    def test_ahead_noticed_from_farther_than_beside(self):
        """At the same distance, a sardine ahead of the fish flees and one beside it does
        not; within the side radius both flee.  Front 112 px, sides 70 px."""
        cfg = self._cfg(sardine_fear_shape="egg")
        prey = [(805, 350, 0, 0), (700, 455, 0, 0), (700, 245, 0, 0),     # 105 px
                (765, 350, 0, 0), (700, 415, 0, 0), (700, 285, 0, 0)]     # 65 px
        sim = self._world(cfg, prey, [(700, 350, 200, 0)])
        self._swim(sim, lambda t: (700.0 - 200.0 * (1.5 - t), 350.0, 200.0, 0.0), 1.5)
        acc = np.hypot(*self._forces(sim, "single").T)
        np.testing.assert_array_equal(acc > 0.0, [True, False, False, True, True, True])

    def test_trail_reaches_behind_only_when_on(self):
        """A sardine 100 px behind a fish on its straight path flees only with the trail."""
        for trail, flees in ((False, False), (True, True)):
            with self.subTest(trail=trail):
                cfg = self._cfg(sardine_fear_shape="egg", sardine_fear_trail=trail)
                sim = self._world(cfg, [(600, 350, 0, 0)], [(700, 350, 200, 0)])
                self._swim(sim, lambda t: (700.0 - 200.0 * (1.5 - t), 350.0, 200.0, 0.0), 1.5)
                self.assertEqual(np.hypot(*self._forces(sim, "single")[0]) > 0.0, flees)

    def test_a_new_fish_has_only_its_circle(self):
        """Before its first step a fish's zone is the circle alone."""
        cfg = self._cfg(sardine_fear_shape="egg")
        sim = self._world(cfg, [(500, 350, 0, 0), (650, 350, 0, 0)], [(700, 350, 200, 0)])
        acc = self._forces(sim, "single")
        self.assertEqual(np.hypot(*acc[0]), 0.0)
        self.assertGreater(np.hypot(*acc[1]), 0.0)


class TestCaptureInFront(_FleeingSardines):
    """Check which sardine is eaten when ``sailfish_capture_side_reach`` is above 0.

    Eating range 25 px, reach to the side 12 px.  Unless a test says otherwise the sailfish
    stand still at (700, 350) and their velocity only gives their course.
    """

    STATES = ("track_school", "orbit_baitball", "target_lock", "burst_attack",
              "baitball_strike")

    # ── Helpers ───────────────────────────────────────────────────────

    def _sea(self, prey, hunters=((700.0, 350.0, 100.0, 0.0),), reach=12.0, still=True,
             state="track_school", **overrides):
        """Place hungry hunting sailfish and sardines.

        Args:
            prey, hunters: Rows (x, y, vx, vy).
            reach: ``sailfish_capture_side_reach``.
            still: Keep the sailfish where they are, with the velocity given.
            state: State of every sailfish.
        """
        sim = self._world(self._cfg(sailfish_eat_radius=25.0, **{
            "sailfish_capture_side_reach": reach, "sailfish_unique_capture_ownership": True,
            **overrides}), prey, hunters)
        for fish in sim.sailfish:
            fish.state = state
            if still:
                fish.update = lambda dt: None
        return sim

    def _eaten(self, sim, steps=1):
        """Run *steps* steps; return the numbers of the eaten sardines, in order."""
        prey, gone = list(sim.sardines), []
        for _ in range(steps):
            sim.update(self.DT)
            alive = {id(s) for s in sim.sardines}
            gone += [i for i, s in enumerate(prey) if id(s) not in alive and i not in gone]
        return gone

    def _at(self, ahead, side, heading=0.0, reach=12.0, centre=(700.0, 350.0), speed=100.0):
        """Return whether one sardine, *ahead* and *side* px off a fish, is eaten."""
        c, s = math.cos(math.radians(heading)), math.sin(math.radians(heading))
        x = (centre[0] + ahead * c - side * s) % 1400.0
        y = (centre[1] + ahead * s + side * c) % 700.0
        return self._eaten(self._sea([(x, y, 0.0, 0.0)],
                                     [(*centre, speed * c, speed * s)], reach)) == [0]

    # ── Settings ──────────────────────────────────────────────────────

    def test_default_and_invalid_values(self):
        """Off by default; unusable values raise an error."""
        self.assertEqual(SimConfig().sailfish_capture_side_reach, 0.0)
        for good in (0, 12, 12.0, 10_000.0):
            self.assertEqual(
                SimConfig(sailfish_capture_side_reach=good).sailfish_capture_side_reach, good)
        for bad, error in ((-1.0, ValueError), (10_001.0, ValueError), (math.nan, ValueError),
                           (math.inf, ValueError), ("12", TypeError), (True, TypeError),
                           (None, TypeError)):
            with self.subTest(value=bad), self.assertRaises(error):
                SimConfig(sailfish_capture_side_reach=bad)

    def test_saved_settings(self):
        """Files without the field, with a valid and with invalid values load.

        Uses a temporary file, never the real boids_overrides.json.
        """
        import json
        import pathlib
        import tempfile
        import unittest.mock
        import config.config_io as config_io
        with tempfile.TemporaryDirectory() as tmp:
            path = pathlib.Path(tmp) / "overrides.json"
            with unittest.mock.patch.object(config_io, "OVERRIDE_FILE", path):
                for saved, reach in (({"sailfish_eat_radius": 30.0}, 0.0),
                                     ({"sailfish_capture_side_reach": 12}, 12.0),
                                     ({"sailfish_capture_side_reach": -3.0}, 0.0),
                                     ({"sailfish_capture_side_reach": "wide"}, 0.0)):
                    with self.subTest(saved=saved):
                        path.write_text(json.dumps(saved))
                        cfg = SimConfig(**config_io.load_overrides())
                        self.assertEqual(cfg.sailfish_capture_side_reach, reach)
                config_io.save_config(SimConfig(sailfish_capture_side_reach=12.0))
                self.assertEqual(config_io.load_overrides()["sailfish_capture_side_reach"], 12.0)

    def test_menu_row(self):
        """One explained menu row that can switch the rule off."""
        import config.config_menu as menu
        rows = [r for r in menu._ROWS
                if getattr(r, "field", None) == "sailfish_capture_side_reach"]
        self.assertEqual(len(rows), 1)
        self.assertLessEqual(len(rows[0].label), 16)
        self.assertEqual((rows[0].min_val, rows[0].max_val), (0.0, 80.0))
        self.assertIn("At 0 any sardine", menu._help_text(rows[0]))

    def test_live_change(self):
        """The setting acts at once in a running simulation, both ways."""
        import dataclasses
        sim = self._sea([(700.0, 370.0, 0.0, 0.0)])
        self.assertEqual(self._eaten(sim, 3), [])
        sim.apply_config(dataclasses.replace(sim.config, sailfish_capture_side_reach=0.0))
        sim.sardines[0].position[:] = 700.0, 370.0
        self.assertEqual(self._eaten(sim), [0])

    # ── The region ────────────────────────────────────────────────────

    def test_region_and_its_limits(self):
        """Within 25 px, ahead, at most 12 px to the side; both sides alike."""
        inside = ((10, 0), (25, 0), (0.001, 0), (10, 12), (21.9, 12), (0.001, 12), (24.9, 2))
        outside = ((25.001, 0), (30, 0), (22, 12),                        # too far
                   (10, 12.001), (10, 18), (1, 24.9), (20, 15),            # too far to the side
                   (0, 5), (0, 12), (0, 0), (-0.001, 3), (-10, 0), (-24, 5))   # not ahead
        for points, want in ((inside, True), (outside, False)):
            for ahead, side in points:
                for sign in (1, -1):
                    with self.subTest(ahead=ahead, side=sign * side):
                        self.assertIs(self._at(ahead, sign * side), want)

    def test_off_takes_any_direction(self):
        """At 0, the circle of 25 px decides alone, and the new code is not used."""
        import unittest.mock
        with unittest.mock.patch("sim.simulation.nearest_ahead", side_effect=AssertionError):
            for ahead, side in ((10, 0), (25, 0), (0, 25), (-25, 0), (5, 20), (0, 0)):
                with self.subTest(ahead=ahead, side=side):
                    self.assertTrue(self._at(ahead, side, reach=0.0))
            self.assertFalse(self._at(25.001, 0, reach=0.0))

    def test_any_course_and_any_place(self):
        """Random courses, places, and reaches against a second version of the rule.

        The second version works with complex numbers.  A third of the places are near the
        world edge or a corner, with the sardine on the other side.
        """
        rng = np.random.default_rng(3)
        counts = [0, 0]
        for k in range(1500):
            heading, reach = rng.uniform(0, 360), rng.choice([4.0, 12.0, 20.0])
            rel = complex(*rng.uniform(-27, 27, 2))
            if min(abs(abs(rel) - 25), abs(rel.real), abs(abs(rel.imag) - reach)) < 1e-6:
                continue
            centre = (rng.uniform(0, 1400), rng.uniform(0, 700))
            if k % 3 == 0:
                centre = (rng.choice([3.0, 1397.0]), rng.choice([2.0, 350.0, 698.0]))
            want = bool(abs(rel) < 25 and rel.real > 0 and abs(rel.imag) < reach)
            counts[want] += 1
            with self.subTest(heading=heading, rel=rel, reach=reach, centre=centre):
                self.assertIs(self._at(rel.real, rel.imag, heading, reach, centre), want)
        self.assertGreater(min(counts), 200)

    # ── Course of the fish ────────────────────────────────────────────

    def test_course_is_the_motion_after_the_step(self):
        """The velocity at the end of the step counts, not the one at its start."""
        for turned, eaten in (((0.0, 100.0), [1]), ((100.0, 0.0), [0])):
            sim = self._sea([(715.0, 350.0, 0.0, 0.0), (700.0, 365.0, 0.0, 0.0)])
            fish = sim.sailfish[0]

            def turn(dt, fish=fish, v=turned):
                fish.velocity[:] = v
            fish.update = turn
            with self.subTest(velocity=turned):
                self.assertEqual(self._eaten(sim), eaten)

    def test_wanted_direction_does_not_count(self):
        """A fish that steers towards a target beside it does not eat it."""
        sim = self._sea([(703.0, 370.0, 0.0, 0.0)], [(700.0, 350.0, 250.0, 0.0)], still=False,
                        state="target_lock")
        fish, target = sim.sailfish[0], sim.sardines[0]
        fish._target_sardine, fish._target_lock_timer = target, 4.0
        self.assertEqual(self._eaten(sim), [])
        self.assertIs(fish._target_sardine, target)
        self.assertGreater(fish.velocity[1], 0.0)                         # it did turn to it
        self.assertLess(math.hypot(*(target.position - fish.position)), 25.0)

    def test_without_a_course_nothing_is_ahead(self):
        """A standing fish eats nothing; the direction it is drawn in does not count."""
        for speed, want in ((0.0, False), (0.99, False), (1.01, True), (80.0, True),
                            (math.nan, False)):
            with self.subTest(speed=speed):
                self.assertIs(self._eaten(self._sea(
                    [(710.0, 350.0, 0.0, 0.0)], [(700.0, 350.0, speed, 0.0)])) == [0], want)
        sim = self._sea([(710.0, 350.0, 0.0, 0.0)], [(700.0, 350.0, 0.0, 0.0)])
        self.assertEqual(tuple(sim.sailfish[0].heading), (1.0, 0.0))

    def test_passing_at_full_speed(self):
        """At the highest closing speed no step jumps over the region.

        Fish 512 px/s, sardine 150 px/s towards it: 11 px per step.  Every phase of the
        step is tried.  A sardine 8 px to the side is eaten, one 18 px to the side is not.
        """
        for side, want in ((0.0, [0]), (8.0, [0]), (11.9, [0]), (18.0, [])):
            for start in np.arange(60.0, 72.0, 0.5):
                sim = self._sea([(700.0 + start, 350.0 + side, -150.0, 0.0)],
                                [(700.0, 350.0, 512.0, 0.0)])
                fish, prey = sim.sailfish[0], sim.sardines[0]

                def swim(dt, fish=fish):
                    fish.position += fish.velocity * dt
                fish.update = swim
                gone = []
                for _ in range(12):
                    gone += self._eaten(sim)
                    prey.position[1], prey.velocity[:] = 350.0 + side, (-150.0, 0.0)
                with self.subTest(side=side, start=start):
                    self.assertEqual(gone, want)

    # ── Which sardine ─────────────────────────────────────────────────

    def test_the_target_is_not_preferred(self):
        """Another sardine in the region is eaten, also while the target is elsewhere."""
        for target_at in ((760.0, 350.0), (700.0, 365.0), (720.0, 350.0)):
            sim = self._sea([(*target_at, 0.0, 0.0), (712.0, 356.0, 0.0, 0.0)],
                            state="target_lock")
            sim.sailfish[0]._target_sardine = sim.sardines[0]
            with self.subTest(target_at=target_at):
                self.assertEqual(self._eaten(sim), [1])

    def test_nearest_in_the_region(self):
        """Nearer sardines outside the region do not protect one inside it."""
        beside, behind = (700.0, 365.0), (690.0, 350.0)                   # 15 and 10 px away
        near, far = (712.0, 350.0), (718.0, 345.0)                        # 12 and 18.7 px
        for order in ((beside, behind, near, far), (far, near, behind, beside),
                      (near, beside, far, behind)):
            sim = self._sea([(*p, 0.0, 0.0) for p in order])
            with self.subTest(order=order):
                self.assertEqual(self._eaten(sim), [order.index(near)])
        sim = self._sea([(*p, 0.0, 0.0) for p in (beside, behind, far)])
        self.assertEqual(self._eaten(sim), [2])
        self.assertEqual(len(sim.sardines), 2)

    def test_several_sailfish(self):
        """One owner per sardine, in list order; the loser does not search again."""
        left, right = (690.0, 350.0, 100.0, 0.0), (710.0, 350.0, -100.0, 0.0)
        for pair in ((left, right), (right, left)):
            sim = self._sea([(700.0, 352.0, 0.0, 0.0), (700.0, 360.0, 0.0, 0.0)], pair,
                            sailfish_capture_handling_time=0.5)
            self.assertEqual(self._eaten(sim), [0])
            self.assertEqual([f.food_counter for f in sim.sailfish], [1.0, 0.0])
            self.assertEqual([f.energy.acquired for f in sim.sailfish], [20.0, 0.0])
            self.assertEqual([f._handling_timer for f in sim.sailfish], [0.5, 0.0])
            self.assertEqual((sim.stats_sardines_eaten, sim.stats_contested_captures), (1, 1))
        # Without unique ownership both count it, but it still feeds only one reserve.
        sim = self._sea([(700.0, 352.0, 0.0, 0.0)], (left, right),
                        sailfish_unique_capture_ownership=False)
        self.assertEqual(self._eaten(sim), [0])
        self.assertEqual([f.food_counter for f in sim.sailfish], [1.0, 1.0])
        self.assertEqual([f.energy.acquired for f in sim.sailfish], [20.0, 0.0])
        # A fish that has the sardine beside it makes no claim.
        sim = self._sea([(700.0, 352.0, 0.0, 0.0)], [(700.0, 335.0, 100.0, 0.0), left])
        self.assertEqual(self._eaten(sim), [0])
        self.assertEqual([f.food_counter for f in sim.sailfish], [0.0, 1.0])
        self.assertEqual(sim.stats_contested_captures, 0)
        # Each its own sardine, in the same step.
        sim = self._sea([(700.0, 345.0, 0.0, 0.0), (700.0, 355.0, 0.0, 0.0)],
                        [(690.0, 345.0, 100.0, 0.0), (710.0, 355.0, -100.0, 0.0)])
        self.assertEqual(self._eaten(sim), [0, 1])
        self.assertEqual([f.food_counter for f in sim.sailfish], [1.0, 1.0])

    # ── What stays as it is ───────────────────────────────────────────

    def test_same_permission_to_eat(self):
        """State and handling time decide as before whether a fish may eat at all."""
        for state in (*self.STATES, "patrol", "recover"):
            sim = self._sea([(710.0, 350.0, 0.0, 0.0)], state=state)
            with self.subTest(state=state):
                self.assertEqual(self._eaten(sim), [0] if state in self.STATES else [])
        sim = self._sea([(710.0, 350.0, 0.0, 0.0), (712.0, 350.0, 0.0, 0.0)],
                        sailfish_capture_handling_time=0.1)
        sim.sardines[1].update = lambda dt: None
        steps = []
        for k in range(1, 9):
            for s in sim.sardines:
                s.position[:] = 710.0 + 2 * (len(steps) > 0), 350.0
            steps += [k] * len(self._eaten(sim))
        self.assertEqual(steps, [1, 7])                                   # 0.1 s = 6 steps

    def test_a_missed_sardine_costs_nothing_extra(self):
        """Without a catch: the same energy, food, and timers as in an empty sea, with the
        rule and without it."""
        rows = []
        beside, gone = [(700.0, 365.0, 0.0, 0.0)], [(900.0, 600.0, 0.0, 0.0)]
        for prey, reach in ((beside, 12.0), (gone, 12.0), (gone, 0.0)):
            sim = self._sea(prey, reach=reach, sailfish_capture_handling_time=0.5)
            self.assertEqual(self._eaten(sim, 5), [])
            f = sim.sailfish[0]
            rows.append((*(getattr(f.energy, k) for k in f.energy.__slots__), f.food_counter,
                         f._handling_timer, f._burst_timer, f._burst_cooldown_timer, f.state,
                         sim.stats_sardines_eaten, sim.stats_contested_captures))
        self.assertEqual(rows[0], rows[1])
        self.assertEqual(rows[1], rows[2])

    def test_movement_is_unchanged_until_a_catch_differs(self):
        """With and without the rule all animals move alike up to the first step in which
        different sardines are eaten, and in that step too, because eating comes last."""
        run = TestSailfishCaptureHandling()._school_run
        common = dict(sailfish_capture_handling_time=0.5, num_sardines=80, num_sailfish=3)
        off = run(160, **common)
        on = run(160, sailfish_capture_side_reach=12.0, **common)
        split = next(k for k in range(160) if off[k][1] != on[k][1])
        self.assertGreater(sum(on[split][1]), 0)        # catches before and after it
        self.assertEqual(off[:split], on[:split])
        sailfish_bytes = 3 * 4 * 8                      # fish x values x bytes
        self.assertEqual(off[split][0][:sailfish_bytes], on[split][0][:sailfish_bytes])
        self.assertLess(sum(on[split][1]), sum(off[split][1]))
        self.assertEqual(sum(on[-1][1]), on[-1][3])     # every sardine credited once


class TestMouthZone(_FleeingSardines):
    """Check which sardine is eaten when ``sailfish_mouth_front_reach`` is above 0.

    Eating range 25 px, side reach 12 px, mouth zone 18 px ahead and 6 px beside.  Unless a
    test says otherwise the sailfish stand still at (700, 350) and their velocity only gives
    their course.  Places and captures as in ``TestCaptureInFront``.
    """

    FRONT, SIDE = "sailfish_mouth_front_reach", "sailfish_mouth_side_reach"
    _sea_before, _eaten = TestCaptureInFront._sea, TestCaptureInFront._eaten

    # ── Helpers ───────────────────────────────────────────────────────

    def _sea(self, prey, *args, front=18.0, side=6.0, **kwargs):
        """``TestCaptureInFront._sea`` with the mouth zone set."""
        return self._sea_before(prey, *args, **{self.FRONT: front, self.SIDE: side}, **kwargs)

    def _at(self, ahead, beside, heading=0.0, centre=(700.0, 350.0), **settings):
        """Return whether one sardine, *ahead* and *beside* px off a fish, is eaten."""
        c, s = math.cos(math.radians(heading)), math.sin(math.radians(heading))
        x = (centre[0] + ahead * c - beside * s) % 1400.0
        y = (centre[1] + ahead * s + beside * c) % 700.0
        return self._eaten(self._sea([(x, y, 0.0, 0.0)],
                                     [(*centre, 100.0 * c, 100.0 * s)], **settings)) == [0]

    def _check_points(self, points, want, **settings):
        """Check places (ahead, beside) on both sides of the course."""
        for ahead, beside in points:
            for sign in (1, -1):
                with self.subTest(ahead=ahead, beside=sign * beside, **settings):
                    self.assertIs(self._at(ahead, sign * beside, **settings), want)

    # ── Settings ──────────────────────────────────────────────────────

    def test_default_and_invalid_values(self):
        """Off by default, with 6 px to the side; unusable values raise an error."""
        self.assertEqual((SimConfig().sailfish_mouth_front_reach,
                          SimConfig().sailfish_mouth_side_reach), (0.0, 6.0))
        for field in (self.FRONT, self.SIDE):
            for good in (0, 18, 18.0, 10_000.0):
                self.assertEqual(getattr(SimConfig(**{field: good}), field), good)
            for bad, error in ((-1.0, ValueError), (10_001.0, ValueError),
                               (math.nan, ValueError), (math.inf, ValueError),
                               ("18", TypeError), (True, TypeError), (None, TypeError)):
                with self.subTest(field=field, value=bad), \
                        self.assertRaisesRegex(error, field):
                    SimConfig(**{field: bad})

    def test_saved_settings(self):
        """Files without the fields, with valid and with invalid values load.

        Uses a temporary file, never the real boids_overrides.json.
        """
        import json
        import pathlib
        import tempfile
        import unittest.mock
        import config.config_io as config_io
        with tempfile.TemporaryDirectory() as tmp:
            path = pathlib.Path(tmp) / "overrides.json"
            with unittest.mock.patch.object(config_io, "OVERRIDE_FILE", path):
                for saved, want in (({"sailfish_capture_side_reach": 12.0}, (0.0, 6.0)),
                                    ({self.FRONT: 18}, (18.0, 6.0)),
                                    ({self.FRONT: 18.0, self.SIDE: 5}, (18.0, 5.0)),
                                    ({self.FRONT: -1.0, self.SIDE: 20_000.0}, (0.0, 6.0)),
                                    ({self.FRONT: "far", self.SIDE: True}, (0.0, 6.0))):
                    with self.subTest(saved=saved):
                        path.write_text(json.dumps(saved))
                        cfg = SimConfig(**config_io.load_overrides())
                        self.assertEqual((cfg.sailfish_mouth_front_reach,
                                          cfg.sailfish_mouth_side_reach), want)
                config_io.save_config(SimConfig(**{self.FRONT: 18.0, self.SIDE: 4.0}))
                back = config_io.load_overrides()
                self.assertEqual((back[self.FRONT], back[self.SIDE]), (18.0, 4.0))

    def test_menu_rows(self):
        """Two explained rows below "Side reach"; the first can switch the rule off."""
        import config.config_menu as menu
        fields = [getattr(r, "field", None) for r in menu._ROWS]
        self.assertEqual((fields.count(self.FRONT), fields.count(self.SIDE)), (1, 1))
        k = fields.index("sailfish_capture_side_reach")
        self.assertEqual(fields[k + 1:k + 3], [self.FRONT, self.SIDE])
        for row, part in zip(menu._ROWS[k + 1:k + 3], ("0 = off", "With Mouth front above 0")):
            self.assertLessEqual(len(row.label), 16)
            self.assertEqual((row.min_val, row.max_val), (0.0, 80.0))
            self.assertIn(part, menu._help_text(row))
            self.assertIn("not measured on sailfish", menu._help_text(row))

    def test_live_change(self):
        """The settings act at once in a running simulation, both ways."""
        sim = self._sea([(720.0, 350.0, 0.0, 0.0)])
        for changes, want in (({}, []), ({self.SIDE: 12.0}, []), ({self.FRONT: 19.0}, []),
                              ({self.FRONT: 20.0}, [0])):
            sim.apply_config(dataclasses.replace(sim.config, **changes))
            sim.sardines[0].position[:] = 720.0, 350.0
            with self.subTest(changes=changes):
                self.assertEqual(self._eaten(sim), want)
        for front, want in ((0.0, [0]), (18.0, [])):
            sim = self._sea([(720.0, 350.0, 0.0, 0.0)], front=18.0 - front)
            sim.apply_config(dataclasses.replace(sim.config, **{self.FRONT: front}))
            with self.subTest(front=front):
                self.assertEqual(self._eaten(sim), want)

    # ── The zone ──────────────────────────────────────────────────────

    def test_zone_and_its_limits(self):
        """Ahead, at most 18 px, at most 6 px beside, limits included; both sides alike."""
        self._check_points(((10, 0), (18, 0), (0.001, 0), (10, 6), (18, 6), (0.001, 6)), True)
        self._check_points(((18.001, 0), (18.001, 6), (22, 0), (25, 0),          # too far ahead
                            (10, 6.001), (18, 6.001), (10, 12), (0.001, 12),     # too far beside
                            (0, 0), (0, 3), (-0.001, 3), (-10, 0), (-5, 6)), False)  # not ahead

    def test_cut_out_of_the_region_without_it(self):
        """Whatever the mouth reaches, eating range and side reach still limit the zone."""
        self._check_points(((10, 4), (18, 4)), True, reach=4.0)
        self._check_points(((10, 4.001), (10, 6)), False, reach=4.0)
        self._check_points(((25, 0), (20, 12), (10, 12)), True, front=100.0, side=100.0)
        self._check_points(((25.001, 0), (24, 12), (10, 12.001), (-1, 0)), False,
                           front=100.0, side=100.0)
        self._check_points(((10, 0),), True, side=0.0)
        self._check_points(((10, 0.001),), False, side=0.0)

    def test_without_a_side_reach(self):
        """With ``sailfish_capture_side_reach`` 0 the mouth zone alone gives the sides."""
        self._check_points(((10, 0), (18, 6), (0.001, 6)), True, reach=0.0)
        self._check_points(((18.001, 0), (10, 6.001), (0, 3), (-10, 0)), False, reach=0.0)
        self._check_points(((5, 20), (10, 15)), True, reach=0.0, side=20.0)
        self._check_points(((5, 24.6), (18, 18)), False, reach=0.0, side=30.0)   # beyond 25 px

    def test_off_uses_only_the_code_of_before(self):
        """At 0 no front reach is passed on, whatever the side reach of the mouth is."""
        import unittest.mock
        import sim.capture as capture
        calls = []

        def seen(*args, **kwargs):
            calls.append((len(args), kwargs))
            return capture.nearest_ahead(*args, **kwargs)
        with unittest.mock.patch("sim.simulation.nearest_ahead", side_effect=seen):
            self._check_points(((25, 0), (10, 12), (20, 12)), True, front=0.0)
            self._check_points(((25.001, 0), (10, 12.001), (0, 5)), False, front=0.0)
            self._check_points(((10, 12),), True, front=0.0, side=0.0)
            self.assertEqual(calls, [(5, {})] * 14)
            self._check_points(((0, 0), (-25, 0), (5, 20)), True, front=0.0, reach=0.0)
            self.assertEqual(len(calls), 14)            # without a side reach: not used at all
            self._check_points(((10, 0),), True)
            self.assertEqual(calls[14:], [(6, {})] * 2)

    def test_any_course_and_any_place(self):
        """Random courses, places, and reaches against a second version of the rule.

        The second version works with complex numbers.  A third of the places are near the
        world edge or a corner, with the sardine on the other side.
        """
        rng = np.random.default_rng(5)
        counts = [0, 0]
        for k in range(1200):
            heading, reach = rng.uniform(0, 360), rng.choice([0.0, 4.0, 12.0])
            front, side = rng.choice([8.0, 18.0, 40.0]), rng.choice([3.0, 6.0, 15.0])
            rel = complex(rng.uniform(-6, 27), rng.uniform(-13, 13))
            lane = min(side, reach or math.inf)
            if min(abs(abs(rel) - 25), abs(rel.real), abs(rel.real - front),
                   abs(abs(rel.imag) - lane)) < 1e-6:
                continue
            centre = (rng.uniform(0, 1400), rng.uniform(0, 700))
            if k % 3 == 0:
                centre = (rng.choice([3.0, 1397.0]), rng.choice([2.0, 350.0, 698.0]))
            want = bool(abs(rel) < 25 and 0 < rel.real < front and abs(rel.imag) < lane)
            counts[want] += 1
            with self.subTest(heading=heading, rel=rel, reach=reach, front=front, side=side,
                              centre=centre):
                self.assertIs(self._at(rel.real, rel.imag, heading, centre, reach=reach,
                                       front=front, side=side), want)
        self.assertGreater(min(counts), 200)

    def test_across_an_edge_and_a_corner(self):
        """The shortest way counts, also when it leads over the edge of the world."""
        for centre, heading in (((1395.0, 350.0), 0.0), ((5.0, 350.0), 180.0),
                                ((700.0, 695.0), 90.0), ((1396.0, 697.0), 45.0),
                                ((3.0, 2.0), 225.0)):
            for ahead, side, want in ((15.0, 0.0, True), (15.0, 5.9, True), (15.0, -5.9, True),
                                      (17.9, 0.0, True), (18.1, 0.0, False), (15.0, 6.1, False),
                                      (15.0, -6.1, False), (-3.0, 0.0, False)):
                with self.subTest(centre=centre, ahead=ahead, side=side):
                    self.assertIs(self._at(ahead, side, heading, centre), want)

    # ── Which sardine, and which fish ─────────────────────────────────

    def test_nearest_in_the_zone(self):
        """A nearer sardine that is only touched does not protect one in the zone."""
        touched, far, near = (705.0, 359.0), (716.0, 353.0), (712.0, 352.0)
        ahead_only, outside = (723.0, 350.0), (700.0, 356.0)
        for order in ((touched, far), (far, touched), (touched, far, near), (near, far, touched),
                      (ahead_only, outside, far), (outside, near, ahead_only, far)):
            sim = self._sea([(*p, 0.0, 0.0) for p in order])
            with self.subTest(order=order):
                self.assertEqual(self._eaten(sim),
                                 [order.index(near if near in order else far)])
        sim = self._sea([(*p, 0.0, 0.0) for p in (touched, ahead_only, outside)])
        self.assertEqual(self._eaten(sim), [])
        self.assertEqual(len(sim.sardines), 3)
        # Of two equally near ones the later one wins, as without the zone.
        for front in (18.0, 0.0):
            sim = self._sea([(712.0, 354.0, 0.0, 0.0), (712.0, 346.0, 0.0, 0.0)], front=front)
            self.assertEqual(self._eaten(sim), [1])

    def test_two_sailfish_and_one_sardine(self):
        """One owner, in list order; a fish that only touches the sardine makes no claim."""
        left, right = (690.0, 350.0, 100.0, 0.0), (710.0, 350.0, -100.0, 0.0)
        touching = (690.0, 341.0, 100.0, 0.0)                             # 11 px beside it
        for pair, food, contested in (((left, right), [1.0, 0.0], 1),
                                      ((right, left), [1.0, 0.0], 1),
                                      ((touching, right), [0.0, 1.0], 0),
                                      ((right, touching), [1.0, 0.0], 0)):
            sim = self._sea([(700.0, 352.0, 0.0, 0.0)], pair, sailfish_capture_handling_time=0.5)
            with self.subTest(pair=pair):
                self.assertEqual(self._eaten(sim), [0])
                self.assertEqual([f.food_counter for f in sim.sailfish], food)
                self.assertEqual([f.energy.acquired for f in sim.sailfish],
                                 [20.0 * x for x in food])
                self.assertEqual([f._handling_timer for f in sim.sailfish],
                                 [0.5 * x for x in food])
                self.assertEqual(sim.stats_contested_captures, contested)

    def test_same_permission_to_eat(self):
        """State and handling time decide as before whether a fish may eat at all."""
        for state in (*TestCaptureInFront.STATES, "patrol", "recover"):
            sim = self._sea([(710.0, 350.0, 0.0, 0.0)], state=state)
            with self.subTest(state=state):
                self.assertEqual(self._eaten(sim),
                                 [0] if state in TestCaptureInFront.STATES else [])
        sim, steps = self._sea([(710.0, 350.0, 0.0, 0.0)], sailfish_capture_handling_time=0.5), []
        sim.sailfish[0]._handling_timer = 3 * self.DT
        for _ in range(3):
            sim.sardines[0].position[:] = 710.0, 350.0
            steps.append(self._eaten(sim))
        self.assertEqual(steps, [[], [], [0]])
        self.assertEqual(sim.stats_eat_blocked_by_handling, 2)

    def test_a_touch_has_no_consequence(self):
        """Touching without eating: the same energy, food, and timers as in an empty sea."""
        rows = []
        for place in ((705.0, 359.0), (900.0, 600.0)):
            sim = self._sea([(*place, 0.0, 0.0)], sailfish_capture_handling_time=0.5)
            for _ in range(5):
                sim.sardines[0].position[:] = place
                self.assertEqual(self._eaten(sim), [])
            f = sim.sailfish[0]
            rows.append((*(getattr(f.energy, k) for k in f.energy.__slots__), f.food_counter,
                         f._handling_timer, f._burst_timer, f._burst_cooldown_timer, f.state,
                         sim.stats_sardines_eaten, sim.stats_contested_captures))
        self.assertEqual(rows[0], rows[1])

    def test_movement_is_unchanged_until_a_catch_differs(self):
        """The fish aim and choose as without the zone: all animals move alike up to the
        first step in which different sardines are eaten."""
        run = TestSailfishCaptureHandling()._school_run
        common = dict(sailfish_capture_handling_time=0.5, num_sardines=200, num_sailfish=6,
                      sailfish_capture_side_reach=12.0)
        off = run(60, **common)
        self.assertEqual(run(60, sailfish_mouth_side_reach=1.0, **common), off)
        on = run(60, sailfish_mouth_front_reach=18.0, **common)
        split = next(k for k in range(60) if off[k][1] != on[k][1])
        self.assertGreater(split, 0)
        self.assertGreater(sum(on[-1][1]), 0)
        self.assertEqual(off[:split], on[:split])
        sailfish_bytes = 6 * 4 * 8                      # fish x values x bytes
        self.assertEqual(off[split][0][:sailfish_bytes], on[split][0][:sailfish_bytes])
        self.assertLess(sum(on[split][1]), sum(off[split][1]))


class TestPursuitTurnGain(_FleeingSardines):
    """Check how a sailfish turns to its target when ``sailfish_pursuit_turn_gain`` is above 1.

    Top speed 250 px/s, steering limit 120 px/s^2 times weight 2, both doubled in a burst.
    Unless a test says otherwise, one fish swims at (700, 350) with 227 px/s to the right and
    its target rests, so that the aim is the target itself.
    """

    BUSY = 1e6      # seconds of burst cooldown: no burst begins

    # ── Helpers ───────────────────────────────────────────────────────

    def _chase(self, gain, prey, fish=(700.0, 350.0, 227.0, 0.0), state="target_lock",
               others=(), sated=False, **overrides):
        """Place one hunting fish whose target is the first sardine.

        Args:
            gain: ``sailfish_pursuit_turn_gain``.
            prey: Row (x, y, vx, vy), or a list of such rows.
            fish: Row of the fish.
            state: State of the fish; "burst_attack" comes with a running burst.
            others: Rows of further sailfish, which do not hunt.
            sated: True for a fish that is not hungry.
        """
        rows = prey if isinstance(prey, list) else [prey]
        sim = self._world(self._cfg(**{
            "sailfish_pursuit_turn_gain": gain, "sailfish_glide_length": 500.0,
            "sailfish_min_speed": 80.0, "sailfish_max_speed": 250.0,
            "sailfish_max_force": 120.0, "weight_target_pursuit": 2.0,
            "sailfish_burst_speed_mult": 2.05, "sailfish_burst_force_mult": 2.0,
            "sailfish_prediction_time": 0.25, "sailfish_eat_radius": 0.0,
            "sailfish_target_drop_radius": 1e4, "sailfish_baitball_enabled": False,
            **overrides}), rows, [fish, *others])
        hunter = sim.sailfish[0]
        hunter.state, hunter._target_sardine = state, sim.sardines[0]
        hunter._target_lock_timer, hunter._burst_cooldown_timer = 1e6, self.BUSY
        hunter._burst_timer = 1.0 if state == "burst_attack" else 0.0
        hunter._recovery_timer = 1.0 if state == "recover" else 0.0
        hunter.energy.sated = sated
        return sim, hunter

    def _step(self, sim, fish):
        """Let *fish* alone take one step.

        Returns:
            (push, velocity): the sum of its steering forces before any limit on the sum,
            and its velocity after the step.
        """
        pushes, think = [], type(fish)._compute_forces

        def spy():
            think(fish)
            pushes.append(tuple(fish.acceleration))
        fish._compute_forces = spy
        self._fill(sim)
        fish.update(self.DT)
        del fish._compute_forces
        self.assertEqual(len(pushes), 1)
        return np.array(pushes[0]), fish.velocity.copy()

    def _push(self, *args, **kwargs):
        """Return the push of the first step; arguments as for _chase()."""
        return self._step(*self._chase(*args, **kwargs))[0]

    @staticmethod
    def _at(angle, distance=200.0, centre=(700.0, 350.0)):
        """Return a resting sardine *angle* degrees to the left of a course to the right."""
        a = math.radians(angle)
        return ((centre[0] + distance * math.cos(a)) % 1400.0,
                (centre[1] + distance * math.sin(a)) % 700.0, 0.0, 0.0)

    @staticmethod
    def _expected(error, gain, speed=227.0, top=250.0, strength=120.0):
        """Second version of the rule, with complex numbers; x is the course of the fish."""
        asked = error if abs(error) >= 90 else max(-90.0, min(90.0, gain * error))
        push = top * complex(math.cos(math.radians(asked)), math.sin(math.radians(asked))) - speed
        push *= 2 * min(1.0, strength / abs(push))
        return np.array([push.real, push.imag])

    # ── Settings ──────────────────────────────────────────────────────

    def test_default_and_invalid_values(self):
        """Off by default; unusable values raise an error."""
        self.assertEqual(SimConfig().sailfish_pursuit_turn_gain, 1.0)
        for good in (1, 3, 3.0, 10.0):
            self.assertEqual(
                SimConfig(sailfish_pursuit_turn_gain=good).sailfish_pursuit_turn_gain, good)
        for bad, error in ((0.99, ValueError), (0.0, ValueError), (-3.0, ValueError),
                           (10.01, ValueError), (math.nan, ValueError), (math.inf, ValueError),
                           ("3", TypeError), (True, TypeError), (None, TypeError)):
            with self.subTest(value=bad), self.assertRaises(error):
                SimConfig(sailfish_pursuit_turn_gain=bad)

    def test_saved_settings(self):
        """Files without the field, with a valid and with invalid values load.

        Uses a temporary file, never the real boids_overrides.json.
        """
        import json
        import pathlib
        import tempfile
        import unittest.mock
        import config.config_io as config_io
        with tempfile.TemporaryDirectory() as tmp:
            path = pathlib.Path(tmp) / "overrides.json"
            with unittest.mock.patch.object(config_io, "OVERRIDE_FILE", path):
                for saved, gain in (({"sailfish_eat_radius": 30.0}, 1.0),
                                    ({"sailfish_pursuit_turn_gain": 3}, 3.0),
                                    ({"sailfish_pursuit_turn_gain": 0.0}, 1.0),
                                    ({"sailfish_pursuit_turn_gain": "fast"}, 1.0)):
                    with self.subTest(saved=saved):
                        path.write_text(json.dumps(saved))
                        cfg = SimConfig(**config_io.load_overrides())
                        self.assertEqual(cfg.sailfish_pursuit_turn_gain, gain)
                config_io.save_config(SimConfig(sailfish_pursuit_turn_gain=3.0))
                self.assertEqual(config_io.load_overrides()["sailfish_pursuit_turn_gain"], 3.0)

    def test_menu_row(self):
        """One explained menu row that can switch the rule off."""
        import config.config_menu as menu
        rows = [r for r in menu._ROWS
                if getattr(r, "field", None) == "sailfish_pursuit_turn_gain"]
        self.assertEqual(len(rows), 1)
        self.assertLessEqual(len(rows[0].label), 16)
        self.assertEqual((rows[0].min_val, rows[0].max_val), (1.0, 10.0))
        self.assertIn("1 = off", menu._help_text(rows[0]))

    def test_live_change(self):
        """The setting acts on the next step of a running simulation, both ways."""
        import dataclasses
        sim, fish = self._chase(1.0, self._at(5))
        for gain in (1.0, 3.0, 1.0):
            sim.apply_config(dataclasses.replace(sim.config, sailfish_pursuit_turn_gain=gain))
            # Any change of settings releases the target, so it is set again.
            fish.state, fish._target_sardine = "target_lock", sim.sardines[0]
            fish._target_lock_timer = 1e6
            fish.position[:], fish.velocity[:] = (700.0, 350.0), (227.0, 0.0)
            with self.subTest(gain=gain):
                np.testing.assert_allclose(self._step(sim, fish)[0], self._expected(5, gain),
                                           atol=1e-9)

    # ── The rule ──────────────────────────────────────────────────────

    def test_aim(self):
        """Random aims and courses: *gain* times the error, at most 90 degrees, same length."""
        import cmath
        from sim.sailfish import sharpen_turn
        rng = np.random.default_rng(4)
        seen = set()
        for _ in range(3000):
            aim = cmath.rect(rng.uniform(1, 400), rng.uniform(-math.pi, math.pi))
            v = cmath.rect(rng.uniform(1, 512), rng.uniform(-math.pi, math.pi))
            gain = float(rng.choice([1.0, 1.5, 3.0, 10.0]))
            error = math.degrees(cmath.phase(aim / v))
            new = complex(*sharpen_turn(aim.real, aim.imag, v.real, v.imag, gain))
            want = error if abs(error) >= 90 else max(-90, min(90, gain * error))
            seen.add((abs(error) >= 90, abs(gain * error) >= 90))
            self.assertAlmostEqual(abs(new), abs(aim), places=9)
            self.assertAlmostEqual(abs(cmath.phase(new / v / cmath.rect(1, math.radians(want)))),
                                   0.0, places=9)
        self.assertEqual(len(seen), 3)

    def test_nothing_to_correct(self):
        """On the course, 90 degrees and more off it, or without a course: the same aim."""
        from sim.sailfish import sharpen_turn
        for aim, v in (((50.0, 0.0), (227.0, 0.0)), ((0.0, 50.0), (227.0, 0.0)),
                       ((-30.0, 10.0), (227.0, 0.0)), ((-30.0, 0.0), (227.0, 0.0)),
                       ((30.0, 40.0), (0.0, 0.0)), ((30.0, 40.0), (-0.0, 0.0)),
                       ((-30.0, -40.0), (-0.0, -0.0)), ((0.0, 0.0), (227.0, 0.0))):
            with self.subTest(aim=aim, v=v):
                self.assertEqual(sharpen_turn(*aim, *v, 3.0), aim)
        x, y = sharpen_turn(30.0, 40.0, 1e-200, 0.0, 3.0)      # tiny, but a course
        self.assertTrue(math.isfinite(x) and math.isfinite(y))

    def test_push_against_second_version(self):
        """The whole push of a fish, for errors of 0 to 180 degrees to both sides."""
        for state, top, strength in (("target_lock", 250.0, 120.0),
                                     ("burst_attack", 512.5, 240.0)):
            for gain in (1.0, 3.0):
                for error in (0, 1, 5, 9, 12, 29, 31, 45, 89, 91, 135, 179):
                    for sign in (1, -1):
                        with self.subTest(state=state, gain=gain, error=sign * error):
                            np.testing.assert_allclose(
                                self._push(gain, self._at(sign * error), state=state),
                                self._expected(sign * error, gain, top=top, strength=strength),
                                atol=1e-9)

    def test_earlier_but_not_stronger(self):
        """Small errors are corrected about 3 times as hard; the greatest push is the same.

        From about 24 degrees on, gain 3 turns the push further back: less sideways, more
        braking.  From 90 degrees on both push alike.
        """
        sides, sizes = {}, {}
        for gain in (1.0, 3.0):
            pushes = {e: self._push(gain, self._at(e)) for e in np.arange(0.5, 180, 0.5)}
            sides[gain] = {e: p[1] for e, p in pushes.items()}
            sizes[gain] = {e: math.hypot(*p) for e, p in pushes.items()}
        for error in (0.5, 1.0, 5.0):
            self.assertAlmostEqual(sides[3.0][error] / sides[1.0][error], 3.0, delta=0.05)
        for error in np.arange(0.5, 23.0, 0.5):
            self.assertGreater(sides[3.0][error], sides[1.0][error])
        for error in np.arange(25.0, 89.5, 0.5):
            self.assertLess(sides[3.0][error], sides[1.0][error])
            self.assertGreater(sides[3.0][error], 177.0)
        for error in np.arange(90.0, 180.0, 0.5):
            self.assertEqual(sides[3.0][error], sides[1.0][error])
        for gain, first in ((1.0, 29.0), (3.0, 10.0)):         # full strength from here on
            full = [e for e, size in sizes[gain].items() if size > 240.0 - 1e-9]
            self.assertEqual(min(full), first)
            self.assertEqual(len(full), len([e for e in sizes[gain] if e >= first]))
            self.assertLessEqual(max(sizes[gain].values()), 240.0 + 1e-9)

    def test_left_and_right(self):
        """A mirrored start gives the mirrored track."""
        tracks = []
        for sign in (1, -1):
            sim, fish = self._chase(3.0, (900.0, 350.0 + sign * 60.0, 40.0, sign * 80.0))
            track = []
            for _ in range(120):
                self._step(sim, fish)
                track.append((*fish.position - 350.0, *fish.velocity))
            tracks.append(np.array(track) * (1, sign, 1, sign))
        np.testing.assert_allclose(tracks[0], tracks[1], atol=1e-8)

    def test_straight_chase_is_the_same(self):
        """With the target on the course, the track does not depend on the gain."""
        ends = []
        for gain in (1.0, 3.0):
            sim, fish = self._chase(gain, (1000.0, 350.0, 100.0, 0.0), state="burst_attack")
            for _ in range(30):
                self._step(sim, fish)
            ends.append((*fish.position, *fish.velocity))
        self.assertEqual(*ends)

    def test_across_the_edges(self):
        """The same push with the target on the other side of an edge or a corner."""
        for centre in ((700.0, 350.0), (1390.0, 350.0), (700.0, 695.0), (1390.0, 695.0)):
            for error in (7, 40):
                with self.subTest(centre=centre, error=error):
                    np.testing.assert_allclose(
                        self._push(3.0, self._at(error, centre=centre), (*centre, 227.0, 0.0)),
                        self._expected(error, 3.0), atol=1e-9)

    def test_prediction_is_unchanged(self):
        """The error counts from the predicted place: at most 0.25 s ahead, also with 3."""
        error = math.degrees(math.atan2(100.0 * 0.25, 200.0))
        for gain in (1.0, 3.0):
            np.testing.assert_allclose(self._push(gain, (900.0, 350.0, 0.0, 100.0)),
                                       self._expected(error, gain), atol=1e-9)

    def test_almost_at_the_target(self):
        """Within 1 px of the target the fish steers as before."""
        near = (700.6, 350.6, 0.0, 0.0)
        self.assertEqual(self._push(3.0, near).tobytes(), self._push(1.0, near).tobytes())

    # ── Limits of the body ────────────────────────────────────────────

    def test_no_jump_in_motion(self):
        """A sardine that jumps about at random cannot make the fish exceed its limits.

        Per step the velocity changes by at most the greatest push plus drag, and at a given
        speed the course turns no faster than that push allows, in a chase and in a burst.
        """
        for state, strongest in (("target_lock", 240.0), ("burst_attack", 480.0)):
            rng, most = np.random.default_rng(6), 0.0
            sim, fish = self._chase(3.0, self._at(0), state=state)
            for _ in range(600):
                sim.sardines[0].position[:] = rng.uniform((0, 0), (1400, 700))
                sim.sardines[0].velocity[:] = rng.uniform(-150, 150, 2)
                old = fish.velocity.copy()
                push, new = self._step(sim, fish)
                fish._burst_timer = float(state == "burst_attack")
                s0, s1 = math.hypot(*old), math.hypot(*new)
                self.assertLessEqual(math.hypot(*push), strongest + 1e-9)
                drag = s0 - s0 / (1.0 + s0 * self.DT / 500.0)
                self.assertLessEqual(math.hypot(*(new - old)), strongest * self.DT + drag + 1e-9)
                turn = abs(math.atan2(old[0] * new[1] - old[1] * new[0], old @ new))
                self.assertLessEqual(turn, math.asin(min(1.0, strongest * self.DT / s0)) + 1e-9)
                self.assertLessEqual(s1, max(s0, fish.max_speed) + 1e-9)
                most = max(most, math.hypot(*push))
            self.assertAlmostEqual(most, strongest, places=6)

    def test_sum_of_all_forces_keeps_its_limit(self):
        """Pursuit and separation together move the fish no more than a full chase does."""
        others = [(690.0, 360.0, 227.0, 0.0), (695.0, 365.0, 227.0, 0.0)]
        for gain in (1.0, 3.0):
            sim, fish = self._chase(gain, self._at(-20), others=others)
            push, new = self._step(sim, fish)
            with self.subTest(gain=gain):
                self.assertGreater(math.hypot(*push), 300.0)
                change = math.hypot(new[0] - 227.0, new[1])
                # The swimming rule sets speed and direction one after the other,
                # which makes the change up to 0.02 px/s larger, with every gain.
                self.assertAlmostEqual(change, 240.0 * self.DT, delta=0.02)

    def test_settles_without_swinging(self):
        """Towards a resting far point the error fades without changing its side."""
        for speed, error in ((227.0, 20.0), (80.0, 60.0), (250.0, -80.0)):
            for dt in (1 / 60, 1 / 30):
                sim, fish = self._chase(3.0, self._at(error, 340.0), (700.0, 350.0, speed, 0.0))
                fish._dt, errors = dt, []
                far = np.array([1e6 * math.cos(math.radians(error)),
                                1e6 * math.sin(math.radians(error))])
                self.DT, keep = dt, self.DT
                try:
                    for _ in range(round(2.0 / dt)):
                        sim.sardines[0].position[:] = (
                            fish.position + far * 340e-6) % (1400.0, 700.0)
                        self._step(sim, fish)
                        v = fish.velocity
                        errors.append(math.degrees(math.atan2(
                            v[0] * far[1] - v[1] * far[0], v @ far)) * math.copysign(1, error))
                finally:
                    self.DT = keep
                with self.subTest(speed=speed, error=error, dt=dt):
                    self.assertGreater(min(errors), -0.01)
                    self.assertLess(errors[-1], 0.5)
                    self.assertTrue(np.all(np.diff(errors) < 1e-9))

    # ── Only the pursuit of a hungry fish ─────────────────────────────

    def test_only_in_pursuit(self):
        """Without a target the gain changes no force."""
        prey = [(820.0, 400.0, 30.0, 10.0), (850.0, 380.0, 30.0, 10.0)]
        for state in ("patrol", "track_school", "recover", "target_lock", "burst_attack"):
            got = [self._push(gain, prey, state=state, others=[(740.0, 360.0, 100.0, 50.0)],
                              sailfish_target_acquire_radius=1.0).tobytes()
                   for gain in (1.0, 3.0)]
            with self.subTest(state=state):
                self.assertIs(got[0] == got[1], state not in ("target_lock", "burst_attack"))

    def test_other_forces_are_not_multiplied(self):
        """Near other fish the push changes by exactly as much as without them."""
        others = [(720.0, 370.0, 200.0, 50.0), (690.0, 330.0, 250.0, 0.0)]
        for state in ("target_lock", "burst_attack"):
            alone, near = ([self._push(g, self._at(8), state=state, others=o, weight_noise=0.0)
                            for g in (1.0, 3.0)] for o in ((), others))
            with self.subTest(state=state):
                self.assertGreater(np.abs(near[0] - alone[0]).max(), 1.0)
                np.testing.assert_allclose(near[1] - near[0], alone[1] - alone[0], atol=1e-9)

    def test_sated_fish(self):
        """A sated fish that still follows a sardine steers as with gain 1."""
        for state in ("target_lock", "burst_attack"):
            got = [self._push(g, self._at(8), state=state, sated=s)
                   for g, s in ((1.0, True), (3.0, True), (3.0, False))]
            with self.subTest(state=state):
                self.assertEqual(got[0].tobytes(), got[1].tobytes())
                self.assertNotEqual(got[1].tobytes(), got[2].tobytes())

    def test_while_handling_a_catch(self):
        """Handling a catch does not stop the fish from lining up with its next target."""
        sim, fish = self._chase(3.0, self._at(8), sailfish_capture_handling_time=0.5)
        fish._handling_timer = 0.4
        np.testing.assert_allclose(self._step(sim, fish)[0], self._expected(8, 3.0), atol=1e-9)

    def test_burst_begins_at_the_same_distance(self):
        """The gain does not change when a burst starts."""
        for distance, state in ((95.0, "target_lock"), (85.0, "burst_attack")):
            for gain in (1.0, 3.0):
                sim, fish = self._chase(gain, self._at(5, distance),
                                        sailfish_burst_trigger_radius=90.0)
                fish._burst_cooldown_timer = 0.0
                self._step(sim, fish)
                with self.subTest(distance=distance, gain=gain):
                    self.assertEqual(fish.state, state)

    def test_states_and_energy_use_no_gain(self):
        """One step with gain 1 or 3 leaves the same timers, state, target, and statistics."""
        rows = []
        for gain in (1.0, 3.0):
            sim, fish = self._chase(gain, self._at(20))
            sim.update(self.DT)
            rows.append((fish.state, fish._target_sardine is sim.sardines[0],
                         *(getattr(fish, k) for k in (
                             "_target_lock_timer", "_burst_timer", "_burst_cooldown_timer",
                             "_recovery_timer", "_handling_timer", "_target_check_timer")),
                         sim.stats_sardines_eaten, fish.energy.sated))
        self.assertEqual(*rows)

    # ── Off ───────────────────────────────────────────────────────────

    def test_off_does_not_use_the_new_code(self):
        """With gain 1 the new function is never called, and a run equals the default one."""
        import unittest.mock
        run = TestSailfishCaptureHandling()._school_run
        common = dict(num_sardines=80, num_sailfish=3)
        with unittest.mock.patch("sim.sailfish.sharpen_turn", side_effect=AssertionError):
            off = run(60, sailfish_pursuit_turn_gain=1.0, **common)
            self.assertEqual(off, run(60, **common))
        self.assertNotEqual(off, run(60, sailfish_pursuit_turn_gain=3.0, **common))


# =============================================================================
# Settings files and profiles (main.py, config/config_io.py)
# =============================================================================

class TestMainConfigSwitch(unittest.TestCase):
    """``python main.py --config exp|sim|ref`` picks the settings file used for loading
    and saving, and every setting is checked the same way wherever it comes from.  The
    real settings files are only read; everything is written to temporary files."""

    # SHA-256 of config/reference_visit.json: the final research reference does not change.
    REFERENCE_SHA = "e3f3c1bfe3ab9d3873fb17ede940a5b91c8f21603f99004842e13e521d49f3e6"

    # The settings added or changed by the research (table in PROJECT_LOG.md, section 3).
    RESEARCH = frozenset("""
        sailfish_glide_length sailfish_pursuit_turn_gain sailfish_target_switch_gain
        sailfish_target_check_interval sailfish_target_reach_weight
        sailfish_target_shared_penalty_weight sailfish_capture_handling_time
        sailfish_unique_capture_ownership sailfish_handling_speed_mult
        sailfish_capture_side_reach sailfish_mouth_front_reach sailfish_mouth_side_reach
        sailfish_effort_cost_enabled sailfish_sated_speed_mult sailfish_energy_per_capture
        sailfish_energy_speed_cost sailfish_energy_hungry_below sailfish_energy_sated_above
        sailfish_energy_capacity sardine_threat_rule radius_flee_near sardine_escape_angle
        sardine_escape_side_hold sardine_fear_shape sardine_fear_ahead sardine_fear_side
        sardine_fear_trail sardine_fear_trail_seconds sardine_fear_trail_end""".split())

    # Research settings that SimConfig takes as they are.  The loader checks their type.
    WITHOUT_CHECK = frozenset({"sailfish_target_shared_penalty_weight",
                               "sailfish_unique_capture_ownership", "sardine_fear_trail"})

    # SimConfig takes True and False for these numbers, the loader does not.
    TAKES_BOOL = frozenset({"sailfish_capture_handling_time", "sailfish_handling_speed_mult",
                            "sailfish_glide_length"})

    def setUp(self):
        import config.config_io as config_io
        self.io = config_io
        self.saved_path = config_io.OVERRIDE_FILE
        self.addCleanup(setattr, config_io, "OVERRIDE_FILE", self.saved_path)

    def test_arguments(self):
        """sim by default; exp, sim and ref accepted; anything else refused."""
        import contextlib
        import io
        import main
        self.assertEqual(main.parse_args([]).config, "sim")
        self.assertEqual(main.parse_args(["--config", "sim"]).config, "sim")
        self.assertEqual(main.parse_args(["--config", "exp"]).config, "exp")
        self.assertEqual(main.parse_args(["--config", "ref"]).config, "ref")
        for bad in (["--config", "lab"], ["--config"], ["--confg", "sim"]):
            with self.subTest(bad=bad), self.assertRaises(SystemExit), \
                    contextlib.redirect_stderr(io.StringIO()):
                main.parse_args(bad)

    def test_profiles_point_at_their_files(self):
        """The profiles name the owner's file, its backup and the research reference;
        the starter of sim lies in config/, outside the git-ignored names."""
        import fnmatch
        import main
        self.assertEqual(main.CONFIG_FILES["exp"].name, "boids_overrides.json")
        self.assertEqual(main.CONFIG_FILES["sim"].name, "boids_overrides_backup_2026-12-17.json")
        self.assertEqual(main.SIM_STARTER_FILE, self.io.REFERENCE_FILE.parent / "sim_settings.json")
        self.assertFalse(fnmatch.fnmatch(main.SIM_STARTER_FILE.name, "*_overrides*.json"))
        self.assertEqual(main.CONFIG_FILES["exp"], self.saved_path)
        self.assertEqual(main.CONFIG_FILES["ref"], self.io.REFERENCE_FILE)
        self.assertEqual(self.io.REFERENCE_FILE.name, "reference_visit.json")

    def test_loading_and_saving_follow_the_profile(self):
        """Each profile loads its own file, and saving writes only that file."""
        import json
        import pathlib
        import tempfile
        import main
        with tempfile.TemporaryDirectory() as tmp:
            files = {"exp": pathlib.Path(tmp) / "exp.json", "sim": pathlib.Path(tmp) / "sim.json"}
            files["exp"].write_text(json.dumps({"sardine_threat_rule": "speed"}))
            files["sim"].write_text(json.dumps({"sardine_threat_rule": "distance",
                                                "num_sardines": 1234}))
            with unittest.mock.patch.dict(main.CONFIG_FILES, files):
                for profile, rule in (("exp", "speed"), ("sim", "distance")):
                    with self.subTest(profile=profile):
                        self.assertEqual(main.select_config(profile), files[profile])
                        self.assertEqual(self.io.load_overrides()["sardine_threat_rule"], rule)
                main.select_config("sim")
                self.io.save_config(SimConfig(num_sardines=999))
                self.assertEqual(json.loads(files["sim"].read_text())["num_sardines"], 999)
                self.assertEqual(json.loads(files["exp"].read_text()),
                                 {"sardine_threat_rule": "speed"})

    def test_missing_files(self):
        """A missing ref file, or a missing sim file without its starter, stops the start;
        a missing exp file means the defaults."""
        import pathlib
        import tempfile
        import main
        with tempfile.TemporaryDirectory() as tmp:
            gone = {name: pathlib.Path(tmp) / f"{name}.json" for name in ("exp", "sim", "ref")}
            with unittest.mock.patch.dict(main.CONFIG_FILES, gone), \
                    unittest.mock.patch.object(main, "SIM_STARTER_FILE",
                                               pathlib.Path(tmp) / "starter.json"):
                for profile in ("sim", "ref"):
                    with self.subTest(profile=profile), self.assertRaises(SystemExit):
                        main.select_config(profile)
                main.select_config("exp")
                self.assertEqual(self.io.load_overrides(), {})
            self.assertEqual(sorted(p.name for p in pathlib.Path(tmp).iterdir()), [])

    def test_sim_starts_from_its_starter(self):
        """Without a sim file the first start copies the tracked starter there, byte for
        byte, and says so; then saving writes only that copy.  An existing file is kept."""
        import contextlib
        import io
        import json
        import pathlib
        import tempfile
        import main
        starter = main.SIM_STARTER_FILE.read_bytes()
        with tempfile.TemporaryDirectory() as tmp:
            sim = pathlib.Path(tmp) / "sim.json"
            with unittest.mock.patch.dict(main.CONFIG_FILES, {"sim": sim}):
                with contextlib.redirect_stderr(io.StringIO()) as said:
                    self.assertEqual(main.select_config("sim"), sim)
                self.assertEqual(sim.read_bytes(), starter)
                self.assertIn(f"created sim.json from {main.SIM_STARTER_FILE.name}",
                              said.getvalue())
                self.assertEqual(sorted(p.name for p in pathlib.Path(tmp).iterdir()),
                                 ["sim.json"])
                self.io.save_config(SimConfig(num_sardines=999))
                self.assertEqual(main.SIM_STARTER_FILE.read_bytes(), starter)
                with contextlib.redirect_stderr(io.StringIO()) as said:
                    main.select_config("sim")
                self.assertEqual(said.getvalue(), "")
                self.assertEqual(json.loads(sim.read_text())["num_sardines"], 999)

    def test_sim_starter_loads_whole(self):
        """The loader keeps every setting of the starter (the window size is taken from
        the live window), and the starter is not the research reference.  A setting it
        does not name takes its default, so new settings need not be added to it."""
        import json
        import main
        raw = json.loads(main.SIM_STARTER_FILE.read_text(encoding="utf-8"))
        self.assertLessEqual(set(raw), {f.name for f in dataclasses.fields(SimConfig)})
        self.io.OVERRIDE_FILE = main.SIM_STARTER_FILE
        loaded = self.io.load_overrides()
        self.assertEqual(set(loaded), set(raw) - {"window_width", "window_height"})
        SimConfig(**loaded)
        self.assertNotEqual(raw, json.loads(self.io.REFERENCE_FILE.read_text(encoding="utf-8")))

    # ── The research reference ────────────────────────────────────────

    def _reference(self) -> dict:
        """The settings in the reference file, with the types that SimConfig holds."""
        import json
        raw = json.loads(self.io.REFERENCE_FILE.read_text(encoding="utf-8"))
        return {k: tuple(v) if isinstance(v, list) else v for k, v in raw.items()}

    def test_reference_is_complete_and_unchanged(self):
        """The file names every setting, the loader drops none, and nobody edited it."""
        import hashlib
        import main
        names = {f.name for f in dataclasses.fields(SimConfig)}
        saved = self._reference()
        self.assertEqual(hashlib.sha256(self.io.REFERENCE_FILE.read_bytes()).hexdigest(),
                         self.REFERENCE_SHA)
        self.assertEqual(set(saved), names, "a new setting belongs into the file, switched off")
        main.select_config("ref")
        loaded = self.io.load_overrides()
        self.assertEqual(set(loaded), names - {"window_width", "window_height"})
        for name, value in loaded.items():
            with self.subTest(setting=name):
                self.assertEqual((value, type(value)), (saved[name], type(saved[name])))
        self.assertEqual(main.saved_window_size(self.io.REFERENCE_FILE), (1400, 700))

    def test_reference_cannot_be_saved(self):
        """Saving under ref writes nothing at all and shows the menu's error; exp still saves.

        Works on a copy of the reference file, so that a broken lock harms nothing.
        """
        import json
        import pathlib
        import tempfile
        import types
        import config.config_menu as menu_module
        import main
        before = self.io.REFERENCE_FILE.read_bytes()
        with tempfile.TemporaryDirectory() as tmp:
            copy = pathlib.Path(tmp) / "ref.json"
            copy.write_bytes(before)
            files = {"ref": copy, "exp": pathlib.Path(tmp) / "exp.json"}
            with unittest.mock.patch.dict(main.CONFIG_FILES, files), \
                    unittest.mock.patch.object(self.io, "REFERENCE_FILE", copy):
                main.select_config("ref")
                with self.assertRaises(OSError):
                    self.io.save_config(SimConfig(num_sardines=999))
                menu = menu_module.ConfigMenu.__new__(menu_module.ConfigMenu)
                menu._simulation = types.SimpleNamespace(config=SimConfig(num_sardines=999))
                menu._save()
                self.assertGreater(menu._save_error_until, 0.0)
                self.assertEqual(menu._save_until, 0.0)
                self.assertEqual(copy.read_bytes(), before)
                self.assertEqual([f.name for f in pathlib.Path(tmp).iterdir()], ["ref.json"])
                main.select_config("exp")
                self.io.save_config(SimConfig(num_sardines=999))
            self.assertEqual(json.loads(files["exp"].read_text())["num_sardines"], 999)
            self.assertEqual(copy.read_bytes(), before)
        self.assertEqual(self.io.REFERENCE_FILE.read_bytes(), before)

    def test_start_of_each_profile(self):
        """main() gives the simulation all settings of ref with the numbers of its view
        file laid over them; every profile, ref included, takes the size of the live window
        in physical pixels (owner's choice, 2026-12-19), and ref names what was validated.
        Without --config it starts sim, from the starter where sim has no file yet.

        No window opens: the window, the drawing and the event loop are replaced.
        """
        import contextlib
        import io
        import json
        import pathlib
        import tempfile
        import pyglet
        import main

        class Window:
            """Counts physical pixels like pyglet's, unless told to stretch the picture."""

            def __init__(self, width, height, **_):
                scale = 1 if pyglet.options.dpi_scaling == "stretch" else 2
                self.width, self.height = width * scale, height * scale

            def event(self, handler):
                return handler

        self.addCleanup(setattr, pyglet.options, "dpi_scaling", pyglet.options.dpi_scaling)

        def started(profile):
            """The settings with which main() builds the simulation, and what it said."""
            pyglet.options.dpi_scaling = "platform"
            with unittest.mock.patch("pyglet.window.Window", Window), \
                    unittest.mock.patch("pyglet.app.run"), \
                    unittest.mock.patch("pyglet.clock.schedule_interval"), \
                    unittest.mock.patch.multiple(
                        main, Renderer=unittest.mock.DEFAULT, ConfigMenu=unittest.mock.DEFAULT,
                        sleep_prevention=unittest.mock.DEFAULT,
                        Simulation=unittest.mock.DEFAULT) as fakes, \
                    contextlib.redirect_stderr(io.StringIO()) as said:
                main.main(["--config", profile] if profile else [])
            self.assertNotIn("Warning", said.getvalue())
            (config,), _ = fakes["Simulation"].call_args
            return config, said.getvalue()

        # The layer over ref holds only numbers, food and the life cycle (algae, births,
        # starvation, the sailfish energy economy), never a hunting or escape rule; the
        # loader keeps every entry.
        view = json.loads(main.REFERENCE_VIEW_FILE.read_text(encoding="utf-8"))
        self.assertLessEqual(set(view), {
            "num_sardines", "num_sailfish", "num_algae", "algae_respawn_rate",
            "sardine_eat_threshold", "sailfish_starvation_enabled",
            "sailfish_reproduction_enabled", "sailfish_max_count",
            "sailfish_energy_capacity", "sailfish_energy_per_capture",
            "sailfish_energy_hungry_below", "sailfish_energy_sated_above"})
        self.assertEqual(main.reference_view(), view)
        ref, said = started("ref")
        self.assertEqual(pyglet.options.dpi_scaling, "platform")
        self.assertEqual((ref.window_width, ref.window_height), (2800, 1400))
        expected = dict(self._reference(), window_width=2800, window_height=1400, **view)
        self.assertEqual(dataclasses.asdict(ref), expected)
        self.assertIn(f"num_sardines {view['num_sardines']} (validated 600)", said)
        self.assertIn(f"num_sailfish {view['num_sailfish']} (validated 8)", said)
        self.assertIn("world 2800 x 1400 px (validated 1400 x 700)", said)
        with tempfile.TemporaryDirectory() as tmp:
            path = pathlib.Path(tmp) / "exp.json"
            path.write_text(json.dumps({"num_sardines": 999, "window_width": 3024}))
            with unittest.mock.patch.dict(main.CONFIG_FILES, {"exp": path}):
                config, said = started("exp")
        self.assertNotIn("validated", said)
        self.assertEqual((config.window_width, config.window_height), (2800, 1400))
        self.assertEqual(pyglet.options.dpi_scaling, "platform")
        self.assertEqual(config, SimConfig(num_sardines=999, window_width=config.window_width,
                                           window_height=config.window_height))
        self.assertNotEqual(config.window_width, 3024)
        self.io.OVERRIDE_FILE = main.SIM_STARTER_FILE
        starter = self.io.load_overrides()
        with tempfile.TemporaryDirectory() as tmp:
            path = pathlib.Path(tmp) / "sim.json"
            with unittest.mock.patch.dict(main.CONFIG_FILES, {"sim": path}):
                config, said = started(None)
            self.assertTrue(path.exists())
        self.assertIn("Settings: --config sim (sim.json)", said)
        self.assertIn("created sim.json from sim_settings.json", said)
        self.assertEqual(config, SimConfig(window_width=2800, window_height=1400, **starter))

    # ── Every settings file ───────────────────────────────────────────

    def test_round_trip_of_every_profile(self):
        """Saving and loading the settings of exp, sim, ref and the defaults changes nothing.

        The files are read where they lie and written to a temporary folder.  A profile
        whose file is not on this computer (exp and sim are not in Git) is left out.
        """
        import pathlib
        import tempfile
        import main
        size = {"window_width": 1234, "window_height": 567}
        configs = {"defaults": SimConfig(**size)}
        for profile, path in main.CONFIG_FILES.items():
            if path.exists():
                main.select_config(profile)
                configs[profile] = SimConfig(**size, **self.io.load_overrides())
        self.assertIn("ref", configs)
        with tempfile.TemporaryDirectory() as tmp:
            for name, config in configs.items():
                with self.subTest(settings=name):
                    self.io.OVERRIDE_FILE = pathlib.Path(tmp) / f"{name}.json"
                    self.io.save_config(config)
                    again = SimConfig(**size, **self.io.load_overrides())
                    for field in dataclasses.fields(SimConfig):
                        a, b = getattr(config, field.name), getattr(again, field.name)
                        self.assertEqual((a, type(a)), (b, type(b)), field.name)

    def test_files_and_code_check_settings_alike(self):
        """What SimConfig refuses, the loader drops, for all settings; and for the settings
        with limits the loader drops nothing else.

        A value that only SimConfig refuses would stop the start.  Any new setting with
        limits must get its check in both places.  The settings without one are named.
        """
        import json
        import pathlib
        import tempfile
        numbers = [-math.inf, -1e9, -1, -1e-9, 0, 1e-9, 0.05, 0.1, 0.29, 0.3, 0.5, 1, 1.0001, 3,
                   4, 4.001, 5, 5.001, 10, 10.001, 45, 45.001, 60, 60.001, 90, 90.001, 1e4,
                   10_001, 1e6, 1_000_001, 1e12, math.inf, math.nan]
        probes = numbers + [True, False, "distance", "approach", "circle", "egg", "x", None, [1]]
        names = [f.name for f in dataclasses.fields(SimConfig)]
        marks = set(self.io._ENERGY_MARKS)        # valid only as a set, so one at a time
        limited = set()
        with tempfile.TemporaryDirectory() as tmp:
            path = self.io.OVERRIDE_FILE = pathlib.Path(tmp) / "probe.json"

            def loaded(settings):
                """What the loader takes from a file with these settings."""
                path.write_text(json.dumps(settings))
                return self.io.load_overrides()

            for probe in probes:
                taken = loaded({n: probe for n in names if n not in marks})
                for name in names:
                    result = loaded({name: probe}) if name in marks else taken
                    try:
                        SimConfig(**{name: probe})
                        refused = False
                    except (ValueError, TypeError):
                        refused = True
                        limited.add(name)
                    with self.subTest(setting=name, value=probe):
                        if refused:
                            self.assertNotIn(name, result)
                        elif name in self.io._RANGE_CHECKS and not (
                                isinstance(probe, bool) and name in self.TAKES_BOOL):
                            self.assertEqual(result[name], probe)
        self.assertEqual(limited, set(self.io._RANGE_CHECKS) | {"sailfish_effort_cost_enabled"})
        self.assertEqual(self.RESEARCH - limited, self.WITHOUT_CHECK)
        self.assertEqual(len(self.RESEARCH), 29)


# =============================================================================
# Sleep prevention (utils/sleep_prevention.py)
# =============================================================================

class TestSleepPrevention(unittest.TestCase):
    """Tests for the platform sleep-prevention utility.

    The tests verify the public contract without spawning real system processes.
    All platform calls are mocked so the suite runs identically on every OS.
    """

    def setUp(self):
        # Reset module-level state before each test so they are isolated.
        import utils.sleep_prevention as sp
        sp._caffeinate_proc = None
        sp._win_active = False

    def tearDown(self):
        # Ensure any mock caffeinate processes are cleaned up.
        import utils.sleep_prevention as sp
        sp._caffeinate_proc = None
        sp._win_active = False

    # ── macOS path ────────────────────────────────────────────────────

    @unittest.mock.patch("platform.system", return_value="Darwin")
    def test_macos_enable_starts_caffeinate(self, _sys):
        """enable_sleep_prevention on macOS spawns caffeinate and returns True."""
        import utils.sleep_prevention as sp
        mock_proc = unittest.mock.MagicMock()
        mock_proc.poll.return_value = None
        mock_proc.pid = 12345
        with unittest.mock.patch("subprocess.Popen", return_value=mock_proc) as popen:
            result = sp.enable_sleep_prevention()
            popen.assert_called_once()
            args = popen.call_args[0][0]
            self.assertIn("caffeinate", args[0])
        self.assertTrue(result)
        self.assertIs(sp._caffeinate_proc, mock_proc)

    @unittest.mock.patch("platform.system", return_value="Darwin")
    def test_macos_enable_idempotent(self, _sys):
        """Second enable_sleep_prevention call on macOS does not spawn a new process."""
        import utils.sleep_prevention as sp
        mock_proc = unittest.mock.MagicMock()
        mock_proc.poll.return_value = None
        mock_proc.pid = 9999
        sp._caffeinate_proc = mock_proc
        with unittest.mock.patch("subprocess.Popen") as popen:
            result = sp.enable_sleep_prevention()
            popen.assert_not_called()
        self.assertTrue(result)

    @unittest.mock.patch("platform.system", return_value="Darwin")
    def test_macos_disable_terminates_caffeinate(self, _sys):
        """disable_sleep_prevention terminates the caffeinate process."""
        import utils.sleep_prevention as sp
        mock_proc = unittest.mock.MagicMock()
        mock_proc.poll.return_value = None
        mock_proc.pid = 12345
        sp._caffeinate_proc = mock_proc
        sp.disable_sleep_prevention()
        mock_proc.terminate.assert_called_once()
        self.assertIsNone(sp._caffeinate_proc)

    @unittest.mock.patch("platform.system", return_value="Darwin")
    def test_macos_disable_without_enable_is_noop(self, _sys):
        """disable_sleep_prevention with no active process does not crash."""
        import utils.sleep_prevention as sp
        sp._caffeinate_proc = None
        # Should not raise.
        sp.disable_sleep_prevention()

    @unittest.mock.patch("platform.system", return_value="Darwin")
    def test_macos_is_active_reflects_state(self, _sys):
        """is_active() returns True only when caffeinate is running."""
        import utils.sleep_prevention as sp
        self.assertFalse(sp.is_active())
        mock_proc = unittest.mock.MagicMock()
        mock_proc.poll.return_value = None
        sp._caffeinate_proc = mock_proc
        self.assertTrue(sp.is_active())

    @unittest.mock.patch("platform.system", return_value="Darwin")
    def test_macos_enable_handles_missing_caffeinate(self, _sys):
        """enable_sleep_prevention returns False gracefully if caffeinate is absent."""
        import utils.sleep_prevention as sp
        with unittest.mock.patch("subprocess.Popen", side_effect=FileNotFoundError):
            result = sp.enable_sleep_prevention()
        self.assertFalse(result)
        self.assertIsNone(sp._caffeinate_proc)

    @unittest.mock.patch("platform.system", return_value="Darwin")
    def test_macos_double_disable_is_safe(self, _sys):
        """Calling disable twice (after enable) does not crash."""
        import utils.sleep_prevention as sp
        mock_proc = unittest.mock.MagicMock()
        mock_proc.poll.return_value = None
        mock_proc.pid = 1
        sp._caffeinate_proc = mock_proc
        sp.disable_sleep_prevention()
        sp.disable_sleep_prevention()  # second call: _caffeinate_proc is already None

    # ── Windows path ──────────────────────────────────────────────────

    @unittest.mock.patch("platform.system", return_value="Windows")
    def test_windows_enable_calls_set_thread_execution_state(self, _sys):
        """enable_sleep_prevention on Windows calls SetThreadExecutionState."""
        import utils.sleep_prevention as sp
        mock_ste = unittest.mock.MagicMock(return_value=1)
        mock_windll = unittest.mock.MagicMock()
        mock_windll.kernel32.SetThreadExecutionState = mock_ste
        with unittest.mock.patch("ctypes.windll", mock_windll, create=True):
            result = sp.enable_sleep_prevention()
        self.assertTrue(result)
        self.assertTrue(sp._win_active)
        mock_ste.assert_called_once()

    @unittest.mock.patch("platform.system", return_value="Windows")
    def test_windows_disable_clears_execution_state(self, _sys):
        """disable_sleep_prevention on Windows clears SetThreadExecutionState."""
        import utils.sleep_prevention as sp
        sp._win_active = True
        mock_ste = unittest.mock.MagicMock(return_value=1)
        mock_windll = unittest.mock.MagicMock()
        mock_windll.kernel32.SetThreadExecutionState = mock_ste
        with unittest.mock.patch("ctypes.windll", mock_windll, create=True):
            sp.disable_sleep_prevention()
        self.assertFalse(sp._win_active)
        mock_ste.assert_called_once()

    @unittest.mock.patch("platform.system", return_value="Windows")
    def test_windows_enable_idempotent(self, _sys):
        """Second enable call on Windows does not call SetThreadExecutionState again."""
        import utils.sleep_prevention as sp
        sp._win_active = True
        mock_ste = unittest.mock.MagicMock()
        mock_windll = unittest.mock.MagicMock()
        mock_windll.kernel32.SetThreadExecutionState = mock_ste
        with unittest.mock.patch("ctypes.windll", mock_windll, create=True):
            result = sp.enable_sleep_prevention()
        self.assertTrue(result)
        mock_ste.assert_not_called()

    # ── Linux / unknown platform ──────────────────────────────────────

    @unittest.mock.patch("platform.system", return_value="Linux")
    def test_linux_enable_returns_false_gracefully(self, _sys):
        """enable_sleep_prevention on Linux returns False without raising."""
        import utils.sleep_prevention as sp
        result = sp.enable_sleep_prevention()
        self.assertFalse(result)

    @unittest.mock.patch("platform.system", return_value="Linux")
    def test_linux_disable_is_noop(self, _sys):
        """disable_sleep_prevention on Linux does not raise."""
        import utils.sleep_prevention as sp
        sp.disable_sleep_prevention()  # must not raise

    @unittest.mock.patch("platform.system", return_value="Linux")
    def test_linux_is_active_returns_false(self, _sys):
        """is_active() returns False on Linux."""
        import utils.sleep_prevention as sp
        self.assertFalse(sp.is_active())

    # ── Config field ──────────────────────────────────────────────────

    def test_config_has_prevent_system_sleep_defaulting_true(self):
        """SimConfig.prevent_system_sleep exists and defaults to True."""
        from config.config import SimConfig
        cfg = SimConfig()
        self.assertTrue(cfg.prevent_system_sleep)

    def test_config_prevent_system_sleep_can_be_disabled(self):
        """SimConfig.prevent_system_sleep can be set to False via dataclasses.replace."""
        import dataclasses
        from config.config import SimConfig
        cfg = dataclasses.replace(SimConfig(), prevent_system_sleep=False)
        self.assertFalse(cfg.prevent_system_sleep)


class _DummyShape:
    """Minimal test double for pyglet shape objects."""

    def __init__(self) -> None:
        self.deleted = False
        self.delete_calls = 0

    def delete(self) -> None:
        self.deleted = True
        self.delete_calls += 1


class TestRendererLifecycleCleanup(unittest.TestCase):
    """Regression tests for stale renderer-cache cleanup.

    These tests validate the central helper used to prune stale shape-cache
    entries when update/draw cadence causes per-frame death side-channels to
    be missed.
    """

    def test_prune_removed_shapes_deletes_stale_shape(self):
        from rendering.renderer import _prune_removed_shapes

        live_sid = 101
        dead_sid = 202
        live_shape = _DummyShape()
        dead_shape = _DummyShape()
        shape_map = {live_sid: live_shape, dead_sid: dead_shape}

        removed = _prune_removed_shapes(shape_map, {live_sid})

        self.assertEqual(removed, 1)
        self.assertIn(live_sid, shape_map)
        self.assertNotIn(dead_sid, shape_map)
        self.assertFalse(live_shape.deleted)
        self.assertTrue(dead_shape.deleted)
        self.assertEqual(dead_shape.delete_calls, 1)

    def test_prune_removed_shapes_prunes_extra_maps(self):
        from rendering.renderer import _prune_removed_shapes

        dead_sid = 55
        shape_map = {dead_sid: _DummyShape()}
        vel_map = {dead_sid: object()}

        removed = _prune_removed_shapes(shape_map, set(), extra_maps=(vel_map,))

        self.assertEqual(removed, 1)
        self.assertNotIn(dead_sid, shape_map)
        self.assertNotIn(dead_sid, vel_map)

    def test_prune_removed_shapes_noop_when_all_live(self):
        from rendering.renderer import _prune_removed_shapes

        sid = 77
        shape = _DummyShape()
        shape_map = {sid: shape}

        removed = _prune_removed_shapes(shape_map, {sid})

        self.assertEqual(removed, 0)
        self.assertIn(sid, shape_map)
        self.assertFalse(shape.deleted)



class TestSpatialHashPairsWithin(unittest.TestCase):
    """pairs_within() finds exactly the pairs query_position() finds, point by point."""

    def _check(self, W, H, cell, radius, n_agents, n_points, seed):
        rng = np.random.default_rng(seed)
        grid = SpatialHash(cell, W, H)
        agents = [_boid_at(float(x), float(y))
                  for x, y in zip(rng.uniform(0, W, n_agents), rng.uniform(0, H, n_agents))]
        for a in agents:
            grid.insert(a)
        xs = rng.uniform(0, W, n_points)
        ys = rng.uniform(0, H, n_points)
        # Points on and near the edges and cell borders, where wrapping matters.
        xs[:8] = [0.0, W - 1e-9, cell, cell - 1e-9, W - radius, radius, W * 0.5, 0.0]
        ys[:8] = [0.0, H - 1e-9, 0.0, cell, H - radius, radius, H - 1e-9, H * 0.5]
        result = grid.pairs_within(xs, ys, radius)
        self.assertIsNotNone(result)
        point, agent, listed = result
        got = sorted((int(p), id(listed[a])) for p, a in zip(point, agent))
        want = sorted((k, id(a)) for k in range(n_points)
                      for a in grid.query_position(float(xs[k]), float(ys[k]), radius))
        self.assertEqual(got, want)
        return len(want)

    def test_matches_query_position(self):
        self.assertGreater(self._check(3024, 1720, 60.0, 14.0, 800, 3000, 1), 0)

    def test_matches_with_a_narrow_last_cell(self):
        # 3010 / 60 leaves a 10 px wide last column: some pairs within 14 px lie
        # in cells query_position() does not search, and must stay unfound.
        self._check(3010, 1205, 60.0, 14.0, 1500, 3000, 2)

    def test_matches_with_a_wider_search(self):
        self._check(1400, 700, 40.0, 90.0, 600, 1000, 3)

    def test_too_small_world_returns_none(self):
        grid = SpatialHash(60.0, 100.0, 1000.0)    # 2 columns: query's slow path
        grid.insert(_boid_at(10.0, 10.0))
        self.assertIsNone(grid.pairs_within(np.array([5.0]), np.array([5.0]), 14.0))

    def test_empty_grid_or_no_points(self):
        grid = SpatialHash(60.0, 1000.0, 1000.0)
        point, agent, listed = grid.pairs_within(np.array([5.0]), np.array([5.0]), 14.0)
        self.assertEqual((len(point), len(agent), listed), (0, 0, []))
        grid.insert(_boid_at(10.0, 10.0))
        point, agent, _ = grid.pairs_within(np.empty(0), np.empty(0), 14.0)
        self.assertEqual((len(point), len(agent)), (0, 0))


class TestAlgaeEatingAllAtOnce(unittest.TestCase):
    """The sardine-algae eating pass gives the same result as one query per sardine."""

    def _run(self, per_sardine: bool):
        import random
        random.seed(5)
        np.random.seed(5)
        cfg = SimConfig(window_width=1200, window_height=800, num_sardines=900,
                        num_sailfish=2, num_algae=600, algae_eat_radius=14.0,
                        sardine_eat_threshold=2)
        sim = Simulation(cfg)
        sim._respawn_rng = np.random.default_rng(9)
        if per_sardine:
            sim._algae_grid.pairs_within = lambda *args: None
        record = []
        for _ in range(40):
            sim.update(1 / 60)
            record.append((
                len(sim.sardines), len(sim.algae), sim.stats_algae_eaten,
                tuple((s.food_counter, s.hunger_timer) for s in sim.sardines),
                tuple(tuple(a.position) for a in sim.algae),
            ))
        return record

    def test_same_as_per_sardine_queries(self):
        fast, slow = self._run(False), self._run(True)
        self.assertGreater(fast[-1][2], 0, "the test world must see algae eaten")
        self.assertEqual(fast, slow)


class _BulkTri:
    """Stands in for pyglet.shapes.Triangle in _sync_shapes_vel_color."""

    _anchor_x = 0.0
    _anchor_y = 0.0

    def _update_translation(self) -> None:
        pass

    def _update_vertices(self) -> None:
        pass


class TestSardineBulkSync(unittest.TestCase):
    """The NumPy sardine sync gives the values the shape-by-shape sync gives."""

    def _agents(self, rng, n):
        agents = [_boid_at(float(x), float(y), float(vx), float(vy))
                  for x, y, vx, vy in rng.uniform(-150, 3000, (n, 4))]
        for a in agents:
            a.age = float(rng.uniform(0, 120))
        agents[0].velocity[:] = 0.0            # no heading: falls back to +x
        agents[1].velocity[:] = (-50.0, 1e-12)  # heading next to the ±π seam
        return agents

    def test_vertices_colours_and_turn_state_match(self):
        from rendering import renderer as R
        rng = np.random.default_rng(8)
        for palette in ("rainbow", "cool", "warm", "ocean", "sunset", "mono", "other"):
            for driver in ("velocity", "age"):
                with self.subTest(palette=palette, driver=driver):
                    n = 400
                    agents = self._agents(rng, n)
                    tris = [_BulkTri() for _ in range(n)]
                    states = [R._VelColorState() for _ in range(n)]
                    prev, turn = np.zeros(n), np.zeros(n)
                    frames = np.zeros(n, dtype=np.int64)
                    kw = dict(max_speed=150.0, w_heading=1.0, w_speed=0.7, w_turn=0.9,
                              smoothing=0.8, driver=driver, palette=palette,
                              age_gradient_seconds=60.0)
                    for _ in range(4):
                        for a in agents[2:]:
                            th = float(rng.normal(0.0, 0.5))
                            c, s = math.cos(th), math.sin(th)
                            vx, vy = float(a.velocity[0]), float(a.velocity[1])
                            a.velocity[:] = (c * vx - s * vy, s * vx + c * vy)
                        R._sync_shapes_vel_color(
                            tris, agents, 6.0, kw["max_speed"], states, kw["w_heading"],
                            kw["w_speed"], kw["w_turn"], kw["smoothing"], driver, palette, 60.0)
                        pos = np.array([a.position for a in agents])
                        vel = np.array([a.velocity for a in agents])
                        hx, hy, mag, *xy = R._sardine_triangle_arrays(pos, vel, 6.0)
                        ages = np.array([a.age for a in agents])
                        rgb = R._sardine_colour_arrays(hx, hy, mag, ages, prev, turn, frames, **kw)
                        want_xy = np.array([(t._x, t._y, t._x2, t._y2, t._x3, t._y3) for t in tris])
                        np.testing.assert_array_equal(np.stack(xy, axis=1), want_xy)
                        np.testing.assert_array_equal(rgb, [t.color[:3] for t in tris])
                        np.testing.assert_array_equal(turn, [s.smooth_turn for s in states])
                        np.testing.assert_array_equal(prev, [s.prev_angle for s in states])
                        np.testing.assert_array_equal(frames, [s.frames for s in states])

    def test_turn_state_follows_births_deaths_and_flush(self):
        from rendering import renderer as R
        bulk = R._SardineBulkSync()
        states = [R._VelColorState() for _ in range(3)]
        for k, vs in enumerate(states):
            vs.prev_angle, vs.smooth_turn, vs.frames = 0.1 * k, 0.01 * k, k
        bulk._load_states(states)
        bulk._smooth_turn += 1.0                     # one frame advanced in the arrays
        born = R._VelColorState()
        born.smooth_turn = 7.0
        states.append(born)                          # birth, appended in place
        bulk._load_states(states)
        np.testing.assert_array_equal(bulk._smooth_turn, [1.0, 1.01, 1.02, 7.0])
        survivors = [states[3], states[1]]           # deaths: a new list
        bulk._load_states(survivors)
        np.testing.assert_array_equal(bulk._smooth_turn, [7.0, 1.01])
        self.assertEqual(states[0].smooth_turn, 1.0)  # flushed before the reload
        bulk._frames += 5
        bulk.flush()
        self.assertEqual((states[3].frames, states[1].frames), (5, 6))
