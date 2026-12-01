"""Pure-Python tests for the probabilistic occupancy map and its storage."""

import math
import sys
import tempfile
import unittest
from pathlib import Path

import numpy as np

PKG_PARENT = Path(__file__).resolve().parents[1]
if str(PKG_PARENT) not in sys.path:
    sys.path.insert(0, str(PKG_PARENT))

from dog_toy_finder_mapping.map_storage import (  # noqa: E402
    BOTH,
    DEPTH_ONLY,
    FREE,
    IR_ONLY,
    MAP_VERSION,
    OCCUPIED,
    SOURCE_NONE,
    TOY,
    UNKNOWN,
    VISION_FREE,
    VISION_ONLY,
    MapState,
    as_bool,
    load_state,
    probable_free_probability,
    reset_state,
    save_state,
)

META = {
    "resolution": 0.1,
    "width": 10,
    "height": 10,
    "origin_x": -0.5,
    "origin_y": -0.5,
}


class MapStateTests(unittest.TestCase):
    def test_compose_uses_full_probability_and_sources_stay_separate(self):
        state = MapState(META)
        self.assertEqual(state.compose()[5, 5], UNKNOWN)
        self.assertEqual(state.compose_sources()[5, 5], SOURCE_NONE)

        state.mark_free(5, 5)
        self.assertEqual(state.compose()[5, 5], FREE)
        self.assertEqual(state.compose_sources()[5, 5], SOURCE_NONE)

        state.vision_free_prob[5, 6] = 0.4
        self.assertEqual(state.compose()[5, 6], 60)
        self.assertEqual(state.compose_sources()[5, 6], VISION_FREE)

        state.mark_patch("ir_mask", 0.25, 0.05, 0)
        self.assertEqual(state.compose()[5, 7], OCCUPIED)
        self.assertEqual(state.compose_sources()[5, 7], IR_ONLY)

        # Vision and toy evidence cannot replace an IR obstacle label.
        state.mark_patch("vision_mask", 0.25, 0.05, 0)
        state.record_toy(0.25, 0.05, radius=0)
        self.assertEqual(state.compose()[5, 7], OCCUPIED)
        self.assertEqual(state.compose_sources()[5, 7], IR_ONLY)
        self.assertFalse(state.vision_mask[5, 7])
        self.assertFalse(state.toy_mask[5, 7])

        # Away from the IR hit, toy provenance still wins over vision.
        state.record_toy(-0.25, 0.05, radius=0)
        self.assertEqual(state.compose_sources()[5, 2], TOY)

    def test_vision_probability_never_publishes_0_or_100(self):
        state = MapState(META)
        state.vision_free_prob[5, 6] = 1.0
        state.vision_free_prob[5, 7] = 0.001
        data = state.compose()
        self.assertEqual(data[5, 6], 1)
        self.assertEqual(data[5, 7], 99)
        np.testing.assert_array_equal(
            state.compose_sources()[5, 6:8], [VISION_FREE, VISION_FREE])

    def test_probability_decay_and_floor(self):
        def expected(distance, span, floor):
            decay = span / 3.0
            end = math.exp(-span / decay)
            shape = (math.exp(-distance / decay) - end) / (1.0 - end)
            return floor + (1.0 - floor) * shape

        self.assertAlmostEqual(
            probable_free_probability(0.15, 1.0),
            expected(0.15, 1.0, 0.10))
        self.assertAlmostEqual(probable_free_probability(1.2, 1.0), 0.10)
        self.assertAlmostEqual(
            probable_free_probability(0.15, 1.0, 0.25),
            expected(0.15, 1.0, 0.25))
        self.assertAlmostEqual(
            probable_free_probability(1.2, 1.0, 0.25), 0.25)
        # A longer e-folding distance keeps more trust near the robot.
        self.assertGreater(
            probable_free_probability(0.15, 1.0, decay_m=0.5),
            probable_free_probability(0.15, 1.0))

    def test_mark_free_clears_vision_obstacles_but_keeps_toy_position(self):
        state = MapState(META)
        state.record_toy(0.05, 0.05, radius=0)
        state.mark_patch("ir_mask", 0.05, 0.05, 0)
        state.mark_patch("vision_mask", 0.05, 0.05, 0)
        state.vision_free_prob[5, 5] = 0.5

        state.mark_free(5, 5)
        self.assertTrue(state.certain_free_mask[5, 5])
        self.assertEqual(state.vision_free_prob[5, 5], 0.0)
        self.assertFalse(state.ir_mask[5, 5])
        self.assertFalse(state.vision_mask[5, 5])
        self.assertFalse(state.toy_mask[5, 5])
        self.assertEqual(len(state.toys), 1)
        self.assertEqual(state.compose()[5, 5], FREE)
        self.assertEqual(state.compose_sources()[5, 5], SOURCE_NONE)

    def test_vision_obstacles_cannot_relabel_a_driven_square(self):
        state = MapState(META)
        state.mark_free(5, 7)
        state.mark_patch("vision_mask", 0.25, 0.0, 0)
        state.mark_patch("depth_mask", 0.25, 0.0, 0)
        state.record_toy(0.25, 0.0, radius=0)

        for name in ("vision_mask", "depth_mask", "toy_mask"):
            self.assertFalse(getattr(state, name)[5, 7])
        self.assertTrue(state.certain_free_mask[5, 7])
        self.assertEqual(state.compose()[5, 7], FREE)
        self.assertEqual(state.compose_sources()[5, 7], SOURCE_NONE)

    def test_depth_hit_cannot_relabel_a_driven_square(self):
        state = MapState(META)
        state.mark_free(5, 7)
        state.apply_depth_map(
            (0.0, 0.0, 0.0), self._depth_map(0.25, max_depth_m=1.0))

        self.assertTrue(state.certain_free_mask[5, 7])
        self.assertFalse(state.depth_mask[5, 7])
        self.assertEqual(state.depth_hit_votes[5, 7], 0)
        self.assertEqual(state.compose()[5, 7], FREE)
        self.assertEqual(state.compose_sources()[5, 7], SOURCE_NONE)

    def test_ir_obstacle_still_overrides_a_driven_square(self):
        state = MapState(META)
        state.mark_free(5, 7)
        state.mark_patch("ir_mask", 0.25, 0.0, 0)

        self.assertTrue(state.certain_free_mask[5, 7])
        self.assertTrue(state.ir_mask[5, 7])
        self.assertEqual(state.compose()[5, 7], OCCUPIED)
        self.assertEqual(state.compose_sources()[5, 7], IR_ONLY)

    def test_traversal_fills_certain_free_cells_between_poses(self):
        state = MapState(META)
        state.mark_traversed((1, 1), (1, 5))
        data = state.compose()
        for col in range(1, 6):
            self.assertEqual(data[1, col], FREE)
            self.assertTrue(state.certain_free_mask[1, col])
        self.assertEqual(data[1, 0], UNKNOWN)
        self.assertEqual(data[1, 6], UNKNOWN)

    def test_mark_ahead_places_obstacle_with_provenance(self):
        state = MapState(META)
        state.mark_ahead("ir_mask", 0.0, 0.0, 0.0, 0.25, 1)
        self.assertTrue(state.ir_mask[5, 7])
        self.assertTrue(state.ir_mask[4, 7])
        self.assertTrue(state.ir_mask[5, 6])
        self.assertFalse(state.ir_mask[5, 5])
        self.assertEqual(state.compose_sources()[5, 7], IR_ONLY)

    def test_vision_depth_and_toy_evidence_cannot_overwrite_an_ir_patch(self):
        state = MapState(META)
        state.mark_ahead("ir_mask", 0.0, 0.0, 0.0, 0.25, 1)
        state.mark_ahead("vision_mask", 0.0, 0.0, 0.0, 0.25, 1)
        state.mark_ahead("depth_mask", 0.0, 0.0, 0.0, 0.25, 1)
        state.vision_free_prob[5, 7] = 0.6
        state.record_toy(0.25, 0.0, radius=1)

        for cell in ((5, 7), (4, 7), (5, 6)):
            self.assertTrue(state.ir_mask[cell])
            self.assertFalse(state.vision_mask[cell])
            self.assertFalse(state.depth_mask[cell])
            self.assertFalse(state.toy_mask[cell])
            self.assertEqual(state.vision_free_prob[cell], 0.0)
            self.assertEqual(state.compose()[cell], OCCUPIED)
            self.assertEqual(state.compose_sources()[cell], IR_ONLY)

    def test_clear_ir_after_turning_away_keeps_the_ir_obstacle(self):
        state = MapState(META)
        state.mark_ahead("ir_mask", 0.0, 0.0, 0.0, 0.25, 1)
        tolerance = math.radians(10.0)
        turned = math.radians(20.0)

        # The free patch still overlaps the old IR cells, but the robot is no
        # longer facing the way it was when the IR hit was recorded.
        state.mark_free_ahead(0.0, 0.0, turned, 0.25, 2,
                              ir_yaw=turned, ir_yaw_tolerance=tolerance)
        for cell in ((5, 7), (4, 7), (5, 6)):
            self.assertTrue(state.ir_mask[cell])
            self.assertFalse(state.certain_free_mask[cell])
            self.assertEqual(state.compose()[cell], OCCUPIED)
            self.assertEqual(state.compose_sources()[cell], IR_ONLY)

        # Looking at the original heading again clears the stale hit.
        state.mark_free_ahead(0.0, 0.0, 0.0, 0.25, 2,
                              ir_yaw=0.0, ir_yaw_tolerance=tolerance)
        for cell in ((5, 7), (4, 7), (5, 6)):
            self.assertFalse(state.ir_mask[cell])
            self.assertTrue(state.certain_free_mask[cell])
            self.assertEqual(state.compose()[cell], FREE)
            self.assertEqual(state.compose_sources()[cell], SOURCE_NONE)

    def test_ir_revisit_requires_the_recorded_position_not_just_heading(self):
        state = MapState(META)
        state.mark_ahead("ir_mask", 0.0, 0.0, 0.0, 0.25, 1)
        options = dict(
            ir_yaw=0.0,
            ir_yaw_tolerance=math.radians(10.0),
            ir_revisit_position_tolerance=0.30,
            ir_clear_radius=0.40,
        )

        # Same heading, but the robot is somewhere else: the old hit stands.
        state.mark_free_ahead(1.0, 0.0, 0.0, 0.25, 2,
                              robot_pose=(1.0, 0.0, 0.0), **options)
        for cell in ((5, 7), (4, 7), (5, 6)):
            self.assertTrue(state.ir_mask[cell])
            self.assertEqual(state.compose_sources()[cell], IR_ONLY)

        # Back at the recorded spot with the same heading, it can clear.
        state.mark_free_ahead(0.0, 0.0, 0.0, 0.25, 2,
                              robot_pose=(0.0, 0.0, 0.0), **options)
        for cell in ((5, 7), (4, 7), (5, 6)):
            self.assertFalse(state.ir_mask[cell])
            self.assertEqual(state.compose()[cell], FREE)

    def test_ir_revisit_clears_nearby_squares_before_farther_squares(self):
        state = MapState(META)
        state.mark_ahead("ir_mask", 0.0, 0.0, 0.0, 0.25, 1)
        state.mark_ahead("ir_mask", 0.0, 0.0, 0.0, 0.40, 0)
        far_cell = (5, 9)
        self.assertTrue(state.ir_mask[far_cell])
        options = dict(
            ir_yaw=0.0,
            ir_yaw_tolerance=math.radians(10.0),
            ir_revisit_position_tolerance=0.60,
            ir_clear_radius=0.40,
        )

        state.mark_free_ahead(0.0, 0.0, 0.0, 0.40, 2,
                              robot_pose=(0.0, 0.0, 0.0), **options)
        self.assertFalse(state.ir_mask[5, 7])
        self.assertTrue(state.ir_mask[far_cell])

        # Moving closer to the old obstacle spot clears the remaining square.
        state.mark_free_ahead(0.30, 0.0, 0.0, 0.15, 2,
                              robot_pose=(0.30, 0.0, 0.0), **options)
        self.assertFalse(state.ir_mask[far_cell])
        self.assertEqual(state.compose()[far_cell], FREE)

    def test_vision_evidence_cannot_weaken_an_ir_backed_agreement_cell(self):
        state = MapState(META)
        state.mark_ahead("both_mask", 0.0, 0.0, 0.0, 0.40, 0)
        cell = (5, 9)
        state.vision_free_prob[cell] = 0.8
        state.mark_ahead("vision_mask", 0.0, 0.0, 0.0, 0.40, 0)
        state.mark_patch("depth_mask", 0.45, 0.0, 0)
        state.record_toy(0.45, 0.0, radius=0)
        state.apply_depth_map((0.0, 0.0, 0.0),
                              self._depth_map(0.45, max_depth_m=1.0))

        self.assertTrue(state.both_mask[cell])
        self.assertFalse(state.vision_mask[cell])
        self.assertFalse(state.depth_mask[cell])
        self.assertFalse(state.toy_mask[cell])
        self.assertEqual(state.vision_free_prob[cell], 0.0)
        self.assertEqual(state.compose()[cell], OCCUPIED)
        self.assertEqual(state.compose_sources()[cell], BOTH)

    def test_clear_ir_marks_the_matching_patch_certain_free(self):
        state = MapState(META)
        state.mark_ahead("ir_mask", 0.0, 0.0, 0.0, 0.25, 1)
        state.mark_patch("depth_mask", 0.25, 0.0, 0)
        state.vision_free_prob[5, 7] = 0.4
        state.mark_free_ahead(0.0, 0.0, 0.0, 0.25, 1)

        for cell in ((5, 7), (4, 7), (5, 6)):
            self.assertEqual(state.compose()[cell], FREE)
            self.assertEqual(state.compose_sources()[cell], SOURCE_NONE)
            self.assertTrue(state.certain_free_mask[cell])
        self.assertFalse(state.ir_mask[5, 7])
        self.assertFalse(state.depth_mask[5, 7])
        self.assertEqual(state.vision_free_prob[5, 7], 0.0)

    def test_mark_free_ahead_sets_only_the_target_cell(self):
        state = MapState(META)
        state.mark_free_ahead(0.0, 0.0, 0.0, 0.15, 0)
        self.assertTrue(state.certain_free_mask[5, 6])
        self.assertFalse(state.certain_free_mask[5, 5])
        self.assertFalse(state.certain_free_mask[5, 7])

    def _depth_map(self, depth, max_depth_m=0.35):
        return self._depth_map_grid(
            [depth], max_depth_m=max_depth_m, image_height=10.0)

    @staticmethod
    def _depth_map_grid(depths, width=1, image_width=10.0,
                        image_height=None, fx=5.0, cx=5.0, max_depth_m=1.0):
        height = len(depths) // width
        return {
            "width": width,
            "height": height,
            "image_width": image_width,
            "image_height": float(height if image_height is None
                                  else image_height),
            "fx": fx,
            "cx": cx,
            "depth": list(depths),
            "observed": [True] * len(depths),
            "max_depth_m": max_depth_m,
        }

    def test_depth_map_decays_probability_before_a_definite_hit(self):
        state = MapState(META)
        covered = state.apply_depth_map(
            (0.0, 0.0, 0.0), self._depth_map(0.25, max_depth_m=1.0))
        self.assertGreater(covered, 0)
        # Cell (5, 6) is hypot(0.15, 0.05) m from the robot.
        distance = math.hypot(0.15, 0.05)
        expected = probable_free_probability(distance, 1.0, 0.10)
        self.assertAlmostEqual(
            state.vision_free_prob[5, 6], expected, places=5)
        self.assertEqual(state.compose()[5, 6], round(100 * (1.0 - expected)))
        self.assertEqual(state.compose_sources()[5, 6], VISION_FREE)
        # The hit stays definite occupied with depth provenance.
        self.assertEqual(state.compose()[5, 7], OCCUPIED)
        self.assertEqual(state.compose_sources()[5, 7], DEPTH_ONLY)
        self.assertEqual(state.vision_free_prob[5, 7], 0.0)

    def test_farther_sample_on_same_ray_is_ignored_behind_near_hit(self):
        state = MapState(META)
        state.apply_depth_map(
            (0.0, 0.0, 0.0),
            self._depth_map_grid([0.25, 0.45], max_depth_m=1.0))

        self.assertEqual(state.compose()[5, 7], OCCUPIED)
        self.assertEqual(state.compose_sources()[5, 7], DEPTH_ONLY)
        self.assertGreater(state.vision_free_prob[5, 6], 0.0)
        # The farther sample must not describe the cell behind the near wall as
        # free, nor invent a second obstacle behind it.
        self.assertEqual(state.compose()[5, 8], UNKNOWN)
        self.assertEqual(state.vision_free_prob[5, 8], 0.0)
        self.assertEqual(state.compose()[5, 9], UNKNOWN)
        self.assertFalse(state.depth_mask[5, 9])

    def test_ir_obstacle_blocks_free_evidence_behind_it(self):
        state = MapState(META)
        state.mark_patch("ir_mask", 0.25, 0.0, 0)
        state.apply_depth_map(
            (0.0, 0.0, 0.0), self._depth_map(0.45, max_depth_m=1.0))

        self.assertEqual(state.compose()[5, 7], OCCUPIED)
        self.assertEqual(state.compose_sources()[5, 7], IR_ONLY)
        self.assertGreater(state.vision_free_prob[5, 6], 0.0)
        self.assertEqual(state.compose()[5, 8], UNKNOWN)
        self.assertEqual(state.vision_free_prob[5, 8], 0.0)
        self.assertFalse(state.depth_mask[5, 8])

    def test_frame_hit_from_another_ray_occludes_farther_ray(self):
        meta = dict(META, width=12, height=12,
                    origin_x=-0.6, origin_y=-0.6)
        state = MapState(meta)
        grid = self._depth_map_grid(
            [None] * 9, width=9, image_width=30.0, fx=15.0, cx=15.0,
            max_depth_m=1.0)
        grid["depth"][2] = 0.25  # near hit at cell (7, 8)
        grid["depth"][1] = 0.45  # farther ray whose path crosses (7, 8)

        state.apply_depth_map((0.0, 0.0, 0.0), grid)

        self.assertEqual(state.compose()[7, 8], OCCUPIED)
        self.assertEqual(state.compose_sources()[7, 8], DEPTH_ONLY)
        self.assertGreater(state.vision_free_prob[7, 7], 0.0)
        self.assertEqual(state.compose()[8, 9], UNKNOWN)
        self.assertEqual(state.vision_free_prob[8, 9], 0.0)
        self.assertEqual(state.compose()[9, 10], UNKNOWN)
        self.assertFalse(state.depth_mask[9, 10])

    def test_at_or_beyond_max_depth_never_creates_an_obstacle(self):
        for depth, configured_max in ((0.35, None), (0.45, None),
                                      (0.35, 1.0)):
            with self.subTest(depth=depth, configured_max=configured_max):
                state = MapState(META)
                kwargs = {} if configured_max is None else {
                    "max_depth_m": configured_max}
                state.apply_depth_map(
                    (0.0, 0.0, 0.0),
                    self._depth_map(depth, max_depth_m=0.35), **kwargs)

                # The boundary cell would be (5, 8) if the range were clamped
                # into a hit. It must stay unknown instead.
                self.assertEqual(state.compose()[5, 8], UNKNOWN)
                self.assertFalse(state.depth_mask[5, 8])
                self.assertEqual(state.vision_free_prob[5, 8], 0.0)
                # The ray still provides probabilistic free evidence before
                # the boundary.
                self.assertGreater(state.vision_free_prob[5, 6], 0.0)
                self.assertGreater(state.vision_free_prob[5, 7], 0.0)

    def test_configured_probability_floor_is_used(self):
        state = MapState(META)
        state.apply_depth_map(
            (0.0, 0.0, 0.0), self._depth_map(0.25, max_depth_m=1.0),
            vision_free_min_probability=0.9)
        distance = math.hypot(0.15, 0.05)
        expected = probable_free_probability(distance, 1.0, 0.9)
        self.assertAlmostEqual(state.vision_free_prob[5, 6], expected, places=5)
        self.assertGreaterEqual(state.vision_free_prob[5, 6], 0.9)
        self.assertEqual(state.compose()[5, 6], round(100 * (1.0 - expected)))

    def test_overlapping_depth_map_averages_recent_probability(self):
        state = MapState(META)
        state.apply_depth_map(
            (0.0, 0.0, 0.0), self._depth_map(0.25), now=0.0)
        before = state.compose().copy()
        state.apply_depth_map(
            (0.0, 0.0, 0.0), self._depth_map(0.25), now=1.0)
        np.testing.assert_array_equal(state.compose(), before)

    def test_depth_miss_leaves_every_cell_untouched(self):
        state = MapState(META)
        state.apply_depth_map(
            (0.0, 0.0, 0.0), self._depth_map(0.25), now=0.0)
        before = state.compose().copy()
        sources_before = state.compose_sources().copy()
        prob_before = state.vision_free_prob.copy()
        stamp_before = state.vision_free_stamp.copy()

        for now in (2.0, 20.0):
            state.apply_depth_map(
                (0.0, 0.0, 0.0), self._depth_map(None), now=now)
            np.testing.assert_array_equal(state.compose(), before)
            np.testing.assert_array_equal(
                state.compose_sources(), sources_before)
            np.testing.assert_allclose(
                state.vision_free_prob, prob_before, rtol=0, atol=1e-6,
                equal_nan=True)
            np.testing.assert_allclose(
                state.vision_free_stamp, stamp_before, rtol=0, atol=1e-6,
                equal_nan=True)
        self.assertTrue(state.depth_mask[5, 7])

    def test_depth_miss_does_not_invent_evidence_in_never_seen_cells(self):
        state = MapState(META)
        state.apply_depth_map((0.0, 0.0, 0.0), self._depth_map(None))
        self.assertEqual(state.compose()[5, 6], UNKNOWN)
        self.assertEqual(state.compose()[5, 7], UNKNOWN)
        self.assertEqual(state.compose_sources()[5, 7], SOURCE_NONE)

    def test_sensor_cells_are_never_erased_by_a_depth_miss(self):
        for mask_name in ("ir_mask", "vision_mask", "both_mask",
                          "toy_mask", "depth_mask"):
            with self.subTest(mask_name=mask_name):
                state = MapState(META)
                getattr(state, mask_name)[5, 7] = True
                before = state.compose().copy()
                sources_before = state.compose_sources().copy()
                state.apply_depth_map(
                    (0.0, 0.0, 0.0), self._depth_map(None), now=20.0)
                self.assertNotEqual(state.compose()[5, 7], UNKNOWN)
                np.testing.assert_array_equal(state.compose(), before)
                np.testing.assert_array_equal(
                    state.compose_sources(), sources_before)
                self.assertTrue(getattr(state, mask_name)[5, 7])

    def test_recent_depth_estimates_are_averaged(self):
        state = MapState(META)
        state.apply_depth_map(
            (0.0, 0.0, 0.0), self._depth_map(0.25, max_depth_m=0.35),
            now=0.0)
        first = float(state.vision_free_prob[5, 6])

        state.apply_depth_map(
            (0.0, 0.0, 0.0), self._depth_map(0.25, max_depth_m=1.0),
            now=2.0)
        distance = math.hypot(0.15, 0.05)
        new = probable_free_probability(distance, 1.0)
        self.assertAlmostEqual(
            state.vision_free_prob[5, 6],
            (new * new + first) / (new + 1.0), places=5)

    def test_farther_free_samples_have_lower_trust_weight(self):
        def influence(target, depth):
            state = MapState(META)
            state.vision_free_prob[target] = 0.9
            state.vision_free_stamp[target] = 100.0
            state.apply_depth_map(
                (0.0, 0.0, 0.0), self._depth_map(depth, max_depth_m=1.0),
                now=100.0)
            cell_x, _ = state.cell_center(*target)
            new = probable_free_probability(cell_x, 1.0, 0.10)
            result = float(state.vision_free_prob[target])
            # How much of the older estimate survives the new sample.
            return (result - new) / (0.9 - new), new

        near_influence, near_new = influence((5, 6), 0.25)
        far_influence, far_new = influence((5, 9), 0.75)
        self.assertGreater(near_new, far_new)
        self.assertLess(near_influence, far_influence)

    def test_nearer_occupied_neighbor_lowers_free_probability(self):
        def estimate(occupied_neighbor, neighbor_weight=1.0):
            state = MapState(META)
            state.vision_free_prob[5, 8] = 0.9
            state.vision_free_stamp[5, 8] = 100.0
            if occupied_neighbor:
                state.depth_mask[5, 7] = True
            state.apply_depth_map(
                (0.0, 0.0, 0.0),
                self._depth_map(0.45, max_depth_m=1.0),
                now=100.0,
                vision_free_neighbor_weight=neighbor_weight)
            return float(state.vision_free_prob[5, 8])

        plain = estimate(False)
        shadowed = estimate(True)
        disabled = estimate(True, neighbor_weight=0.0)
        self.assertAlmostEqual(disabled, plain, places=5)
        self.assertLess(shadowed, plain)
        new = probable_free_probability(math.hypot(0.35, 0.05), 1.0)
        self.assertAlmostEqual(
            shadowed, (new * new + 0.9) / (new + 2.0), places=5)

    def test_stale_depth_estimate_is_replaced(self):
        state = MapState(META)
        state.apply_depth_map(
            (0.0, 0.0, 0.0), self._depth_map(0.25, max_depth_m=0.35),
            now=0.0)
        first = float(state.vision_free_prob[5, 6])

        state.apply_depth_map(
            (0.0, 0.0, 0.0), self._depth_map(0.25, max_depth_m=1.0),
            now=20.0)
        distance = math.hypot(0.15, 0.05)
        new = probable_free_probability(distance, 1.0)
        self.assertLess(first, new)
        self.assertAlmostEqual(state.vision_free_prob[5, 6], new, places=5)

    def test_non_overlapping_depth_map_keeps_earlier_cells(self):
        state = MapState(META)
        state.apply_depth_map((0.0, 0.0, 0.0), self._depth_map(0.25))
        free_before = float(state.vision_free_prob[5, 6])
        covered = state.apply_depth_map(
            (0.0, 0.0, math.pi / 2.0), self._depth_map(0.25))
        self.assertGreater(covered, 0)
        self.assertTrue(state.depth_mask[5, 7])
        self.assertEqual(state.compose()[5, 7], OCCUPIED)
        self.assertAlmostEqual(state.vision_free_prob[5, 6], free_before)
        self.assertTrue(state.depth_mask[7, 5])

    def test_depth_obstacle_needs_consecutive_clear_rays(self):
        state = MapState(META)
        state.apply_depth_map(
            (0.0, 0.0, 0.0), self._depth_map(0.25, max_depth_m=1.0), now=0.0)
        self.assertTrue(state.depth_mask[5, 7])

        for expected_votes in (1, 2):
            state.apply_depth_map(
                (0.0, 0.0, 0.0), self._depth_map(0.45, max_depth_m=1.0),
                now=1.0)
            self.assertTrue(state.depth_mask[5, 7])
            self.assertEqual(state.compose()[5, 7], OCCUPIED)
            self.assertEqual(state.depth_clear_votes[5, 7], expected_votes)

        state.apply_depth_map(
            (0.0, 0.0, 0.0), self._depth_map(0.45, max_depth_m=1.0), now=2.0)
        self.assertFalse(state.depth_mask[5, 7])
        self.assertEqual(state.depth_clear_votes[5, 7], 0)
        self.assertTrue(np.isnan(state.depth_obstacle_x[5, 7]))
        self.assertTrue(np.isnan(state.depth_obstacle_range[5, 7]))
        self.assertGreater(state.vision_free_prob[5, 7], 0.0)
        self.assertEqual(state.compose_sources()[5, 7], VISION_FREE)

    def test_depth_hit_resets_pending_clear_votes(self):
        state = MapState(META)
        state.apply_depth_map(
            (0.0, 0.0, 0.0), self._depth_map(0.25, max_depth_m=1.0), now=0.0)
        state.apply_depth_map(
            (0.0, 0.0, 0.0), self._depth_map(0.45, max_depth_m=1.0), now=1.0)
        self.assertEqual(state.depth_clear_votes[5, 7], 1)

        state.apply_depth_map(
            (0.0, 0.0, 0.0), self._depth_map(0.25, max_depth_m=1.0), now=2.0)
        self.assertEqual(state.depth_clear_votes[5, 7], 0)
        self.assertTrue(state.depth_mask[5, 7])

        for _ in range(2):
            state.apply_depth_map(
                (0.0, 0.0, 0.0), self._depth_map(0.45, max_depth_m=1.0),
                now=3.0)
            self.assertTrue(state.depth_mask[5, 7])
        state.apply_depth_map(
            (0.0, 0.0, 0.0), self._depth_map(0.45, max_depth_m=1.0), now=4.0)
        self.assertFalse(state.depth_mask[5, 7])

    def test_closer_hit_from_same_pose_needs_extra_confirmation(self):
        state = MapState(META)
        state.apply_depth_map(
            (0.0, 0.0, 0.0),
            self._depth_map(0.45, max_depth_m=1.0), now=0.0)
        self.assertTrue(state.depth_mask[5, 9])

        # The robot has not moved, so a single nearer ghost is not enough to
        # replace the farther wall it already saw from here.
        state.apply_depth_map(
            (0.0, 0.0, 0.0),
            self._depth_map(0.25, max_depth_m=1.0), now=1.0)
        self.assertFalse(state.depth_mask[5, 7])
        self.assertEqual(state.depth_hit_votes[5, 7], 1)
        self.assertTrue(state.depth_mask[5, 9])

        state.apply_depth_map(
            (0.0, 0.0, 0.0),
            self._depth_map(0.25, max_depth_m=1.0), now=2.0)
        self.assertTrue(state.depth_mask[5, 7])
        self.assertEqual(state.compose_sources()[5, 7], DEPTH_ONLY)

    def test_closer_hit_after_robot_moves_is_trusted_immediately(self):
        state = MapState(META)
        state.apply_depth_map(
            (0.0, 0.0, 0.0),
            self._depth_map(0.45, max_depth_m=1.0), now=0.0)

        # A real move beyond the same-pose tolerance makes the new ray fresh
        # evidence rather than a contradiction of the old observation.
        state.apply_depth_map(
            (0.10, 0.0, 0.0),
            self._depth_map(0.25, max_depth_m=1.0), now=1.0)
        self.assertTrue(state.depth_mask[5, 9])
        self.assertTrue(state.depth_mask[5, 8])
        self.assertEqual(state.compose_sources()[5, 8], DEPTH_ONLY)

    def test_closer_hit_from_different_ray_is_not_distrusted(self):
        meta = dict(META, width=12, height=12,
                    origin_x=-0.6, origin_y=-0.6)
        state = MapState(meta)
        far_ray = self._depth_map_grid(
            [0.45, None, None], width=3, image_width=30.0,
            image_height=10.0, fx=15.0, cx=15.0, max_depth_m=1.0)
        center_ray = self._depth_map_grid(
            [None, 0.25, None], width=3, image_width=30.0,
            image_height=10.0, fx=15.0, cx=15.0, max_depth_m=1.0)

        state.apply_depth_map((0.0, 0.0, 0.0), far_ray, now=0.0)
        state.apply_depth_map((0.0, 0.0, 0.0), center_ray, now=1.0)

        # The old hit is off to the side, not farther down the new ray.
        self.assertTrue(state.depth_mask[6, 8])
        self.assertEqual(state.compose_sources()[6, 8], DEPTH_ONLY)

    def test_depth_map_never_downgrades_certain_free_cells(self):
        state = MapState(META)
        state.mark_free(5, 6)
        state.apply_depth_map((0.0, 0.0, 0.0), self._depth_map(0.25))
        self.assertTrue(state.certain_free_mask[5, 6])
        self.assertEqual(state.vision_free_prob[5, 6], 0.0)
        self.assertEqual(state.compose()[5, 6], FREE)
        self.assertEqual(state.compose_sources()[5, 6], SOURCE_NONE)

    def test_depth_map_does_not_overwrite_an_ir_hit(self):
        state = MapState(META)
        state.mark_patch("ir_mask", 0.25, 0.0, 0)
        state.apply_depth_map(
            (0.0, 0.0, 0.0), self._depth_map(0.25, max_depth_m=1.0))

        self.assertTrue(state.ir_mask[5, 7])
        self.assertFalse(state.depth_mask[5, 7])
        self.assertEqual(state.vision_free_prob[5, 7], 0.0)
        self.assertEqual(state.compose()[5, 7], OCCUPIED)
        self.assertEqual(state.compose_sources()[5, 7], IR_ONLY)

    def test_save_and_load_restore_the_exact_source_state(self):
        state = MapState(META)
        state.mark_traversed((1, 1), (1, 5))
        state.vision_free_prob[5, 6] = 0.65
        state.vision_free_stamp[5, 6] = 123.0
        state.mark_patch("vision_mask", 0.05, 0.05, 1)
        state.mark_patch("depth_mask", 0.05, 0.25, 1)
        state.record_toy(0.15, 0.05, radius=1)
        state.mark_ahead("ir_mask", 0.0, 0.0, 0.0, 0.25, 1)
        state.depth_hit_votes[5, 7] = 2
        state.depth_clear_votes[5, 8] = 1
        state.searched_mask[4, 4] = True

        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "maps" / "occupancy_map.npz"
            save_state(path, state.snapshot())
            self.assertTrue(path.exists())

            saved, reason = load_state(path, expected_meta=META)
            self.assertIsNone(reason)
            self.assertEqual(saved["version"], MAP_VERSION)
            with np.load(path) as raw:
                self.assertIn("certain_free_mask", raw)
                self.assertIn("vision_free_prob", raw)
                self.assertIn("vision_free_stamp", raw)
                self.assertIn("ir_obstacle_x", raw)
                self.assertIn("ir_obstacle_y", raw)
                self.assertIn("depth_hit_votes", raw)
                self.assertIn("depth_clear_votes", raw)
                self.assertIn("searched_mask", raw)
                self.assertNotIn("free_grid", raw)
            restored = MapState(META, state=saved)

        np.testing.assert_array_equal(
            restored.certain_free_mask, state.certain_free_mask)
        np.testing.assert_allclose(
            restored.vision_free_prob, state.vision_free_prob, rtol=0, atol=1e-6)
        np.testing.assert_allclose(
            restored.vision_free_stamp, state.vision_free_stamp,
            rtol=0, atol=1e-6, equal_nan=True)
        for name in ("ir_mask", "vision_mask", "both_mask", "toy_mask",
                     "depth_mask", "depth_hit_votes", "depth_clear_votes",
                     "searched_mask"):
            np.testing.assert_array_equal(
                getattr(restored, name), getattr(state, name))
        np.testing.assert_allclose(
            restored.ir_obstacle_yaw, state.ir_obstacle_yaw,
            rtol=0, atol=1e-6, equal_nan=True)
        np.testing.assert_allclose(
            restored.ir_obstacle_x, state.ir_obstacle_x,
            rtol=0, atol=1e-9, equal_nan=True)
        np.testing.assert_allclose(
            restored.ir_obstacle_y, state.ir_obstacle_y,
            rtol=0, atol=1e-9, equal_nan=True)
        np.testing.assert_array_equal(restored.compose(), state.compose())
        np.testing.assert_array_equal(
            restored.compose_sources(), state.compose_sources())
        np.testing.assert_array_equal(
            restored.compose_searched(), state.compose_searched())
        self.assertEqual(restored.toys, state.toys)

    def test_save_and_load_restore_depth_hit_pose(self):
        state = MapState(META)
        state.depth_mask[5, 9] = True
        state.depth_obstacle_x[5, 9] = 0.01
        state.depth_obstacle_y[5, 9] = -0.02
        state.depth_obstacle_yaw[5, 9] = 0.3
        state.depth_obstacle_range[5, 9] = 0.45

        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "occupancy_map.npz"
            save_state(path, state.snapshot())
            saved, reason = load_state(path, expected_meta=META)
            self.assertIsNone(reason)
            with np.load(path) as raw:
                for name in ("depth_obstacle_x", "depth_obstacle_y",
                             "depth_obstacle_yaw", "depth_obstacle_range"):
                    self.assertIn(name, raw)
            restored = MapState(META, state=saved)

        for name in ("depth_obstacle_x", "depth_obstacle_y",
                     "depth_obstacle_yaw", "depth_obstacle_range"):
            np.testing.assert_allclose(
                getattr(restored, name), getattr(state, name),
                rtol=0, atol=1e-9, equal_nan=True)


    def test_searched_mask_is_display_only_and_preserves_shading(self):
        state = MapState(META)
        state.vision_free_prob[5, 5] = 0.65
        state.vision_free_stamp[5, 5] = 1.0
        before = state.compose().copy()
        before_sources = state.compose_sources().copy()
        state.mark_searched_cells([(5, 5), (5, 6)])
        np.testing.assert_array_equal(state.compose(), before)
        np.testing.assert_array_equal(state.compose_sources(), before_sources)
        searched = state.compose_searched()
        self.assertEqual(searched[5, 5], 1)
        self.assertEqual(searched[5, 6], 1)

    def test_searched_mask_does_not_paint_obstacles_and_toy_clears_it(self):
        state = MapState(META)
        state.mark_patch("ir_mask", 0.25, 0.0, 0)
        state.mark_searched_cells([(5, 7)])
        self.assertFalse(state.searched_mask[5, 7])
        state.mark_searched_cells([(5, 6)])
        self.assertTrue(state.searched_mask[5, 6])
        state.record_toy(0.15, 0.05, radius=0)
        self.assertFalse(state.searched_mask[5, 6])

    def test_load_migrates_v3_map_without_searched_mask(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "occupancy_map.npz"
            state = MapState(META)
            state.mark_traversed((1, 1), (1, 3))
            state.vision_free_prob[5, 5] = 0.5
            save_state(path, state.snapshot())
            with np.load(path) as raw:
                payload = dict(raw)
            payload.pop("searched_mask", None)
            payload["version"] = np.array([3], dtype=np.int64)
            np.savez_compressed(path, **payload)
            saved, reason = load_state(path, expected_meta=META)
        self.assertIsNone(reason)
        restored = MapState(META, state=saved)
        self.assertFalse(restored.searched_mask.any())
        np.testing.assert_array_equal(restored.compose(), state.compose())

    def test_depth_map_marks_searched_only_for_observed_free_cells(self):
        state = MapState(META)
        decoded = {
            "width": 1, "height": 1, "image_width": 10.0, "image_height": 10.0,
            "fx": 5.0, "cx": 5.0, "depth": [0.25], "observed": [True],
            "max_depth_m": 0.35,
        }
        covered = state.apply_depth_map(
            (0.0, 0.0, 0.0), decoded, mark_searched=True)
        self.assertGreater(covered, 0)
        free_cell = state.world_to_cell(0.12, 0.0)
        hit_cell = state.world_to_cell(0.25, 0.0)
        self.assertTrue(state.searched_mask[free_cell[0], free_cell[1]])
        self.assertFalse(state.searched_mask[hit_cell[0], hit_cell[1]])
    def test_saved_map_keeps_ir_pose_for_later_revisit_clear(self):
        state = MapState(META)
        state.mark_ahead("ir_mask", 0.0, 0.0, 0.0, 0.25, 1)
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "occupancy_map.npz"
            save_state(path, state.snapshot())
            saved, reason = load_state(path, expected_meta=META)
        self.assertIsNone(reason)
        restored = MapState(META, state=saved)

        self.assertAlmostEqual(restored.ir_obstacle_yaw[5, 7], 0.0, places=5)
        self.assertAlmostEqual(restored.ir_obstacle_x[5, 7], 0.0, places=5)
        self.assertAlmostEqual(restored.ir_obstacle_y[5, 7], 0.0, places=5)
        turned = math.radians(20.0)
        restored.mark_free_ahead(0.0, 0.0, turned, 0.25, 2,
                                 ir_yaw=turned,
                                 ir_yaw_tolerance=math.radians(10.0),
                                 robot_pose=(0.0, 0.0, turned),
                                 ir_revisit_position_tolerance=0.3,
                                 ir_clear_radius=0.4)
        self.assertEqual(restored.compose_sources()[5, 7], IR_ONLY)

        restored.mark_free_ahead(0.0, 0.0, 0.0, 0.25, 2,
                                 ir_yaw=0.0,
                                 ir_yaw_tolerance=math.radians(10.0),
                                 robot_pose=(0.0, 0.0, 0.0),
                                 ir_revisit_position_tolerance=0.3,
                                 ir_clear_radius=0.4)
        self.assertEqual(restored.compose_sources()[5, 7], SOURCE_NONE)

    def test_load_rejects_a_map_with_different_geometry(self):
        state = MapState(META)
        state.mark_free(5, 5)
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "occupancy_map.npz"
            save_state(path, state.snapshot())
            changed = dict(META, resolution=0.2)
            saved, reason = load_state(path, expected_meta=changed)
        self.assertIsNone(saved)
        self.assertIn("does not match", reason)

    def test_load_migrates_v2_map_and_ignores_depth_free_mask(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "occupancy_map.npz"
            free_grid = np.full((10, 10), IR_ONLY, dtype=np.int8)
            free_grid[5, 5] = FREE
            free_grid[5, 6] = UNKNOWN
            ir_mask = np.zeros((10, 10), dtype=bool)
            ir_mask[5, 7] = True
            depth_mask = np.zeros((10, 10), dtype=bool)
            depth_mask[5, 7] = True
            depth_free_mask = np.zeros((10, 10), dtype=bool)
            depth_free_mask[5, 6] = True
            np.savez_compressed(
                path,
                version=np.array([2], dtype=np.int64),
                saved_at=np.array([0.0]),
                resolution=np.array([META["resolution"]]),
                width=np.array([META["width"]]),
                height=np.array([META["height"]]),
                origin_x=np.array([META["origin_x"]]),
                origin_y=np.array([META["origin_y"]]),
                free_grid=free_grid,
                ir_mask=ir_mask,
                vision_mask=np.zeros((10, 10), dtype=bool),
                both_mask=np.zeros((10, 10), dtype=bool),
                toy_mask=np.zeros((10, 10), dtype=bool),
                depth_mask=depth_mask,
                depth_free_mask=depth_free_mask,
                toys=np.empty((0, 2)),
            )
            saved, reason = load_state(path, expected_meta=META)
        self.assertIsNone(reason)
        restored = MapState(META, state=saved)
        self.assertTrue(restored.certain_free_mask[5, 5])
        self.assertEqual(restored.compose()[5, 5], FREE)
        self.assertEqual(restored.compose()[5, 6], UNKNOWN)
        self.assertFalse(restored.vision_free_prob.any())
        self.assertEqual(restored.compose()[5, 7], OCCUPIED)
        self.assertEqual(restored.compose_sources()[5, 7], IR_ONLY)

    def test_load_accepts_v1_map_without_depth_masks(self):
        state = MapState(META)
        state.mark_free(5, 5)
        state.mark_patch("ir_mask", 0.25, 0.05, 0)
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "occupancy_map.npz"
            old_grid = np.where(state.ir_mask, IR_ONLY, UNKNOWN).astype(np.int8)
            old_grid[5, 5] = FREE
            np.savez_compressed(
                path,
                version=np.array([1], dtype=np.int64),
                saved_at=np.array([0.0]),
                resolution=np.array([META["resolution"]]),
                width=np.array([META["width"]]),
                height=np.array([META["height"]]),
                origin_x=np.array([META["origin_x"]]),
                origin_y=np.array([META["origin_y"]]),
                free_grid=old_grid,
                ir_mask=state.ir_mask,
                vision_mask=state.vision_mask,
                both_mask=state.both_mask,
                toy_mask=state.toy_mask,
                toys=np.empty((0, 2)),
            )
            saved, reason = load_state(path, expected_meta=META)
        self.assertIsNone(reason)
        restored = MapState(META, state=saved)
        self.assertTrue(restored.certain_free_mask[5, 5])
        self.assertFalse(restored.depth_mask.any())
        self.assertEqual(restored.compose_sources()[5, 7], IR_ONLY)

    def test_save_overwrites_the_previous_snapshot(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "occupancy_map.npz"
            first = MapState(META)
            first.record_toy(0.05, 0.05)
            save_state(path, first.snapshot())

            second = MapState(META)
            second.record_toy(0.15, 0.05)
            second.record_toy(0.25, 0.05)
            save_state(path, second.snapshot())

            saved, reason = load_state(path, expected_meta=META)
        self.assertIsNone(reason)
        self.assertEqual(saved["toys"], [(0.15, 0.05), (0.25, 0.05)])

    def test_missing_map_returns_a_reason(self):
        with tempfile.TemporaryDirectory() as directory:
            saved, reason = load_state(Path(directory) / "missing.npz")
        self.assertIsNone(saved)
        self.assertIn("no saved map", reason)

    def test_reset_state_deletes_saved_map_and_stale_temporary(self):
        state = MapState(META)
        state.mark_free(5, 5)
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "occupancy_map.npz"
            temporary = path.with_name(path.name + ".tmp")
            save_state(path, state.snapshot())
            temporary.write_bytes(b"stale")
            self.assertTrue(path.exists())
            self.assertTrue(temporary.exists())

            self.assertEqual(reset_state(path), 2)
            self.assertFalse(path.exists())
            self.assertFalse(temporary.exists())

    def test_reset_state_is_safe_when_no_map_exists(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "missing.npz"
            self.assertEqual(reset_state(path), 0)
        self.assertEqual(reset_state(""), 0)

    def test_reset_then_load_starts_fresh(self):
        state = MapState(META)
        state.record_toy(0.05, 0.05)
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "occupancy_map.npz"
            save_state(path, state.snapshot())
            reset_state(path)
            saved, reason = load_state(path, expected_meta=META)
        self.assertIsNone(saved)
        self.assertIn("no saved map", reason)

    def test_as_bool_understands_ros_launch_strings(self):
        self.assertTrue(as_bool("true"))
        self.assertTrue(as_bool("TRUE"))
        self.assertTrue(as_bool("yes"))
        self.assertTrue(as_bool("1"))
        self.assertFalse(as_bool("false"))
        self.assertFalse(as_bool("False"))
        self.assertFalse(as_bool("no"))
        self.assertFalse(as_bool("0"))
        self.assertFalse(as_bool(""))


if __name__ == "__main__":
    unittest.main()
