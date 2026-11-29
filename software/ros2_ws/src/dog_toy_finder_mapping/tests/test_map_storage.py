"""Pure-Python tests for occupancy-map updates and persistent storage."""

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
    TOY,
    UNKNOWN,
    VISION_ONLY,
    MapState,
    as_bool,
    load_state,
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
    def test_driven_cells_and_sensor_masks_change_the_published_map(self):
        state = MapState(META)
        self.assertEqual(state.compose()[5, 5], UNKNOWN)

        state.mark_free(5, 5)
        self.assertEqual(state.compose()[5, 5], FREE)

        state.mark_patch("ir_mask", 0.05, 0.05, 0)
        self.assertEqual(state.compose()[5, 5], IR_ONLY)

        state.mark_patch("vision_mask", 0.05, 0.05, 0)
        self.assertEqual(state.compose()[5, 5], BOTH)

        state.mark_patch("both_mask", 0.05, 0.05, 0)
        self.assertEqual(state.compose()[5, 5], BOTH)

        state.record_toy(0.05, 0.05, radius=0)
        self.assertEqual(state.compose()[5, 5], TOY)
        self.assertEqual(state.toys, [(0.05, 0.05)])

    def test_mark_free_clears_obstacles_but_keeps_toy_memory(self):
        state = MapState(META)
        state.mark_patch("ir_mask", 0.05, 0.05, 0)
        state.mark_patch("vision_mask", 0.05, 0.05, 0)
        state.record_toy(0.05, 0.05, radius=0)

        state.mark_free(5, 5)
        self.assertEqual(state.free_grid[5, 5], FREE)
        self.assertFalse(state.ir_mask[5, 5])
        self.assertFalse(state.vision_mask[5, 5])
        self.assertTrue(state.toy_mask[5, 5])
        self.assertEqual(state.compose()[5, 5], TOY)

    def test_traversal_fills_cells_between_poses(self):
        state = MapState(META)
        state.mark_traversed((1, 1), (1, 5))
        data = state.compose()
        for col in range(1, 6):
            self.assertEqual(data[1, col], FREE)
        self.assertEqual(data[1, 0], UNKNOWN)
        self.assertEqual(data[1, 6], UNKNOWN)

    def test_mark_ahead_places_obstacle_in_front_of_robot(self):
        state = MapState(META)
        state.mark_ahead("ir_mask", 0.0, 0.0, 0.0, 0.25, 1)
        self.assertTrue(state.ir_mask[5, 7])
        self.assertTrue(state.ir_mask[4, 7])
        self.assertTrue(state.ir_mask[5, 6])
        self.assertFalse(state.ir_mask[5, 5])

    def _depth_map(self, depth, max_depth_m=0.35):
        return {
            "width": 1,
            "height": 1,
            "image_width": 10.0,
            "image_height": 10.0,
            "fx": 5.0,
            "cx": 5.0,
            "depth": [depth],
            "observed": [True],
            "max_depth_m": max_depth_m,
        }

    def test_depth_map_marks_free_and_occupied_cells(self):
        state = MapState(META)
        covered = state.apply_depth_map((0.0, 0.0, 0.0), self._depth_map(0.25))
        self.assertGreater(covered, 0)
        self.assertTrue(state.depth_free_mask[5, 6])
        self.assertTrue(state.depth_mask[5, 7])
        self.assertEqual(state.compose()[5, 6], FREE)
        self.assertEqual(state.compose()[5, 7], DEPTH_ONLY)

    def test_overlapping_depth_map_replaces_old_cells_instead_of_stacking(self):
        state = MapState(META)
        state.apply_depth_map((0.0, 0.0, 0.0), self._depth_map(0.25))
        before = state.compose().copy()
        state.apply_depth_map((0.0, 0.0, 0.0), self._depth_map(0.25))
        np.testing.assert_array_equal(state.compose(), before)

        # An overlapping scan with no reliable depth clears the stale cell.
        state.apply_depth_map((0.0, 0.0, 0.0), self._depth_map(None))
        self.assertFalse(state.depth_mask[5, 7])
        self.assertFalse(state.depth_free_mask[5, 6])

    def test_non_overlapping_depth_map_keeps_earlier_cells(self):
        state = MapState(META)
        state.apply_depth_map((0.0, 0.0, 0.0), self._depth_map(0.25))
        state.apply_depth_map(
            (0.0, 0.0, math.pi / 2.0), self._depth_map(None))
        self.assertTrue(state.depth_mask[5, 7])

    def test_save_and_load_restore_the_exact_source_state(self):
        state = MapState(META)
        state.mark_traversed((1, 1), (1, 5))
        state.mark_patch("vision_mask", 0.05, 0.05, 1)
        state.mark_patch("depth_mask", 0.05, 0.25, 1)
        state.record_toy(0.15, 0.05, radius=1)

        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "maps" / "occupancy_map.npz"
            save_state(path, state.snapshot())
            self.assertTrue(path.exists())

            saved, reason = load_state(path, expected_meta=META)
            self.assertIsNone(reason)
            restored = MapState(META, state=saved)

        np.testing.assert_array_equal(restored.free_grid, state.free_grid)
        np.testing.assert_array_equal(restored.ir_mask, state.ir_mask)
        np.testing.assert_array_equal(restored.vision_mask, state.vision_mask)
        np.testing.assert_array_equal(restored.both_mask, state.both_mask)
        np.testing.assert_array_equal(restored.toy_mask, state.toy_mask)
        np.testing.assert_array_equal(restored.depth_mask, state.depth_mask)
        np.testing.assert_array_equal(
            restored.depth_free_mask, state.depth_free_mask)
        np.testing.assert_array_equal(restored.compose(), state.compose())
        self.assertEqual(restored.toys, state.toys)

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

    def test_load_accepts_legacy_map_without_depth_masks(self):
        state = MapState(META)
        state.mark_patch("ir_mask", 0.05, 0.05, 0)
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "occupancy_map.npz"
            np.savez_compressed(
                path,
                version=np.array([1], dtype=np.int64),
                saved_at=np.array([0.0]),
                resolution=np.array([META["resolution"]]),
                width=np.array([META["width"]]),
                height=np.array([META["height"]]),
                origin_x=np.array([META["origin_x"]]),
                origin_y=np.array([META["origin_y"]]),
                free_grid=state.free_grid,
                ir_mask=state.ir_mask,
                vision_mask=state.vision_mask,
                both_mask=state.both_mask,
                toy_mask=state.toy_mask,
                toys=np.empty((0, 2)),
            )
            saved, reason = load_state(path, expected_meta=META)
        self.assertIsNone(reason)
        restored = MapState(META, state=saved)
        self.assertFalse(restored.depth_mask.any())
        self.assertFalse(restored.depth_free_mask.any())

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
