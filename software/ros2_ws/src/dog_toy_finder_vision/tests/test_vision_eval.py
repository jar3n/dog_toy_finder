"""Tests for offline replay of saved rectified stereo captures."""

import contextlib
import io
import json
import os
import random
import shutil
import signal
import sys
import tempfile
import unittest
from unittest import mock

import numpy as np
from PIL import Image

SRC_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, SRC_ROOT)

from dog_toy_finder_vision import depth_client  # noqa: E402
from dog_toy_finder_vision import vision_config  # noqa: E402
from dog_toy_finder_vision import vision_eval  # noqa: E402
from dog_toy_finder_vision import vision_overlay  # noqa: E402
from dog_toy_finder_vision import vision_pipelines  # noqa: E402
from dog_toy_finder_vision import yolo_client  # noqa: E402
try:  # installed ROS workspace vs. plain source checkout
    from dog_toy_finder_data import llm_trials  # noqa: E402
except ImportError:  # pragma: no cover - host-side fallback
    import llm_trials  # noqa: E402

_REAL_CONFIGURE_PIPELINE = vision_eval._configure_pipeline
_REAL_UNLOAD_PIPELINE = vision_eval._unload_pipeline
_REAL_BEGIN_RESOURCE_METRICS = vision_eval._begin_resource_metrics
_REAL_FINISH_RESOURCE_METRICS = vision_eval._finish_resource_metrics
_REAL_NEW_EVAL_RUN_DIR = vision_config.new_eval_run_dir

REPO_ROOT = os.path.abspath(os.path.join(SRC_ROOT, "..", "..", "..", ".."))
BLACK_BOTTLE_PILOT_ROOT = os.path.join(
    REPO_ROOT, "data", "vision", "pilot_captures")
BLACK_BOTTLE_RUNS = ("pilot_black_bottle", "pilot_black_bottle_lights_on")
BLACK_BOTTLE_CAPTURES_PRESENT = all(
    os.path.isdir(os.path.join(BLACK_BOTTLE_PILOT_ROOT, run_id))
    for run_id in BLACK_BOTTLE_RUNS)


def _detection(u, v, label):
    width = 12
    return {"label": label, "confidence": 0.95, "u": float(u), "v": float(v),
            "width_px": width, "height_px": width,
            "bbox_px": [u - width / 2, v - width / 2,
                        u + width / 2, v + width / 2]}


class FakeClient:
    """Stand-in for the host detector service using the saved red disc."""

    def __init__(self):
        self.calls = []

    def __call__(self, left_jpeg, right_jpeg, classes, config):
        self.calls.append((left_jpeg, right_jpeg, list(classes)))
        found = []
        for jpeg in (left_jpeg, right_jpeg):
            image = np.asarray(Image.open(io.BytesIO(jpeg)).convert("RGB"))
            mask = ((image[:, :, 0] > 200) & (image[:, :, 1] < 80)
                    & (image[:, :, 2] < 80))
            ys, xs = np.nonzero(mask)
            if len(xs) == 0:
                found.append([])
            else:
                found.append([_detection(xs.mean(), ys.mean(), classes[0])])
        return found[0], found[1], "fake-world"


def _fake_detect_both(left_jpeg, right_jpeg, classes, config):
    left, right, _ = FakeClient()(
        left_jpeg, right_jpeg, classes, config)
    return left, right, "fake-world"


def _fake_detect_one(jpeg, classes, config):
    detections, _, _ = FakeClient()(jpeg, jpeg, classes, config)
    for entry in detections:
        entry["center_source"] = "box_center"
        entry["mask_area_px"] = 0
        entry["depth_sample_pixels"] = []
    return detections, "fake-world"


def _fake_sample_depth(left_jpeg, right_jpeg, spec, config):
    fx = vision_config.eye_intrinsics(config, "left")["fx"]
    baseline = float(config["camera"]["baseline_m"])
    return {
        "model": "fake-stereo", "depth_m": fx * baseline / 20.0,
        "disparity_px": 20.0, "sample_source": spec["sample_source"],
        "sample_count": 49, "valid_count": 49,
    }


class OfflineEvalTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.config = vision_config.load_config()
        # Most tests exercise one model per pipeline; the full matrix gets its
        # own tests that restore the real backend lists.
        for name, value in (("DETECTOR_BACKENDS", ("yolo_world",)),
                            ("DEPTH_BACKENDS", ("lite_any_stereo",))):
            backend_patch = mock.patch.object(vision_config, name, value)
            backend_patch.start()
            self.addCleanup(backend_patch.stop)
        # Offline replay mechanics are tested with coincident rectified
        # principal points. The principal-point disparity correction itself is
        # covered in test_vision_config, test_open_vocab_stereo, and
        # test_dense_stereo; keeping it out of the synthetic JPEGs avoids
        # sub-pixel compression bias in the expected distance.
        self.config["camera"]["right"]["cx"] = \
            self.config["camera"]["left"]["cx"]
        self.config_path = os.path.join(self.temp.name, "test_config.json")
        with open(self.config_path, "w") as handle:
            json.dump(self.config, handle)
        # Offline replay tests inject fake model calls, so keep evaluator tests
        # from contacting real host services when the evaluator configures and
        # tears down models around each pipeline.
        configure_patch = mock.patch.object(
            vision_eval, "_configure_pipeline", return_value=None)
        self.configure_mock = configure_patch.start()
        self.addCleanup(configure_patch.stop)
        unload_patch = mock.patch.object(
            vision_eval, "_unload_pipeline",
            return_value={"detector": {"ok": True, "unloaded": False}})
        self.unload_mock = unload_patch.start()
        self.addCleanup(unload_patch.stop)
        # Resource metrics come from running host processes. Offline tests use
        # injected model calls, so stub the HTTP sampling around each run.
        begin_metrics_patch = mock.patch.object(
            vision_eval, "_begin_resource_metrics",
            return_value={"sampling": {}, "processes": {}})
        begin_metrics_patch.start()
        self.addCleanup(begin_metrics_patch.stop)
        finish_metrics_patch = mock.patch.object(
            vision_eval, "_finish_resource_metrics",
            side_effect=lambda pipeline, config, result: result)
        finish_metrics_patch.start()
        self.addCleanup(finish_metrics_patch.stop)
        # Keep evaluator output in the temp dir for most cases; dedicated tests
        # below exercise the real fresh-directory helper.
        run_dir_patch = mock.patch.object(
            vision_config, "new_eval_run_dir",
            side_effect=lambda *args, **kwargs: self.temp.name)
        run_dir_patch.start()
        self.addCleanup(run_dir_patch.stop)
        self.root = os.path.join(self.temp.name, "captures")
        self.capture_dir = os.path.join(self.root, "run1", "cap1")
        os.makedirs(self.capture_dir)

    def _write_synthetic_pair(self, center_x=90, disparity=20, visible=True):
        config = self.config
        width = int(config["camera"]["width"])
        height = int(config["camera"]["height"])
        left = np.full((height, width, 3), 210, dtype=np.uint8)
        right = np.full((height, width, 3), 210, dtype=np.uint8)
        yy, xx = np.ogrid[:height, :width]
        radius = 6
        if visible:
            # ``disparity`` is the rectified value; the saved right image must
            # include the principal-point offset that the pipeline subtracts.
            raw_disparity = disparity + vision_config.stereo_disparity_offset_px(
                config)
            left[(xx - center_x) ** 2 + (yy - 120) ** 2 <= radius ** 2] = \
                [255, 0, 0]
            right[((xx - (center_x - raw_disparity)) ** 2
                   + (yy - 120) ** 2) <= radius ** 2] = [255, 0, 0]
        for eye, image in (("left", left), ("right", right)):
            Image.fromarray(image).save(
                os.path.join(self.capture_dir, "%s.jpg" % eye))
        fx = vision_config.eye_intrinsics(config, "left")["fx"]
        baseline_m = float(config["camera"]["baseline_m"])
        expected_distance = fx * baseline_m / disparity
        truth = {
            "target_visible": visible,
            "lateral_bearing_deg": vision_config.lateral_bearing_deg(
                center_x, config) if visible else 0.0,
            "center_offset_m": vision_config.center_offset_m(
                center_x, expected_distance, config, width) if visible else 0.0,
            "distance_m": expected_distance if visible else 0.0,
            "obstacle_ahead": "none",
        }
        meta = {
            "kind": "vision_capture",
            "capture_id": "cap1",
            "run_id": "run1",
            "target": "red ball",
            "ground_truth": truth,
        }
        with open(os.path.join(self.capture_dir, "meta.json"), "w") as handle:
            json.dump(meta, handle)

    def _write_multi_object_meta(self, path=None):
        """Add two additional objects with operator-measured ground truth."""
        path = path or os.path.join(self.capture_dir, "meta.json")
        with open(path) as handle:
            meta = json.load(handle)
        meta["ground_truth"]["additional_objects"] = [
            {
                "label": "blue cube",
                "distance_m": 0.95,
                "center_offset_m": -0.10,
                "lateral_bearing_deg": -6.01,
            },
            "yellow duck",  # legacy bare-label entry
        ]
        with open(path, "w") as handle:
            json.dump(meta, handle)
        return meta

    def _add_capture(self, capture_id, run_id="run1"):
        """Copy the synthetic pair into another complete capture directory."""
        destination = os.path.join(self.root, run_id, capture_id)
        os.makedirs(destination, exist_ok=True)
        for name in ("left.jpg", "right.jpg", "meta.json"):
            shutil.copyfile(os.path.join(self.capture_dir, name),
                            os.path.join(destination, name))
        meta_path = os.path.join(destination, "meta.json")
        with open(meta_path) as handle:
            meta = json.load(handle)
        meta["capture_id"] = capture_id
        meta["run_id"] = run_id
        with open(meta_path, "w") as handle:
            json.dump(meta, handle)
        return destination

    def _write_multi_shot_scene(self, capture_id="scene1", shot_count=3,
                                run_id="run1"):
        """Copy the synthetic pair into a numbered multi-shot scene."""
        scene_dir = os.path.join(self.root, run_id, capture_id)
        os.makedirs(scene_dir, exist_ok=True)
        with open(os.path.join(self.capture_dir, "meta.json")) as handle:
            base_meta = json.load(handle)
        scene_meta = dict(base_meta, capture_id=capture_id, scene_id=capture_id,
                          run_id=run_id, shot_count=shot_count)
        with open(os.path.join(scene_dir, "scene.json"), "w") as handle:
            json.dump(scene_meta, handle)
        shot_dirs = []
        for index in range(1, shot_count + 1):
            shot_dir = os.path.join(scene_dir, "shot_%02d" % index)
            os.makedirs(shot_dir, exist_ok=True)
            for name in ("left.jpg", "right.jpg"):
                shutil.copyfile(os.path.join(self.capture_dir, name),
                                os.path.join(shot_dir, name))
            meta = dict(scene_meta, shot_index=index)
            with open(os.path.join(shot_dir, "meta.json"), "w") as handle:
                json.dump(meta, handle)
            shot_dirs.append(shot_dir)
        return scene_dir, shot_dirs

    def test_iter_captures_finds_all_shots_in_a_scene(self):
        self._write_synthetic_pair()
        scene_dir, shot_dirs = self._write_multi_shot_scene()
        found = list(vision_eval.iter_captures(self.root))
        self.assertEqual(found, sorted([self.capture_dir] + shot_dirs))
        self.assertEqual(list(vision_eval.iter_captures(
            self.root, capture=scene_dir)), shot_dirs)
        self.assertEqual(vision_eval._capture_root(scene_dir), self.root)
        self.assertEqual(vision_eval._capture_root(shot_dirs[0]), self.root)

    def test_iter_captures_filters_nested_shots_by_recorded_run_id(self):
        self._write_synthetic_pair()
        _, run1_shots = self._write_multi_shot_scene("scene_run1", 2, "run1")
        _, run2_shots = self._write_multi_shot_scene("scene_run2", 2, "run2")
        found = list(vision_eval.iter_captures(self.root, run_id="run1"))
        self.assertIn(self.capture_dir, found)
        for path in run1_shots:
            self.assertIn(path, found)
        for path in run2_shots:
            self.assertNotIn(path, found)

    def test_evaluate_capture_gives_each_shot_a_unique_pairing_id(self):
        self._write_synthetic_pair()
        _, shot_dirs = self._write_multi_shot_scene()
        result, meta = vision_eval.evaluate_capture(
            shot_dirs[1], self.config, "triangulation", client=FakeClient())
        self.assertEqual(result["id"], "scene1_shot_02")
        self.assertEqual(result["scene_id"], "scene1")
        self.assertEqual(result["shot_index"], 2)
        self.assertEqual(result["shot_count"], 3)
        self.assertEqual(result["image"],
                         os.path.join("run1", "scene1", "shot_02", "left.jpg"))
        self.assertEqual(result["capture_dir"], shot_dirs[1])
        self.assertEqual(meta["shot_index"], 2)

    def test_scene_objects_includes_primary_and_each_additional_object(self):
        meta = {
            "target": "red ball",
            "ground_truth": {
                "target_visible": False,
                "distance_m": 0.0,
                "obstacle_ahead": "chair",
                "notes": "occluded primary",
                "additional_objects": [
                    {"label": "blue cube", "distance_m": 0.95},
                    "yellow duck",
                ],
            },
        }
        objects = vision_eval.scene_objects(meta)
        self.assertEqual(
            [obj["object_id"] for obj in objects],
            ["primary", "additional_01", "additional_02"])
        self.assertEqual(
            [obj["target"] for obj in objects],
            ["red ball", "blue cube", "yellow duck"])
        self.assertFalse(objects[0]["ground_truth"]["target_visible"])
        self.assertEqual(objects[1]["ground_truth"]["distance_m"], 0.95)
        self.assertTrue(objects[1]["ground_truth"]["target_visible"])
        self.assertEqual(objects[1]["ground_truth"]["obstacle_ahead"], "chair")
        self.assertEqual(objects[1]["ground_truth"]["notes"], "occluded primary")
        self.assertTrue(objects[2]["ground_truth"]["target_visible"])

    def test_evaluate_capture_runs_pipeline_for_every_object(self):
        self._write_synthetic_pair()
        self._write_multi_object_meta()
        client = FakeClient()
        result, meta = vision_eval.evaluate_capture(
            self.capture_dir, self.config, "triangulation", client=client)

        self.assertEqual([obj["id"] for obj in result["objects"]], [
            "cap1", "cap1__additional_01", "cap1__additional_02"])
        self.assertEqual([obj["target"] for obj in result["objects"]], [
            "red ball", "blue cube", "yellow duck"])
        self.assertEqual([call[2] for call in client.calls], [
            ["red ball"], ["blue cube"], ["yellow duck"]])
        self.assertEqual(len(result["results"]), 3)
        self.assertEqual(result["models"], ["fake-world"])
        self.assertEqual(
            result["objects"][1]["ground_truth"]["distance_m"], 0.95)
        self.assertTrue(
            result["objects"][2]["ground_truth"]["target_visible"])

    def test_main_scores_every_object_in_multi_object_scene(self):
        self._write_synthetic_pair()
        self._write_multi_object_meta()
        original = vision_eval.evaluate_capture

        def evaluate_with_fake_client(path, config, pipeline=None, client=None,
                                      depth_client=None):
            return original(path, config, pipeline, FakeClient())

        csv_path = os.path.join(self.temp.name, "multi_object.csv")
        results_path = os.path.join(self.temp.name, "multi_object.jsonl")
        summary_path = os.path.join(self.temp.name, "multi_object_summary.json")
        with mock.patch.object(vision_eval, "evaluate_capture",
                               evaluate_with_fake_client), \
             contextlib.redirect_stdout(io.StringIO()):
            code = vision_eval.main([
                "--config", self.config_path, "--captures-dir", self.root,
                "--pipeline", "triangulation", "--output-csv", csv_path,
                "--results-json", results_path, "--summary-json", summary_path])
        self.assertEqual(code, 0)

        rows, fields = llm_trials.read_csv(csv_path)
        self.assertEqual(len(rows), 3)
        self.assertEqual({row["ask_id"] for row in rows}, {
            "cap1", "cap1__additional_01", "cap1__additional_02"})
        self.assertEqual({row["target"] for row in rows}, {
            "red ball", "blue cube", "yellow duck"})
        self.assertEqual(len({row["trial_id"] for row in rows}), 3)
        # The CSV schema stays stable; object identity lives in ask_id.
        self.assertNotIn("object_id", fields)
        by_target = {row["target"]: row for row in rows}
        self.assertAlmostEqual(
            float(by_target["blue cube"]["gt_distance_m"]), 0.95)
        self.assertEqual(
            str(by_target["yellow duck"]["gt_target_visible"]).lower(), "true")

        with open(results_path) as handle:
            results = [json.loads(line) for line in handle]
        self.assertEqual(len(results), 1)
        self.assertEqual(len(results[0]["objects"]), 3)

        with open(summary_path) as handle:
            summary = json.load(handle)
        self.assertEqual(summary["shots"], 1)
        self.assertEqual(summary["objects"], 3)
        self.assertEqual(summary["objects_per_scene"], {"cap1": 3})
        self.assertEqual(summary["rows"], 3)

    def test_main_writes_one_row_per_shot_and_records_scene_counts(self):
        self._write_synthetic_pair()
        _, shot_dirs = self._write_multi_shot_scene()
        shutil.rmtree(self.capture_dir)
        original = vision_eval.evaluate_capture

        def evaluate_with_fake_client(path, config, pipeline=None, client=None,
                                      depth_client=None):
            return original(path, config, pipeline, FakeClient())

        csv_path = os.path.join(self.temp.name, "multi_shot.csv")
        results_path = os.path.join(self.temp.name, "multi_shot.jsonl")
        summary_path = os.path.join(self.temp.name, "multi_shot_summary.json")
        with mock.patch.object(vision_eval, "evaluate_capture",
                               evaluate_with_fake_client), \
             contextlib.redirect_stdout(io.StringIO()):
            code = vision_eval.main([
                "--config", self.config_path, "--captures-dir", self.root, "--pipeline", "triangulation",
                "--seed", "42", "--output-csv", csv_path,
                "--results-json", results_path, "--summary-json", summary_path])
        self.assertEqual(code, 0)

        rows, _ = llm_trials.read_csv(csv_path)
        self.assertEqual(len(rows), 3)
        self.assertEqual({row["ask_id"] for row in rows}, {
            "scene1_shot_01", "scene1_shot_02", "scene1_shot_03"})
        self.assertEqual(len({row["trial_id"] for row in rows}), 3)
        for row in rows:
            self.assertTrue(row["visible_correct"])
            self.assertAlmostEqual(float(row["distance_error_m"]), 0.0, delta=0.01)

        with open(results_path) as handle:
            results = [json.loads(line) for line in handle]
        self.assertEqual(len(results), 3)
        self.assertEqual(len({result["id"] for result in results}), 3)

        with open(summary_path) as handle:
            summary = json.load(handle)
        self.assertEqual(summary["shots"], 3)
        self.assertEqual(summary["captures"], 3)
        self.assertEqual(summary["scenes"], 1)
        self.assertEqual(summary["scene_order"], ["scene1"])
        self.assertEqual(summary["shots_per_scene"], {"scene1": 3})
        self.assertEqual(summary["shuffle_seed"], 42)
        self.assertEqual(sorted(summary["shot_order"]), sorted(
            os.path.relpath(path, self.root) for path in shot_dirs))

    def test_new_eval_run_dir_creates_fresh_data_directory(self):
        capture_root = os.path.join(
            self.temp.name, "data", "vision", "captures", "capture_run1")
        os.makedirs(capture_root, exist_ok=True)
        data_root = os.path.dirname(os.path.dirname(capture_root))
        first = _REAL_NEW_EVAL_RUN_DIR(capture_root, seed=42)
        second = _REAL_NEW_EVAL_RUN_DIR(capture_root, seed=42)
        self.assertEqual(os.path.dirname(first), data_root)
        self.assertEqual(os.path.dirname(second), data_root)
        self.assertNotEqual(first, second)
        self.assertTrue(os.path.basename(first).startswith("vision_eval_"))
        self.assertTrue(os.path.basename(first).endswith("_seed_42"))
        self.assertTrue(os.path.isdir(first))
        self.assertTrue(os.path.isdir(second))

    def test_new_eval_run_dir_names_pilot_runs(self):
        pilot_root = os.path.join(
            self.temp.name, "data", "vision", "pilot_captures")
        os.makedirs(pilot_root, exist_ok=True)
        path = _REAL_NEW_EVAL_RUN_DIR(pilot_root, seed=7, pilot=True)
        self.assertEqual(os.path.dirname(path), os.path.dirname(pilot_root))
        self.assertTrue(os.path.basename(path).startswith("pilot_vision_eval_"))
        self.assertTrue(os.path.basename(path).endswith("_seed_7"))

    def test_main_creates_fresh_output_directory_for_each_invocation(self):
        self._write_synthetic_pair()
        self._write_multi_shot_scene()
        capture_root = os.path.join(
            self.temp.name, "data", "vision", "captures", "capture_run1")
        os.makedirs(os.path.dirname(capture_root), exist_ok=True)
        shutil.copytree(self.root, capture_root)
        data_root = os.path.dirname(os.path.dirname(capture_root))
        original = vision_eval.evaluate_capture

        def evaluate_with_fake_client(path, config, pipeline=None, client=None,
                                      depth_client=None):
            return original(path, config, pipeline, FakeClient())

        with mock.patch.object(vision_config, "new_eval_run_dir",
                               _REAL_NEW_EVAL_RUN_DIR), \
             mock.patch.object(vision_eval, "evaluate_capture",
                               evaluate_with_fake_client), \
             contextlib.redirect_stdout(io.StringIO()):
            for seed in ("42", "43"):
                code = vision_eval.main([
                    "--config", self.config_path, "--captures-dir", capture_root,
                    "--pipeline", "triangulation", "--seed", seed])
                self.assertEqual(code, 0)

        run_dirs = [
            os.path.join(data_root, name)
            for name in os.listdir(data_root)
            if name.startswith("vision_eval_")]
        self.assertEqual(len(run_dirs), 2)
        for run_dir in run_dirs:
            for name in ("vision_eval_trials.csv",
                         "vision_eval_results.jsonl",
                         "vision_eval_summary.json"):
                self.assertTrue(os.path.isfile(os.path.join(run_dir, name)), name)
                self.assertFalse(
                    os.path.exists(os.path.join(data_root, name)), name)
                self.assertFalse(
                    os.path.exists(os.path.join(capture_root, name)), name)
            with open(os.path.join(run_dir, "vision_eval_summary.json")) as handle:
                summary = json.load(handle)
            self.assertEqual(summary["captures_dir"], capture_root)
            self.assertTrue(os.path.isdir(
                os.path.join(run_dir, "vision_eval_overlays")))

    def test_sigint_removes_fresh_output_directory(self):
        self._write_synthetic_pair()
        capture_root = os.path.join(
            self.temp.name, "data", "vision", "captures", "capture_run1")
        os.makedirs(os.path.dirname(capture_root), exist_ok=True)
        shutil.copytree(self.root, capture_root)
        data_root = os.path.dirname(os.path.dirname(capture_root))

        with mock.patch.object(vision_config, "new_eval_run_dir",
                               _REAL_NEW_EVAL_RUN_DIR), \
             mock.patch.object(vision_eval, "evaluate_capture",
                               side_effect=vision_eval._SigintInterrupted()), \
             contextlib.redirect_stdout(io.StringIO()), \
             contextlib.redirect_stderr(io.StringIO()) as errors:
            code = vision_eval.main([
                "--config", self.config_path, "--captures-dir", capture_root,
                "--pipeline", "triangulation", "--seed", "42"])
        self.assertEqual(code, 130)
        self.assertIn("SIGINT received", errors.getvalue())
        self.assertEqual([
            name for name in os.listdir(data_root)
            if name.startswith("vision_eval_")], [])

    def test_main_records_randomized_scene_and_shot_order(self):
        self._write_synthetic_pair()
        self._write_multi_shot_scene("sceneA", 3)
        self._write_multi_shot_scene("sceneB", 3)
        shutil.rmtree(self.capture_dir)
        original = vision_eval.evaluate_capture

        def evaluate_with_fake_client(path, config, pipeline=None, client=None,
                                      depth_client=None):
            return original(path, config, pipeline, FakeClient())

        summary_path = os.path.join(self.temp.name, "shuffled_scenes.json")
        with mock.patch.object(vision_eval, "evaluate_capture",
                               evaluate_with_fake_client), \
             contextlib.redirect_stdout(io.StringIO()):
            code = vision_eval.main([
                "--config", self.config_path, "--captures-dir", self.root, "--pipeline", "triangulation",
                "--seed", "1",
                "--output-csv", os.path.join(self.temp.name,
                                             "shuffled_scenes.csv"),
                "--results-json", os.path.join(self.temp.name,
                                               "shuffled_scenes.jsonl"),
                "--summary-json", summary_path])
        self.assertEqual(code, 0)

        with open(summary_path) as handle:
            summary = json.load(handle)
        expected_order = list(vision_eval.iter_captures(
            self.root, rng=random.Random(1)))
        self.assertEqual(summary["shot_order"], [
            os.path.relpath(path, self.root) for path in expected_order])
        self.assertEqual(summary["scene_order"], ["sceneB", "sceneA"])
        self.assertEqual(summary["shots_per_scene"],
                         {"sceneA": 3, "sceneB": 3})

    def test_iter_captures_finds_complete_directories(self):
        self._write_synthetic_pair()
        incomplete = os.path.join(self.root, "run1", "bad")
        os.makedirs(incomplete)
        found = list(vision_eval.iter_captures(self.root))
        self.assertEqual(found, [self.capture_dir])

    def test_iter_captures_shuffles_with_seeded_rng(self):
        self._write_synthetic_pair()
        expected = [self.capture_dir] + [
            self._add_capture("cap%d" % index) for index in range(2, 6)]
        for seed in (7, 42):
            with self.subTest(seed=seed):
                found = list(vision_eval.iter_captures(
                    self.root, rng=random.Random(seed)))
                self.assertCountEqual(found, expected)
                self.assertNotEqual(found, expected,
                                    "seeded RNG must change processing order")

    def test_iter_captures_shuffles_scenes_then_shots_within_each_scene(self):
        self._write_synthetic_pair()
        _, first = self._write_multi_shot_scene("sceneA", 3)
        _, second = self._write_multi_shot_scene("sceneB", 3)
        shutil.rmtree(self.capture_dir)

        found = list(vision_eval.iter_captures(
            self.root, rng=random.Random(1)))
        repeated = list(vision_eval.iter_captures(
            self.root, rng=random.Random(1)))
        self.assertEqual(found, repeated)
        self.assertCountEqual(found, first + second)

        seen_scenes = []
        for path in found:
            scene = os.path.basename(os.path.dirname(path))
            if scene not in seen_scenes:
                seen_scenes.append(scene)
        self.assertEqual(seen_scenes, ["sceneB", "sceneA"])

        grouped = []
        for scene in seen_scenes:
            ordered = [path for path in found
                       if os.path.basename(os.path.dirname(path)) == scene]
            self.assertEqual(len(ordered), 3)
            self.assertNotEqual(ordered, sorted(ordered),
                                "shots inside a scene must be shuffled")
            grouped.extend(ordered)
        self.assertEqual(found, grouped, "each scene must stay contiguous")

    def test_capture_order_repeatable_by_seed_and_changes_with_seed(self):
        self._write_synthetic_pair()
        for index in range(2, 6):
            self._add_capture("cap%d" % index)
        first = list(vision_eval.iter_captures(
            self.root, rng=random.Random(1234)))
        repeated = list(vision_eval.iter_captures(
            self.root, rng=random.Random(1234)))
        changed = list(vision_eval.iter_captures(
            self.root, rng=random.Random(1235)))
        self.assertEqual(first, repeated)
        self.assertNotEqual(first, changed)

    def test_replay_pipeline_answer_uses_ground_truth(self):
        self._write_synthetic_pair()
        client = FakeClient()

        result, meta = vision_eval.evaluate_capture(
            self.capture_dir, self.config, "triangulation", client=client)

        self.assertEqual(result["id"], "cap1")
        self.assertEqual(result["pipeline"], "triangulation")
        self.assertEqual(result["models"], ["fake-world"])
        self.assertEqual(len(client.calls), 1, "one request carries both eyes")
        entry = result["results"][0]
        self.assertTrue(entry["target_visible"])
        self.assertEqual(entry["method"], "triangulation")
        self.assertEqual(entry["distance_source"], "stereo_triangulation")
        self.assertAlmostEqual(
            entry["lateral_bearing_deg"],
            meta["ground_truth"]["lateral_bearing_deg"], delta=0.5)
        self.assertAlmostEqual(
            entry["distance_m"],
            meta["ground_truth"]["distance_m"], places=2)
        self.assertAlmostEqual(
            entry["center_offset_m"],
            meta["ground_truth"]["center_offset_m"], places=2)

        row = llm_trials.vision_row(
            result, entry, "fake-world", "run1",
            ground_truth=meta["ground_truth"], bearing_tolerance=5.0)
        self.assertEqual(row["method"], "triangulation")
        self.assertNotIn("size", row)
        self.assertNotIn("gt_size", row)
        self.assertEqual(row["gt_lateral_bearing_deg"],
                         meta["ground_truth"]["lateral_bearing_deg"])
        self.assertAlmostEqual(row["center_offset_m"],
                               entry["center_offset_m"], places=2)
        self.assertAlmostEqual(row["gt_center_offset_m"],
                               meta["ground_truth"]["center_offset_m"], places=2)
        self.assertTrue(row["bearing_within_tolerance"])
        self.assertAlmostEqual(row["bearing_error_deg"], 0.0, delta=0.5)

    def test_stereo_net_pipeline_replays_with_dense_depth(self):
        self._write_synthetic_pair()

        def detect_one(jpeg, classes, config):
            image = np.asarray(Image.open(io.BytesIO(jpeg)).convert("RGB"))
            ys, xs = np.nonzero((image[:, :, 0] > 200) & (image[:, :, 1] < 80))
            if not len(xs):
                return [], "fake-world"
            return [{
                "label": classes[0], "confidence": 0.9,
                "u": float(xs.mean()), "v": float(ys.mean()),
                "width_px": 12.0, "height_px": 12.0,
                "bbox_px": [float(xs.min()), float(ys.min()),
                            float(xs.max()) + 1, float(ys.max()) + 1],
                "center_source": "box_center", "mask_area_px": 0,
                "depth_sample_pixels": [],
            }], "fake-world"

        expected_distance = (
            vision_config.eye_intrinsics(self.config, "left")["fx"]
            * float(self.config["camera"]["baseline_m"]) / 20.0)

        def sample_depth(left, right, spec, config):
            return {
                "model": "fake-stereo", "depth_m": expected_distance,
                "disparity_px": 20.0, "sample_source": spec["sample_source"],
                "sample_count": 49, "valid_count": 49,
            }

        result, meta = vision_eval.evaluate_capture(
            self.capture_dir, self.config, "stereo-net", client=detect_one,
            depth_client=sample_depth)

        self.assertEqual(result["pipeline"], "stereo-net")
        self.assertEqual(result["models"], ["fake-stereo"])
        entry = result["results"][0]
        self.assertEqual(entry["method"], "stereo-net")
        self.assertEqual(entry["distance_source"], "dense_stereo_depth")
        self.assertTrue(entry["target_visible"])
        self.assertAlmostEqual(entry["distance_m"], expected_distance, places=2)
        self.assertIn("center_offset_m", entry)

        row = llm_trials.vision_row(
            result, entry, entry["model"], "run1",
            ground_truth=meta["ground_truth"], bearing_tolerance=5.0)
        self.assertEqual(row["method"], "stereo-net")
        self.assertTrue(row["distance_within_tolerance"])
        self.assertTrue(row["bearing_within_tolerance"])

    def test_main_writes_csv_and_pipeline_manifest(self):
        self._write_synthetic_pair()
        original = vision_eval.evaluate_capture

        def evaluate_with_fake_client(path, config, pipeline=None, client=None):
            return original(path, config, pipeline, FakeClient())

        vision_eval.evaluate_capture = evaluate_with_fake_client
        self.addCleanup(setattr, vision_eval, "evaluate_capture", original)

        csv_path = os.path.join(self.temp.name, "trials.csv")
        results_path = os.path.join(self.temp.name, "results.jsonl")
        summary_path = os.path.join(self.temp.name, "summary.json")
        with contextlib.redirect_stdout(io.StringIO()):
            code = vision_eval.main([
                "--config", self.config_path, "--captures-dir", self.root, "--pipeline", "triangulation",
                "--output-csv", csv_path, "--results-json", results_path,
                "--summary-json", summary_path])
        self.assertEqual(code, 0)
        with open(summary_path) as handle:
            summary = json.load(handle)
        self.assertEqual(summary["pipeline"], "triangulation")
        self.assertEqual(summary["rows"], 1)
        self.assertEqual(summary["models"], ["fake-world"])
        self.assertIn("resource_metrics", summary)
        rows, fields = llm_trials.read_csv(csv_path)
        self.assertEqual(len(rows), 1)
        self.assertEqual(rows[0]["method"], "triangulation")
        self.assertIn("method", fields)
        self.assertTrue(os.path.isfile(results_path))

    def test_scene_objects_treats_none_as_absent(self):
        meta = {
            "target": "none",
            "ground_truth": {
                "target_visible": True,
                "distance_m": 2.0,
                "center_offset_m": 0.0,
                "lateral_bearing_deg": 0.0,
                "obstacle_ahead": "none",
            },
        }
        objects = vision_eval.scene_objects(meta)
        self.assertEqual(len(objects), 1)
        truth = objects[0]["ground_truth"]
        self.assertIs(truth["target_visible"], False)
        for key in ("distance_m", "center_offset_m",
                    "lateral_bearing_deg"):
            self.assertNotIn(key, truth)
        self.assertEqual(truth["obstacle_ahead"], "none")

    def test_main_scores_none_scene_as_correct_no_detection(self):
        self._write_synthetic_pair(visible=False)
        meta_path = os.path.join(self.capture_dir, "meta.json")
        with open(meta_path) as handle:
            meta = json.load(handle)
        meta["target"] = "none"
        meta["ground_truth"].update({
            "target_visible": True, "distance_m": 2.0,
            "center_offset_m": 0.0, "lateral_bearing_deg": 0.0,
        })
        with open(meta_path, "w") as handle:
            json.dump(meta, handle)

        csv_path = os.path.join(self.temp.name, "none_trials.csv")
        with mock.patch.object(yolo_client, "detect", _fake_detect_both), \
             contextlib.redirect_stdout(io.StringIO()):
            code = vision_eval.main([
                "--config", self.config_path, "--captures-dir", self.root,
                "--pipeline", "triangulation", "--seed", "42",
                "--output-csv", csv_path])
        self.assertEqual(code, 0)
        rows, _ = llm_trials.read_csv(csv_path)
        self.assertEqual(len(rows), 1)
        row = rows[0]
        self.assertEqual(row["gt_target_visible"], "False")
        self.assertEqual(row["target_visible"], "False")
        self.assertEqual(row["visible_correct"], "True")
        self.assertEqual(row["distance_within_tolerance"], "")
        self.assertEqual(row["bearing_within_tolerance"], "")
        self.assertEqual(float(row["score"]), 1.0)

    def test_main_scores_none_scene_false_positive_as_wrong(self):
        self._write_synthetic_pair(visible=False)
        meta_path = os.path.join(self.capture_dir, "meta.json")
        with open(meta_path) as handle:
            meta = json.load(handle)
        meta["target"] = "none"
        meta["ground_truth"]["target_visible"] = True
        with open(meta_path, "w") as handle:
            json.dump(meta, handle)

        def false_positive(left_jpeg, right_jpeg, classes, config):
            return ([_detection(100, 100, classes[0])],
                    [_detection(80, 100, classes[0])], "fake-world")

        csv_path = os.path.join(self.temp.name, "none_false_positive.csv")
        with mock.patch.object(yolo_client, "detect", false_positive), \
             contextlib.redirect_stdout(io.StringIO()):
            code = vision_eval.main([
                "--config", self.config_path, "--captures-dir", self.root,
                "--pipeline", "triangulation", "--seed", "42",
                "--output-csv", csv_path])
        self.assertEqual(code, 0)
        rows, _ = llm_trials.read_csv(csv_path)
        self.assertEqual(len(rows), 1)
        self.assertEqual(rows[0]["gt_target_visible"], "False")
        self.assertEqual(rows[0]["target_visible"], "True")
        self.assertEqual(rows[0]["visible_correct"], "False")
        self.assertEqual(float(rows[0]["score"]), 0.5)

    def test_main_writes_detection_overlays_for_each_pipeline(self):
        self._write_synthetic_pair()
        with mock.patch.object(yolo_client, "detect", _fake_detect_both), \
             mock.patch.object(yolo_client, "detect_one", _fake_detect_one), \
             mock.patch.object(depth_client, "sample", _fake_sample_depth), \
             contextlib.redirect_stdout(io.StringIO()):
            code = vision_eval.main([
                "--config", self.config_path, "--captures-dir", self.root,
                "--seed", "42"])
        self.assertEqual(code, 0)
        overlays_dir = os.path.join(
            self.temp.name, "vision_eval_overlays")
        triangulation_left = os.path.join(
            overlays_dir, "triangulation", "run1", "cap1", "primary_left.jpg")
        triangulation_right = os.path.join(
            overlays_dir, "triangulation", "run1", "cap1", "primary_right.jpg")
        stereo_left = os.path.join(
            overlays_dir, "stereo-net", "run1", "cap1", "primary_left.jpg")
        stereo_right = os.path.join(
            overlays_dir, "stereo-net", "run1", "cap1", "primary_right.jpg")
        for path in (triangulation_left, triangulation_right, stereo_left):
            self.assertTrue(os.path.isfile(path), path)
            with Image.open(path) as image:
                self.assertEqual(image.size, (320, 240))
                pixels = image.convert("RGB").load()
                self.assertTrue(
                    any(red < 100 and green > 180 and blue < 100
                        for y in range(240) for x in range(320)
                        for red, green, blue in [pixels[x, y]]),
                    "expected a green model box in %s" % path)
        self.assertFalse(os.path.exists(stereo_right))

        with open(os.path.join(
                self.temp.name, "vision_eval_triangulation_summary.json")) \
                as handle:
            triangulation_summary = json.load(handle)
        self.assertEqual(triangulation_summary["overlay_count"], 2)
        self.assertEqual(triangulation_summary["overlays_dir"], overlays_dir)
        self.assertEqual(
            len(triangulation_summary["overlay_images"]), 2)
        with open(os.path.join(
                self.temp.name, "vision_eval_stereo-net_summary.json")) \
                as handle:
            stereo_summary = json.load(handle)
        self.assertEqual(stereo_summary["overlay_count"], 1)

        with open(os.path.join(
                self.temp.name, "vision_eval_all_summary.json")) as handle:
            combined = json.load(handle)
        self.assertEqual(combined["overlay_count"], 3)
        self.assertEqual(combined["overlays_dir"], overlays_dir)

    def test_main_no_overlays_skips_annotated_images(self):
        self._write_synthetic_pair()
        with mock.patch.object(yolo_client, "detect", _fake_detect_both), \
             mock.patch.object(yolo_client, "detect_one", _fake_detect_one), \
             mock.patch.object(depth_client, "sample", _fake_sample_depth), \
             contextlib.redirect_stdout(io.StringIO()):
            code = vision_eval.main([
                "--config", self.config_path, "--captures-dir", self.root,
                "--seed", "42", "--no-overlays"])
        self.assertEqual(code, 0)
        self.assertFalse(os.path.exists(os.path.join(
            self.temp.name, "vision_eval_overlays")))
        with open(os.path.join(
                self.temp.name, "vision_eval_triangulation_summary.json")) \
                as handle:
            summary = json.load(handle)
        self.assertIsNone(summary["overlays_dir"])
        self.assertEqual(summary["overlay_count"], 0)

    def test_main_removes_overlay_artifacts_when_sigint_arrives(self):
        self._write_synthetic_pair()
        written = []
        original = vision_overlay.write_object_overlays

        def interrupted_after_overlay(*args, **kwargs):
            made = original(*args, **kwargs)
            written.extend(made.values())
            raise vision_eval._SigintInterrupted()

        with mock.patch.object(yolo_client, "detect", _fake_detect_both), \
             mock.patch.object(yolo_client, "detect_one", _fake_detect_one), \
             mock.patch.object(depth_client, "sample", _fake_sample_depth), \
             mock.patch.object(vision_overlay, "write_object_overlays",
                               side_effect=interrupted_after_overlay), \
             contextlib.redirect_stdout(io.StringIO()), \
             contextlib.redirect_stderr(io.StringIO()) as errors:
            code = vision_eval.main([
                "--config", self.config_path, "--captures-dir", self.root,
                "--pipeline", "triangulation", "--seed", "42"])
        self.assertEqual(code, 130)
        self.assertEqual(len(written), 2)
        for path in written:
            self.assertFalse(os.path.exists(path), path)
        self.assertIn("SIGINT received", errors.getvalue())

    def test_main_records_seed_and_shuffled_capture_order(self):
        self._write_synthetic_pair()
        for index in range(2, 6):
            self._add_capture("cap%d" % index)
        seen = []
        original = vision_eval.evaluate_capture

        def evaluate_with_fake_client(path, config, pipeline=None, client=None,
                                      depth_client=None):
            seen.append(path)
            return original(path, config, pipeline, FakeClient())

        output = io.StringIO()
        csv_path = os.path.join(self.temp.name, "shuffled.csv")
        results_path = os.path.join(self.temp.name, "shuffled.jsonl")
        summary_path = os.path.join(self.temp.name, "shuffled_summary.json")
        with mock.patch.object(vision_eval, "evaluate_capture",
                               evaluate_with_fake_client), \
             contextlib.redirect_stdout(output):
            code = vision_eval.main([
                "--config", self.config_path, "--captures-dir", self.root, "--pipeline", "triangulation",
                "--seed", "42", "--limit", "2",
                "--output-csv", csv_path, "--results-json", results_path,
                "--summary-json", summary_path])
        self.assertEqual(code, 0)
        self.assertIn("seed 42", output.getvalue())
        with open(summary_path) as handle:
            summary = json.load(handle)
        self.assertEqual(summary["shuffle_seed"], 42)
        self.assertEqual(summary["captures"], 2)
        self.assertEqual(len(summary["capture_order"]), 2)
        self.assertEqual(
            [os.path.join(self.root, relative)
             for relative in summary["capture_order"]], seen)
        expected = list(vision_eval.iter_captures(
            self.root, rng=random.Random(42)))[:2]
        self.assertEqual(seen, expected)
        self.assertNotEqual(summary["capture_order"], sorted(
            os.path.relpath(path, self.root) for path in expected))

    def test_main_generates_and_records_seed_when_omitted(self):
        self._write_synthetic_pair()

        def detect_both(left_jpeg, right_jpeg, classes, config):
            return FakeClient()(left_jpeg, right_jpeg, classes, config)

        summary_path = os.path.join(self.temp.name, "generated_summary.json")
        with mock.patch.object(vision_eval.secrets, "randbelow",
                               return_value=777), \
             mock.patch.object(yolo_client, "detect", detect_both), \
             contextlib.redirect_stdout(io.StringIO()):
            code = vision_eval.main([
                "--config", self.config_path, "--captures-dir", self.root, "--pipeline", "triangulation",
                "--output-csv", os.path.join(self.temp.name, "generated.csv"),
                "--results-json", os.path.join(self.temp.name,
                                               "generated.jsonl"),
                "--summary-json", summary_path])
        self.assertEqual(code, 0)
        with open(summary_path) as handle:
            summary = json.load(handle)
        self.assertEqual(summary["shuffle_seed"], 777)
        self.assertEqual(summary["capture_order"], [os.path.join(
            "run1", "cap1")])

    def test_main_runs_all_pipelines_by_default_with_shared_order(self):
        self._write_synthetic_pair()
        with mock.patch.object(yolo_client, "detect", _fake_detect_both), \
             mock.patch.object(yolo_client, "detect_one", _fake_detect_one), \
             mock.patch.object(depth_client, "sample", _fake_sample_depth), \
             contextlib.redirect_stdout(io.StringIO()) as output:
            code = vision_eval.main([
                "--config", self.config_path, "--captures-dir", self.root,
                "--seed", "42"])
        self.assertEqual(code, 0)
        self.assertIn("seed 42", output.getvalue())

        summaries = {}
        for pipeline in vision_pipelines.PIPELINES:
            csv_path = os.path.join(
                self.temp.name, "vision_eval_%s_trials.csv" % pipeline)
            jsonl_path = os.path.join(
                self.temp.name, "vision_eval_%s_results.jsonl" % pipeline)
            summary_path = os.path.join(
                self.temp.name, "vision_eval_%s_summary.json" % pipeline)
            for path in (csv_path, jsonl_path, summary_path):
                self.assertTrue(os.path.isfile(path), path)
            rows, _ = llm_trials.read_csv(csv_path)
            self.assertEqual(len(rows), 1)
            self.assertEqual(rows[0]["method"], pipeline)
            with open(summary_path) as handle:
                summary = json.load(handle)
            self.assertEqual(summary["pipeline"], pipeline)
            self.assertEqual(summary["shuffle_seed"], 42)
            self.assertEqual(summary["shot_order"], [os.path.join(
                "run1", "cap1")])
            summaries[pipeline] = summary
        self.assertEqual(
            summaries["triangulation"]["models"], ["fake-world"])
        self.assertEqual(
            summaries["stereo-net"]["models"], ["fake-stereo"])

        combined_csv = os.path.join(
            self.temp.name, "vision_eval_all_trials.csv")
        self.assertTrue(os.path.isfile(combined_csv))
        rows, _ = llm_trials.read_csv(combined_csv)
        self.assertEqual(len(rows), 2)
        self.assertEqual({row["method"] for row in rows}, set(summaries))

        all_summary_path = os.path.join(
            self.temp.name, "vision_eval_all_summary.json")
        with open(all_summary_path) as handle:
            combined = json.load(handle)
        self.assertEqual(combined["kind"], "vision_eval_all")
        self.assertEqual(
            combined["pipelines"], ["triangulation", "stereo-net"])
        self.assertEqual(combined["failed_pipelines"], [])
        self.assertEqual(combined["shuffle_seed"], 42)
        self.assertEqual(combined["rows"], 2)
        self.assertEqual(combined["trial_csv"], combined_csv)
        self.assertEqual(set(combined["runs"]), set(summaries))
        for pipeline, entry in combined["runs"].items():
            self.assertTrue(os.path.isfile(entry["summary_json"]))
            self.assertEqual(entry["rows"], 1)

    def test_main_logs_pipeline_configuration_and_current_scene(self):
        self._write_synthetic_pair()
        with mock.patch.object(yolo_client, "detect", _fake_detect_both), \
             mock.patch.object(yolo_client, "detect_one", _fake_detect_one), \
             mock.patch.object(depth_client, "sample", _fake_sample_depth), \
             contextlib.redirect_stdout(io.StringIO()) as output:
            code = vision_eval.main([
                "--config", self.config_path, "--captures-dir", self.root,
                "--seed", "42"])
        self.assertEqual(code, 0)
        text = output.getvalue()
        self.assertIn("starting pipeline=triangulation detector=yolov8s-world",
                      text)
        self.assertIn(
            "processing pipeline=triangulation detector=yolov8s-world "
            "scene=cap1 shot=cap1", text)
        self.assertIn("finished pipeline=triangulation detector=fake-world", text)
        self.assertIn(
            "starting pipeline=stereo-net detector=yolov8s-world "
            "depth=lite_any_stereo", text)
        self.assertIn(
            "processing pipeline=stereo-net detector=yolov8s-world "
            "depth=lite_any_stereo scene=cap1 shot=cap1", text)
        self.assertIn(
            "finished pipeline=stereo-net detector=fake-world "
            "depth=fake-stereo", text)

    def test_unload_pipeline_releases_only_models_used_by_pipeline(self):
        with mock.patch.object(
                yolo_client, "unload",
                return_value={"ok": True, "detector": True}) as detector_unload, \
             mock.patch.object(
                 depth_client, "unload",
                 return_value={"ok": True, "depth": True}) as depth_unload:
            open_status = _REAL_UNLOAD_PIPELINE("triangulation", self.config)
            detector_unload.assert_called_once_with(self.config)
            depth_unload.assert_not_called()
            self.assertTrue(open_status["detector"]["detector"])

            detector_unload.reset_mock()
            stereo_status = _REAL_UNLOAD_PIPELINE("stereo-net", self.config)
            detector_unload.assert_called_once_with(self.config)
            depth_unload.assert_called_once_with(self.config)
            self.assertEqual(set(stereo_status), {"detector", "depth"})
            self.assertTrue(stereo_status["depth"]["depth"])

    def test_configure_pipeline_selects_only_models_used_by_pipeline(self):
        with mock.patch.object(yolo_client, "configure") as detector_configure, \
             mock.patch.object(depth_client, "configure") as depth_configure:
            _REAL_CONFIGURE_PIPELINE("triangulation", self.config)
            detector_configure.assert_called_once_with(self.config)
            depth_configure.assert_not_called()

            detector_configure.reset_mock()
            depth_configure.reset_mock()
            _REAL_CONFIGURE_PIPELINE("stereo-net", self.config)
            detector_configure.assert_called_once_with(self.config)
            depth_configure.assert_called_once_with(self.config)

    def test_resource_metrics_sample_only_processes_used_by_pipeline(self):
        detector_sample = {
            "ok": True, "service": "detector",
            "cpu": {"percent_avg": 12.5},
            "ram": {"rss_mb_peak": 512.0},
            "gpu": {"process_memory_mb_peak": 100.0},
        }
        depth_sample = {
            "ok": True, "service": "depth",
            "cpu": {"percent_avg": 30.0},
            "ram": {"rss_mb_peak": 1024.0},
            "gpu": {"process_memory_mb_peak": 250.0},
        }
        with mock.patch.object(
                yolo_client, "reset_metrics",
                return_value={"ok": True}) as detector_reset, \
             mock.patch.object(
                 depth_client, "reset_metrics",
                 return_value={"ok": True}) as depth_reset, \
             mock.patch.object(
                 yolo_client, "metrics",
                 return_value=detector_sample) as detector_metrics, \
             mock.patch.object(
                 depth_client, "metrics",
                 return_value=depth_sample) as depth_metrics:
            tri = _REAL_BEGIN_RESOURCE_METRICS("triangulation", self.config)
            tri = _REAL_FINISH_RESOURCE_METRICS(
                "triangulation", self.config, tri)
            detector_reset.assert_called_once_with(self.config)
            depth_reset.assert_not_called()
            detector_metrics.assert_called_once_with(self.config)
            depth_metrics.assert_not_called()
            self.assertEqual(set(tri["processes"]), {"detector"})
            self.assertEqual(tri["processes"]["detector"]["cpu"],
                             detector_sample["cpu"])

            detector_reset.reset_mock()
            detector_metrics.reset_mock()
            stereo = _REAL_BEGIN_RESOURCE_METRICS("stereo-net", self.config)
            stereo = _REAL_FINISH_RESOURCE_METRICS(
                "stereo-net", self.config, stereo)
            detector_reset.assert_called_once_with(self.config)
            depth_reset.assert_called_once_with(self.config)
            detector_metrics.assert_called_once_with(self.config)
            depth_metrics.assert_called_once_with(self.config)
            self.assertEqual(set(stereo["processes"]),
                             {"detector", "depth"})
            self.assertEqual(stereo["processes"]["depth"]["ram"]["rss_mb_peak"],
                             1024.0)
            self.assertNotIn("ok", stereo["processes"]["depth"])

    def test_resource_metrics_unavailable_does_not_raise(self):
        with mock.patch.object(
                yolo_client, "reset_metrics",
                side_effect=RuntimeError("service unavailable")), \
             mock.patch.object(
                 yolo_client, "metrics",
                 side_effect=RuntimeError("service unavailable")):
            result = _REAL_BEGIN_RESOURCE_METRICS(
                "triangulation", self.config)
            result = _REAL_FINISH_RESOURCE_METRICS(
                "triangulation", self.config, result)
        entry = result["processes"]["detector"]
        self.assertFalse(entry["reset_ok"])
        self.assertFalse(entry["available"])
        self.assertEqual(entry["error"], "service unavailable")

    def test_resource_scoring_adds_overall_score_without_changing_score(self):
        def usage(value):
            def process(scale):
                return {
                    "cpu": {"percent_avg": value * scale,
                            "percent_peak": value * scale * 2.0},
                    "ram": {"rss_mb_avg": value * scale * 8.0,
                            "rss_mb_peak": value * scale * 10.0},
                    "gpu": {
                        "process_memory_mb_avg": value * scale,
                        "process_memory_mb_peak": value * scale * 2.0,
                        "device_utilization_percent_avg": value * scale,
                        "device_utilization_percent_peak": value * scale * 2.0,
                    },
                }
            return {"detector": process(1.0), "depth": process(2.0)}

        manifests = []
        for index, (detection, metrics) in enumerate((
                (0.8, usage(10.0)),
                (0.6, usage(20.0)),
                (0.5, {}))):
            csv_path = os.path.join(self.temp.name, "resource_%d.csv" % index)
            summary_path = os.path.join(
                self.temp.name, "resource_%d.json" % index)
            row = llm_trials.vision_row(
                {"id": "cap%d" % index, "target": "red ball"},
                {"model": "m%d" % index, "method": "stereo-net"},
                "m%d" % index, "run%d" % index)
            row["score"] = detection
            llm_trials.write_csv(csv_path, [row], llm_trials.VISION_FIELDS)
            manifests.append({
                "run_key": "run%d" % index,
                "trial_csv": csv_path,
                "summary_json": summary_path,
                "resource_metrics": {"processes": metrics},
            })

        args = type("Args", (), {
            "tolerance": 0.25, "bearing_tolerance": 5.0})()
        scoring = vision_eval._apply_resource_scoring(manifests, args)

        self.assertEqual(scoring["weights"], {"detection": 0.65,
                                               "resources": 0.35})
        self.assertEqual(scoring["efficiencies"]["run0"], 1.0)
        self.assertEqual(scoring["efficiencies"]["run1"], 0.0)
        self.assertIsNone(scoring["efficiencies"]["run2"])

        rows, fields = llm_trials.read_csv(manifests[0]["trial_csv"])
        self.assertIn("resource_efficiency", fields)
        self.assertIn("overall_score", fields)
        for field, _ in vision_eval.RESOURCE_CSV_FIELDS:
            self.assertIn(field, fields)
        self.assertAlmostEqual(float(rows[0]["detector_cpu_percent_avg"]), 10.0)
        self.assertAlmostEqual(float(rows[0]["detector_cpu_percent_peak"]), 20.0)
        self.assertAlmostEqual(float(rows[0]["detector_ram_rss_mb_avg"]), 80.0)
        self.assertAlmostEqual(float(rows[0]["detector_gpu_memory_mb_peak"]), 20.0)
        self.assertAlmostEqual(
            float(rows[0]["detector_gpu_utilization_percent_peak"]), 20.0)
        self.assertAlmostEqual(float(rows[0]["depth_cpu_percent_avg"]), 20.0)
        self.assertAlmostEqual(float(rows[0]["depth_ram_rss_mb_peak"]), 200.0)
        self.assertEqual(float(rows[0]["score"]), 0.8)
        self.assertEqual(float(rows[0]["resource_efficiency"]), 1.0)
        self.assertAlmostEqual(float(rows[0]["overall_score"]), 0.87)

        rows, _ = llm_trials.read_csv(manifests[1]["trial_csv"])
        self.assertAlmostEqual(float(rows[0]["overall_score"]), 0.39)

        rows, _ = llm_trials.read_csv(manifests[2]["trial_csv"])
        self.assertEqual(rows[0]["resource_efficiency"], "")
        self.assertEqual(float(rows[0]["overall_score"]), 0.5)

        with open(manifests[0]["summary_json"]) as handle:
            summary = json.load(handle)
        self.assertEqual(summary["resource_scoring"]["efficiency"], 1.0)
        self.assertIn("mean_overall_score", summary["summary"][0])

    def test_main_configures_each_pipeline_before_its_first_shot(self):
        self._write_synthetic_pair()
        events = []

        def configure(pipeline, config):
            events.append("configure_%s" % pipeline)

        def detect_both(left_jpeg, right_jpeg, classes, config):
            events.append("triangulation_model")
            return _fake_detect_both(left_jpeg, right_jpeg, classes, config)

        def detect_one(jpeg, classes, config):
            events.append("stereo_net_model")
            return _fake_detect_one(jpeg, classes, config)

        def sample_depth(left_jpeg, right_jpeg, spec, config):
            events.append("stereo_net_depth")
            return _fake_sample_depth(left_jpeg, right_jpeg, spec, config)

        self.configure_mock.side_effect = configure
        with mock.patch.object(yolo_client, "detect", detect_both), \
             mock.patch.object(yolo_client, "detect_one", detect_one), \
             mock.patch.object(depth_client, "sample", sample_depth), \
             contextlib.redirect_stdout(io.StringIO()):
            code = vision_eval.main([
                "--config", self.config_path, "--captures-dir", self.root,
                "--seed", "42"])
        self.assertEqual(code, 0)
        self.assertEqual(events, [
            "configure_triangulation", "triangulation_model",
            "configure_stereo-net", "stereo_net_model", "stereo_net_depth"])

    def test_main_unloads_models_before_running_next_pipeline(self):
        self._write_synthetic_pair()
        events = []

        def detect_both(left_jpeg, right_jpeg, classes, config):
            events.append("triangulation_model")
            return _fake_detect_both(left_jpeg, right_jpeg, classes, config)

        def detect_one(jpeg, classes, config):
            events.append("stereo_net_model")
            return _fake_detect_one(jpeg, classes, config)

        def sample_depth(left_jpeg, right_jpeg, spec, config):
            events.append("stereo_net_depth")
            return _fake_sample_depth(left_jpeg, right_jpeg, spec, config)

        def configure(pipeline, config):
            events.append("configure_%s" % pipeline)

        def unload(pipeline, config):
            events.append("unload_%s" % pipeline)
            return {"detector": {"ok": True, "unloaded": True}}

        self.configure_mock.side_effect = configure
        self.unload_mock.side_effect = unload
        with mock.patch.object(yolo_client, "detect", detect_both), \
             mock.patch.object(yolo_client, "detect_one", detect_one), \
             mock.patch.object(depth_client, "sample", sample_depth), \
             contextlib.redirect_stdout(io.StringIO()):
            code = vision_eval.main([
                "--config", self.config_path, "--captures-dir", self.root,
                "--seed", "42"])
        self.assertEqual(code, 0)
        self.assertEqual(events, [
            "configure_triangulation", "triangulation_model",
            "unload_triangulation", "configure_stereo-net",
            "stereo_net_model", "stereo_net_depth", "unload_stereo-net"])
        self.assertEqual(
            [call.args[0] for call in self.unload_mock.call_args_list],
            list(vision_pipelines.PIPELINES))

        all_summary_path = os.path.join(
            self.temp.name, "vision_eval_all_summary.json")
        with open(all_summary_path) as handle:
            self.assertEqual(
                set(json.load(handle)["unloads"]),
                set(vision_pipelines.PIPELINES))

    @unittest.skipUnless(
        BLACK_BOTTLE_CAPTURES_PRESENT,
        "black bottle pilot captures are not present in this checkout")
    def test_black_bottle_pilot_captures_run_all_pipelines_with_unloads(self):
        """Use the real pilot shots, but inject fake host model calls.

        The saved black-bottle scenes supply the real metadata and JPEGs. Fake
        detector/depth clients return named models so this checks that both
        pipeline configurations run and that the host model unload calls happen
        before the next pipeline starts, without loading real weights.
        """
        offset = vision_config.stereo_disparity_offset_px(self.config)
        left_u = 150.0
        right_u = left_u - (20.0 + offset)
        detector_model = "yolov8s-world"
        depth_model = "lite_any_stereo"

        def fake_detection(u, v=120.0):
            return {
                "label": "black bottle", "confidence": 0.9,
                "u": float(u), "v": float(v), "width_px": 12,
                "height_px": 12,
                "bbox_px": [u - 6.0, v - 6.0, u + 6.0, v + 6.0],
                "center_source": "box_center", "mask_centroid_px": None,
                "mask_area_px": 0, "depth_sample_pixels": [],
            }

        for run_id in BLACK_BOTTLE_RUNS:
            with self.subTest(run_id=run_id):
                events = []
                out_dir = os.path.join(self.temp.name, run_id)
                os.makedirs(out_dir)
                self.unload_mock.reset_mock()
                self.unload_mock.side_effect = _REAL_UNLOAD_PIPELINE

                def detect_both(left_jpeg, right_jpeg, classes, config):
                    events.append("triangulation_detector")
                    return ([fake_detection(left_u)],
                            [fake_detection(right_u)], detector_model)

                def detect_one(jpeg, classes, config):
                    events.append("stereo_net_detector")
                    return [fake_detection(left_u)], detector_model

                def sample_depth(left_jpeg, right_jpeg, spec, config):
                    events.append("stereo_net_depth")
                    return {
                        "model": depth_model, "depth_m": 1.25,
                        "disparity_px": 20.0,
                        "sample_source": spec["sample_source"],
                        "sample_count": 9, "valid_count": 9,
                    }

                def unload_detector(config):
                    events.append("unload_detector")
                    return {"ok": True, "unloaded": True}

                def unload_depth(config):
                    events.append("unload_depth")
                    return {"ok": True, "unloaded": True}

                with mock.patch.object(yolo_client, "detect", detect_both), \
                     mock.patch.object(yolo_client, "detect_one", detect_one), \
                     mock.patch.object(depth_client, "sample", sample_depth), \
                     mock.patch.object(yolo_client, "unload", unload_detector), \
                     mock.patch.object(depth_client, "unload", unload_depth), \
                     contextlib.redirect_stdout(io.StringIO()) as output:
                    code = vision_eval.main([
                        "--config", self.config_path,
                        "--captures-dir", BLACK_BOTTLE_PILOT_ROOT, "--pilot",
                        "--run-id", run_id, "--seed", "42",
                        "--output-csv", os.path.join(out_dir, "trials.csv"),
                        "--results-json", os.path.join(out_dir, "results.jsonl"),
                        "--summary-json", os.path.join(out_dir, "summary.json")])

                self.assertEqual(code, 0)
                expected_events = (
                    ["triangulation_detector"] * 3 + ["unload_detector"]
                    + ["stereo_net_detector", "stereo_net_depth"] * 3
                    + ["unload_depth", "unload_detector"])
                self.assertEqual(events, expected_events)

                combined_csv = os.path.join(out_dir, "trials_all.csv")
                rows, _ = llm_trials.read_csv(combined_csv)
                methods = [row["method"] for row in rows]
                self.assertEqual(len(rows), 6)
                self.assertEqual(methods.count("triangulation"), 3)
                self.assertEqual(methods.count("stereo-net"), 3)
                self.assertEqual({row["gt_distance_m"] for row in rows},
                                 {"1.25"})

                with open(os.path.join(out_dir, "results_triangulation.jsonl")) \
                        as handle:
                    triangulation_entries = [json.loads(line)
                                             for line in handle]
                with open(os.path.join(out_dir, "results_stereo-net.jsonl")) \
                        as handle:
                    stereo_entries = [json.loads(line) for line in handle]
                self.assertTrue(all(
                    entry["results"][0]["model"] == detector_model
                    for entry in triangulation_entries))
                self.assertTrue(all(
                    entry["results"][0]["model"] == depth_model
                    and entry["results"][0]["detector_model"] == detector_model
                    for entry in stereo_entries))

                with open(os.path.join(out_dir, "summary_all.json")) as handle:
                    combined = json.load(handle)
                self.assertEqual(combined["pipelines"],
                                 ["triangulation", "stereo-net"])
                self.assertEqual(set(combined["unloads"]),
                                 {"triangulation", "stereo-net"})

                text = output.getvalue()
                self.assertIn("scene=black_bottle_d1p25_op0", text)
                self.assertIn("pipeline=triangulation", text)
                self.assertIn("pipeline=stereo-net", text)

    def test_main_does_not_start_next_pipeline_when_unload_fails(self):
        self._write_synthetic_pair()
        stereo_net_calls = []

        def unload(pipeline, config):
            if pipeline == "triangulation":
                raise RuntimeError("detector unload failed")
            return {"detector": {"ok": True, "unloaded": True}}

        def detect_one(jpeg, classes, config):
            stereo_net_calls.append(jpeg)
            return _fake_detect_one(jpeg, classes, config)

        self.unload_mock.side_effect = unload
        with mock.patch.object(yolo_client, "detect", _fake_detect_both), \
             mock.patch.object(yolo_client, "detect_one", detect_one), \
             mock.patch.object(depth_client, "sample", _fake_sample_depth), \
             contextlib.redirect_stdout(io.StringIO()), \
             contextlib.redirect_stderr(io.StringIO()):
            with self.assertRaisesRegex(RuntimeError, "detector unload failed"):
                vision_eval.main([
                    "--config", self.config_path, "--captures-dir", self.root,
                    "--seed", "42"])
        self.assertEqual(stereo_net_calls, [])

    def test_main_does_not_start_pipeline_when_configure_fails(self):
        self._write_synthetic_pair()
        detector_calls = []

        def configure(pipeline, config):
            if pipeline == "triangulation":
                raise RuntimeError("detector configure failed")

        def detect_both(left_jpeg, right_jpeg, classes, config):
            detector_calls.append(left_jpeg)
            return _fake_detect_both(left_jpeg, right_jpeg, classes, config)

        self.configure_mock.side_effect = configure
        with mock.patch.object(yolo_client, "detect", detect_both), \
             mock.patch.object(yolo_client, "detect_one", _fake_detect_one), \
             mock.patch.object(depth_client, "sample", _fake_sample_depth), \
             contextlib.redirect_stdout(io.StringIO()), \
             contextlib.redirect_stderr(io.StringIO()):
            with self.assertRaisesRegex(RuntimeError, "detector configure failed"):
                vision_eval.main([
                    "--config", self.config_path, "--captures-dir", self.root,
                    "--seed", "42"])
        self.assertEqual(detector_calls, [])

    def test_main_all_pipelines_suffixes_explicit_output_paths(self):
        self._write_synthetic_pair()
        base_csv = os.path.join(self.temp.name, "custom_trials.csv")
        base_jsonl = os.path.join(self.temp.name, "custom_results.jsonl")
        base_summary = os.path.join(self.temp.name, "custom_summary.json")
        with mock.patch.object(yolo_client, "detect", _fake_detect_both), \
             mock.patch.object(yolo_client, "detect_one", _fake_detect_one), \
             mock.patch.object(depth_client, "sample", _fake_sample_depth), \
             contextlib.redirect_stdout(io.StringIO()):
            code = vision_eval.main([
                "--config", self.config_path, "--captures-dir", self.root,
                "--pipeline", "all", "--output-csv", base_csv,
                "--results-json", base_jsonl, "--summary-json", base_summary])
        self.assertEqual(code, 0)
        for pipeline in vision_pipelines.PIPELINES:
            for path in (base_csv, base_jsonl, base_summary):
                self.assertTrue(os.path.isfile(
                    vision_eval._with_pipeline_suffix(path, pipeline)))
        self.assertTrue(os.path.isfile(
            vision_eval._with_pipeline_suffix(base_csv, "all")))
        self.assertTrue(os.path.isfile(
            vision_eval._with_pipeline_suffix(base_summary, "all")))
        for path in (base_csv, base_jsonl, base_summary):
            self.assertFalse(os.path.exists(path), path)

    def test_main_selects_each_pipeline_one_at_a_time(self):
        """`--pipeline` chooses exactly one pipeline per evaluation run."""
        self._write_synthetic_pair()

        def detect_both(left_jpeg, right_jpeg, classes, config):
            left, right, _ = FakeClient()(left_jpeg, right_jpeg, classes, config)
            return left, right, "fake-world"

        def detect_one(jpeg, classes, config):
            detections, _, _ = FakeClient()(jpeg, jpeg, classes, config)
            for entry in detections:
                entry["center_source"] = "box_center"
                entry["mask_area_px"] = 0
                entry["depth_sample_pixels"] = []
            return detections, "fake-world"

        def sample_depth(left_jpeg, right_jpeg, spec, config):
            return {
                "model": "fake-stereo", "depth_m": 1.0, "disparity_px": 20.0,
                "sample_source": spec["sample_source"], "sample_count": 49,
                "valid_count": 49,
            }

        expected = {
            "triangulation": ("triangulation", "stereo_triangulation"),
            "stereo-net": ("stereo-net", "dense_stereo_depth"),
        }
        for pipeline, (method, distance_source) in expected.items():
            with self.subTest(pipeline=pipeline):
                csv_path = os.path.join(self.temp.name, pipeline + ".csv")
                jsonl_path = os.path.join(self.temp.name, pipeline + ".jsonl")
                summary_path = os.path.join(self.temp.name,
                                            pipeline + "_summary.json")
                with mock.patch.object(yolo_client, "detect", detect_both), \
                     mock.patch.object(yolo_client, "detect_one", detect_one), \
                     mock.patch.object(depth_client, "sample", sample_depth), \
                     contextlib.redirect_stdout(io.StringIO()):
                    code = vision_eval.main([
                        "--config", self.config_path, "--captures-dir", self.root, "--pipeline", pipeline,
                        "--output-csv", csv_path, "--results-json", jsonl_path,
                        "--summary-json", summary_path])
                self.assertEqual(code, 0)
                with open(summary_path) as handle:
                    summary = json.load(handle)
                self.assertEqual(summary["pipeline"], pipeline)
                self.assertEqual(summary["rows"], 1)
                with open(jsonl_path) as handle:
                    results = [json.loads(line) for line in handle]
                self.assertEqual(len(results), 1)
                entry = results[0]["results"][0]
                self.assertEqual(entry["method"], method)
                self.assertEqual(entry["distance_source"], distance_source)
                rows, fields = llm_trials.read_csv(csv_path)
                self.assertEqual(len(rows), 1)
                self.assertEqual(rows[0]["method"], method)
                self.assertIn("method", fields)

    def test_main_defaults_to_all_pipelines_despite_environment_and_yaml(self):
        """Live pipeline selectors do not narrow the offline evaluator."""
        self._write_synthetic_pair()
        with open(self.config_path) as handle:
            config = json.load(handle)
        config["pipeline"] = "stereo-net"
        config_path = os.path.join(self.temp.name, "stereo-net.yaml")
        with open(config_path, "w") as handle:
            json.dump(config, handle)
        with mock.patch.dict(os.environ, {"VISION_PIPELINE": "stereo-net"},
                             clear=True), \
             mock.patch.object(yolo_client, "detect", _fake_detect_both), \
             mock.patch.object(yolo_client, "detect_one", _fake_detect_one), \
             mock.patch.object(depth_client, "sample", _fake_sample_depth), \
             contextlib.redirect_stdout(io.StringIO()):
            code = vision_eval.main([
                "--config", config_path, "--captures-dir", self.root,
                "--seed", "42"])
        self.assertEqual(code, 0)
        for pipeline in vision_pipelines.PIPELINES:
            summary_path = os.path.join(
                self.temp.name, "vision_eval_%s_summary.json" % pipeline)
            with open(summary_path) as handle:
                self.assertEqual(json.load(handle)["pipeline"], pipeline)

    def test_main_explicit_pipeline_overrides_environment(self):
        """`--pipeline NAME` keeps the one-pipeline evaluation path."""
        self._write_synthetic_pair()
        summary_path = os.path.join(self.temp.name, "explicit_summary.json")
        with mock.patch.dict(os.environ, {"VISION_PIPELINE": "stereo-net"},
                             clear=True), \
             mock.patch.object(yolo_client, "detect", _fake_detect_both), \
             mock.patch.object(yolo_client, "detect_one", _fake_detect_one), \
             mock.patch.object(depth_client, "sample", _fake_sample_depth), \
             contextlib.redirect_stdout(io.StringIO()):
            code = vision_eval.main([
                "--config", self.config_path, "--captures-dir", self.root,
                "--pipeline", "triangulation",
                "--output-csv", os.path.join(self.temp.name, "explicit.csv"),
                "--results-json", os.path.join(self.temp.name,
                                               "explicit.jsonl"),
                "--summary-json", summary_path])
        self.assertEqual(code, 0)
        with open(summary_path) as handle:
            self.assertEqual(json.load(handle)["pipeline"], "triangulation")
        self.assertFalse(os.path.exists(os.path.join(
            self.temp.name, "explicit_summary_triangulation.json")))

    def test_sigint_handler_raises_cleanup_exception(self):
        """SIGINT is converted into an exception that main() can clean up."""
        with self.assertRaises(vision_eval._SigintInterrupted):
            vision_eval._sigint_handler(signal.SIGINT, None)

    def test_main_removes_new_artifacts_when_sigint_arrives(self):
        self._write_synthetic_pair()
        csv_path = os.path.join(self.temp.name, "interrupted.csv")
        results_path = os.path.join(self.temp.name, "interrupted.jsonl")
        summary_path = os.path.join(self.temp.name, "interrupted.json")
        written = []

        def interrupted(shots, root, config, args, pipeline, outputs, run_key=None):
            written.extend(outputs)
            for path in outputs:
                with open(path, "w") as handle:
                    handle.write("partial")
            raise vision_eval._SigintInterrupted()

        with mock.patch.object(vision_eval, "_evaluate_pipeline",
                               side_effect=interrupted), \
             contextlib.redirect_stdout(io.StringIO()), \
             contextlib.redirect_stderr(io.StringIO()) as errors:
            code = vision_eval.main([
                "--config", self.config_path, "--captures-dir", self.root,
                "--pipeline", "triangulation", "--output-csv", csv_path,
                "--results-json", results_path,
                "--summary-json", summary_path])
        self.assertEqual(code, 130)
        self.assertEqual(len(written), 3)
        for path in written:
            self.assertFalse(os.path.exists(path), path)
        self.assertIn("SIGINT received", errors.getvalue())
        self.assertEqual(self.unload_mock.call_count, 1)

    def test_main_restores_existing_artifacts_when_sigint_arrives(self):
        self._write_synthetic_pair()
        paths = [
            os.path.join(self.temp.name, "existing.csv"),
            os.path.join(self.temp.name, "existing.jsonl"),
            os.path.join(self.temp.name, "existing.json"),
        ]
        originals = {}
        for path in paths:
            with open(path, "w") as handle:
                handle.write("original result")
            originals[path] = "original result"

        def interrupted(shots, root, config, args, pipeline, outputs, run_key=None):
            for path in outputs:
                with open(path, "w") as handle:
                    handle.write("partial result")
            raise KeyboardInterrupt()

        with mock.patch.object(vision_eval, "_evaluate_pipeline",
                               side_effect=interrupted), \
             contextlib.redirect_stdout(io.StringIO()), \
             contextlib.redirect_stderr(io.StringIO()) as errors:
            code = vision_eval.main([
                "--config", self.config_path, "--captures-dir", self.root,
                "--pipeline", "triangulation", "--output-csv", paths[0],
                "--results-json", paths[1], "--summary-json", paths[2]])
        self.assertEqual(code, 130)
        for path in paths:
            with open(path) as handle:
                self.assertEqual(handle.read(), originals[path])
        self.assertIn("restored 3 existing file(s)", errors.getvalue())

    def test_main_reports_configure_failure_without_attempting_unload(self):
        """An unreachable service should not be reported as an unload failure."""
        self._write_synthetic_pair()
        self.configure_mock.side_effect = RuntimeError(
            "detector configure failed")
        self.unload_mock.side_effect = RuntimeError(
            "detector unload failed")

        with contextlib.redirect_stdout(io.StringIO()), \
             contextlib.redirect_stderr(io.StringIO()) as errors:
            with self.assertRaisesRegex(RuntimeError,
                                        "detector configure failed"):
                vision_eval.main([
                    "--config", self.config_path, "--captures-dir", self.root,
                    "--seed", "42"])
        self.unload_mock.assert_not_called()
        self.assertNotIn("Failed to unload", errors.getvalue())

    def test_main_cleans_artifacts_when_unload_fails_during_sigint(self):
        """An unload error must not mask SIGINT artifact cleanup."""
        self._write_synthetic_pair()
        paths = [
            os.path.join(self.temp.name, "sigint_unload.csv"),
            os.path.join(self.temp.name, "sigint_unload.jsonl"),
            os.path.join(self.temp.name, "sigint_unload.json"),
        ]
        self.unload_mock.side_effect = RuntimeError("detector unload failed")

        def interrupted(shots, root, config, args, pipeline, outputs, run_key=None):
            for path in outputs:
                with open(path, "w") as handle:
                    handle.write("partial")
            raise vision_eval._SigintInterrupted()

        with mock.patch.object(vision_eval, "_evaluate_pipeline",
                               side_effect=interrupted), \
             contextlib.redirect_stdout(io.StringIO()), \
             contextlib.redirect_stderr(io.StringIO()) as errors:
            code = vision_eval.main([
                "--config", self.config_path, "--captures-dir", self.root,
                "--pipeline", "triangulation", "--output-csv", paths[0],
                "--results-json", paths[1], "--summary-json", paths[2]])
        self.assertEqual(code, 130)
        for path in paths:
            self.assertFalse(os.path.exists(path), path)
        self.assertIn("Failed to unload host model(s)", errors.getvalue())
        self.assertIn("SIGINT received", errors.getvalue())

    def _use_full_backend_lists(self):
        detectors = ("yolo_world", "yoloe_26", "grounding_dino")
        depths = ("lite_any_stereo", "fast_foundation_stereo", "rt_igevpp")
        for name, value in (("DETECTOR_BACKENDS", detectors),
                            ("DEPTH_BACKENDS", depths)):
            patch = mock.patch.object(vision_config, name, value)
            patch.start()
            self.addCleanup(patch.stop)
        return detectors, depths

    def test_main_runs_full_model_matrix_by_default(self):
        self._write_synthetic_pair()
        detectors, depths = self._use_full_backend_lists()
        events = []

        def configure(pipeline, config):
            events.append((
                "configure", pipeline,
                vision_config.detector_backend(config),
                vision_config.depth_backend(config)
                if pipeline == "stereo-net" else None))

        def unload(pipeline, config):
            events.append((
                "unload", pipeline,
                vision_config.detector_backend(config),
                vision_config.depth_backend(config)
                if pipeline == "stereo-net" else None))
            return {"detector": {"ok": True, "unloaded": True}}

        self.configure_mock.side_effect = configure
        self.unload_mock.side_effect = unload
        with mock.patch.object(yolo_client, "detect", _fake_detect_both), \
             mock.patch.object(yolo_client, "detect_one", _fake_detect_one), \
             mock.patch.object(depth_client, "sample", _fake_sample_depth), \
             contextlib.redirect_stdout(io.StringIO()):
            code = vision_eval.main([
                "--config", self.config_path, "--captures-dir", self.root,
                "--seed", "42"])
        self.assertEqual(code, 0)

        expected = []
        for detector in detectors:
            expected.append(("configure", "triangulation", detector, None))
            expected.append(("unload", "triangulation", detector, None))
        for detector in detectors:
            for depth in depths:
                expected.append(("configure", "stereo-net", detector, depth))
                expected.append(("unload", "stereo-net", detector, depth))
        self.assertEqual(events, expected)

        combined_path = os.path.join(
            self.temp.name, "vision_eval_all_summary.json")
        with open(combined_path) as handle:
            combined = json.load(handle)
        self.assertEqual(len(combined["run_keys"]), 12)
        self.assertEqual(combined["pipelines"],
                         ["triangulation", "stereo-net"])
        self.assertEqual(set(combined["unloads"]),
                         set(combined["run_keys"]))
        self.assertEqual(combined["failed_runs"], [])
        rows, _ = llm_trials.read_csv(combined["trial_csv"])
        self.assertEqual(len(rows), 12)
        methods = [row["method"] for row in rows]
        self.assertEqual(methods.count("triangulation"), 3)
        self.assertEqual(methods.count("stereo-net"), 9)
        for run_key in combined["run_keys"]:
            summary_path = os.path.join(
                self.temp.name, "vision_eval_%s_summary.json" % run_key)
            with open(summary_path) as handle:
                self.assertEqual(json.load(handle)["run_key"], run_key)

    def test_main_matrix_filters_select_one_configuration(self):
        self._write_synthetic_pair()
        self._use_full_backend_lists()
        events = []

        def configure(pipeline, config):
            events.append((pipeline, vision_config.detector_backend(config),
                           vision_config.depth_backend(config)))

        self.configure_mock.side_effect = configure
        summary_path = os.path.join(self.temp.name, "filtered_summary.json")
        with mock.patch.object(yolo_client, "detect", _fake_detect_both), \
             mock.patch.object(yolo_client, "detect_one", _fake_detect_one), \
             mock.patch.object(depth_client, "sample", _fake_sample_depth), \
             contextlib.redirect_stdout(io.StringIO()):
            code = vision_eval.main([
                "--config", self.config_path, "--captures-dir", self.root,
                "--seed", "42", "--pipeline", "stereo-net",
                "--detector", "yoloe-26s-seg", "--depth-model", "rt_igevpp",
                "--summary-json", summary_path])
        self.assertEqual(code, 0)
        self.assertEqual(events, [("stereo-net", "yoloe_26", "rt_igevpp")])
        with open(summary_path) as handle:
            summary = json.load(handle)
        self.assertEqual(summary["detector_backend"], "yoloe_26")
        self.assertEqual(summary["depth_backend"], "rt_igevpp")
        self.assertFalse(os.path.exists(os.path.join(
            self.temp.name, "filtered_summary_stereo-net__yoloe_26__rt_igevpp.json")))

    def test_main_rejects_unknown_model_filter(self):
        self._write_synthetic_pair()
        with contextlib.redirect_stdout(io.StringIO()), \
             contextlib.redirect_stderr(io.StringIO()):
            with self.assertRaisesRegex(ValueError, "Unknown detector"):
                vision_eval.main([
                    "--config", self.config_path, "--captures-dir", self.root,
                    "--detector", "not-a-detector"])

    def test_main_continues_matrix_after_one_configuration_produces_no_rows(self):
        self._write_synthetic_pair()
        self._use_full_backend_lists()
        attempted = []

        def detect_both(left_jpeg, right_jpeg, classes, config):
            backend = vision_config.detector_backend(config)
            attempted.append(backend)
            if backend == "yoloe_26":
                raise RuntimeError("detector inference failed")
            return _fake_detect_both(left_jpeg, right_jpeg, classes, config)

        with mock.patch.object(yolo_client, "detect", detect_both), \
             contextlib.redirect_stdout(io.StringIO()), \
             contextlib.redirect_stderr(io.StringIO()):
            code = vision_eval.main([
                "--config", self.config_path, "--captures-dir", self.root,
                "--seed", "42", "--pipeline", "triangulation"])
        self.assertEqual(code, 1)
        self.assertEqual(attempted, list(vision_config.DETECTOR_BACKENDS))
        self.assertEqual(self.unload_mock.call_count, 3)

        combined_path = os.path.join(
            self.temp.name, "vision_eval_all_summary.json")
        with open(combined_path) as handle:
            combined = json.load(handle)
        self.assertEqual(combined["failed_runs"],
                         ["triangulation__yoloe_26"])
        self.assertEqual(combined["failed_pipelines"], [])
        self.assertEqual(len(combined["run_keys"]), 3)
        self.assertEqual(len(combined["runs"]), 2)
        rows, _ = llm_trials.read_csv(combined["trial_csv"])
        self.assertEqual(len(rows), 2)

    def test_main_cleans_every_config_artifact_when_sigint_arrives(self):
        self._write_synthetic_pair()
        written = []
        keys = []

        def interrupted(shots, root, config, args, pipeline, outputs,
                        run_key=None):
            keys.append(run_key)
            written.extend(outputs)
            for path in outputs:
                with open(path, "w") as handle:
                    handle.write("partial")
            if run_key.endswith("grounding_dino"):
                raise vision_eval._SigintInterrupted()
            return None

        with mock.patch.object(vision_eval, "_evaluate_pipeline",
                               side_effect=interrupted), \
             contextlib.redirect_stdout(io.StringIO()), \
             contextlib.redirect_stderr(io.StringIO()) as errors:
            code = vision_eval.main([
                "--config", self.config_path, "--captures-dir", self.root,
                "--pipeline", "triangulation", "--detector", "yolo_world",
                "--detector", "grounding_dino",
                "--output-csv", os.path.join(self.temp.name, "multi.csv"),
                "--results-json", os.path.join(self.temp.name, "multi.jsonl"),
                "--summary-json", os.path.join(self.temp.name, "multi.json")])
        self.assertEqual(code, 130)
        self.assertEqual(keys, ["triangulation__yolo_world",
                                "triangulation__grounding_dino"])
        self.assertEqual(len(written), 6)
        for path in written:
            self.assertFalse(os.path.exists(path), path)
        self.assertIn("SIGINT received; removed 6 new artifact file(s)",
                      errors.getvalue())
        self.assertEqual(self.unload_mock.call_count, 2)


if __name__ == "__main__":
    unittest.main()
