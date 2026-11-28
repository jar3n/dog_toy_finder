r"""Offline batch evaluation of saved rectified stereo shots.

Captures are written first by ``vision_capture``; this tool replays every saved
shot through every pipeline/model combination, then writes one trial CSV per
run that already contains the operator's ground truth. Every object in a scene
is scored:
the primary target plus each entry in ``ground_truth.additional_objects``. A
scene captured with ``--shots 3`` has three independently scored shots that
share the same operator-measured ground truth for each object. By default each
object also gets an annotated JPEG showing the model's selected box/centre on
the saved rectified eye(s), so a reported location can be visually checked.
A scene labelled ``none`` contains no object, so not detecting anything is the
correct answer even if an older capture recorded a nominal distance.

By default (or with ``--pipeline all``), one invocation runs the full model
matrix against the same captures and the same shuffle seed: every detector for
``triangulation``, then every detector/depth pair for ``stereo-net``. Before each
run, the evaluator tells the already-running host services which models to load.
After each run, it unloads those models before the next run loads its own; the
HTTP services stay running. Use ``--pipeline NAME`` to evaluate one pipeline's
whole model matrix, or ``--detector``/``--depth-model`` to restrict the matrix.
``stereo-net`` also needs the host depth service running.

No live camera topics and no ROS graph are needed. Only the shared detector
config, the saved JPEGs, and the host services (detector, plus the depth service
for ``stereo-net``) are used.

Usage inside the ROS 2 container::

    ros2 run dog_toy_finder_vision vision_eval \
        --captures-dir /workspace/data/vision/captures

Scenes are shuffled first, then the shots within each scene are shuffled. Use
``--seed`` to reproduce an order; the generated seed, scene order, and shot
order are recorded in each summary manifest. Both multi-shot scenes and legacy
flat captures are discovered. ``--pilot`` selects
``/workspace/data/vision/pilot_captures`` for replay input. Every invocation
creates a fresh directory under the shared ``data/vision`` tree and keeps all of
its generated files there; pilot runs use a ``pilot_vision_eval_*`` directory.
Explicit output paths still win.

Default full-matrix outputs (inside a fresh per-invocation directory)::

    vision_eval_<timestamp>_seed_<seed>/
      vision_eval_triangulation__yolo_world_*.{csv,jsonl,json}
      vision_eval_stereo-net__yolo_world__lite_any_stereo_*.{csv,jsonl,json}
      ...one trio for every detector and every detector/depth pair...
      vision_eval_all_trials.csv           combined rows from every matrix run
      vision_eval_all_summary.json         index of all matrix runs
      vision_eval_overlays/<run_key>/...   annotated detection images

With an explicit output path, the run key is inserted before the file extension
(``trials.csv`` becomes ``trials_triangulation__yolo_world.csv``). When only one
configuration is selected, the simpler historic names are kept.

Pass ``--overlays-dir DIR`` to move the annotated images or ``--no-overlays`` to
skip them. If interrupted with Ctrl+C, the evaluator unloads the host models and
removes any output files and annotated images created by that run; files that
already existed before the run are restored instead of deleted.
"""

import argparse
import json
import math
import os
import random
import re
import secrets
import signal
import sys
from datetime import datetime

from . import depth_client, vision_config, vision_overlay, \
    vision_pipelines, yolo_client

# Both packages are installed together in the ROS workspace. The fallback lets
# the tool run from a source checkout in a plain Python environment, where the
# outer ROS package directory is a namespace package rather than importable.
try:
    from dog_toy_finder_data import llm_trials
except ImportError:  # pragma: no cover - only used outside an installed workspace
    _SRC_ROOT = os.path.abspath(os.path.join(
        os.path.dirname(os.path.abspath(__file__)), "..", ".."))
    sys.path.insert(0, _SRC_ROOT)
    sys.path.insert(0, os.path.join(
        _SRC_ROOT, "dog_toy_finder_data", "dog_toy_finder_data"))
    try:
        from dog_toy_finder_data import llm_trials
    except ImportError:
        import llm_trials


def _is_shot_dir(path):
    """Return True when a directory holds one complete rectified stereo shot."""
    return all(os.path.isfile(os.path.join(path, name))
               for name in ("left.jpg", "right.jpg", "meta.json"))


def _read_meta(path):
    with open(os.path.join(path, "meta.json")) as handle:
        return json.load(handle)


def _meta_run_id(meta, path):
    """Use the recorded run id, falling back to the parent run directory."""
    value = meta.get("run_id")
    if value:
        return str(value)
    if path and re.match(r"^shot_\d+$", os.path.basename(path)):
        return os.path.basename(os.path.dirname(os.path.dirname(path)))
    return os.path.basename(os.path.dirname(path)) if path else "captures"


def _scene_id(meta, path=None):
    """Return the scene key shared by all shots of one capture scene."""
    value = meta.get("scene_id") or meta.get("capture_id")
    if value:
        return str(value)
    if path:
        base = os.path.basename(path)
        if re.match(r"^shot_\d+$", base):
            return os.path.basename(os.path.dirname(path))
        return base
    return "captures"


def _object_label(value):
    """Return a label from an additional-object entry or a plain string."""
    if isinstance(value, dict):
        value = (value.get("label") or value.get("name")
                 or value.get("target"))
    return str(value or "").strip()


# ``none`` is the operator's convention for a scene with no toy in it. Older
# captures may still record a nominal distance for such a scene, so the evaluator
# treats the label itself as authoritative and scores non-detection as correct.
_ABSENT_TARGETS = {"none", "nothing", "no object", "no toy"}


def _absent_target_ground_truth(target, ground_truth):
    """Return ground truth with no measurable target for a ``none`` scene."""
    if str(target or "").strip().lower() not in _ABSENT_TARGETS:
        return ground_truth
    truth = dict(ground_truth or {})
    truth["target_visible"] = False
    for key in ("distance_m", "center_offset_m", "lateral_bearing_deg"):
        truth.pop(key, None)
    return truth


def scene_objects(meta):
    """Return every labelled object to score in one shot's metadata.

    The primary target uses the scene-level ground truth. Additional objects
    come from ``ground_truth.additional_objects``; legacy captures may store
    bare labels instead of per-object dictionaries. A stable ``object_id``
    keeps repeated labels in one shot separate without changing the trial CSV
    schema: it suffixes each additional object's ``ask_id`` (and ``trial_id``),
    while the primary object keeps the historic shot ID. A ``none`` label is
    treated as an absent target even if older captures recorded a distance.
    """
    ground_truth = meta.get("ground_truth")
    if not isinstance(ground_truth, dict):
        ground_truth = {}
    objects = []
    primary = _object_label(meta.get("target"))
    if primary:
        objects.append({
            "object_id": "primary",
            "role": "primary",
            "label": primary,
            "target": primary,
            "ground_truth": _absent_target_ground_truth(primary, ground_truth),
        })

    extras = ground_truth.get("additional_objects") or []
    if isinstance(extras, (str, dict)):
        extras = [extras]
    for index, item in enumerate(extras, 1):
        label = _object_label(item)
        if not label:
            continue
        object_ground_truth = dict(item) if isinstance(item, dict) else {}
        # Additional objects are captured as present; older bare-label entries
        # have no numeric truth, but can still be checked for visibility.
        object_ground_truth.setdefault("target_visible", True)
        for key in ("obstacle_ahead", "notes", "occlusion_percent",
                    "visible_side"):
            if key in ground_truth and key not in object_ground_truth:
                object_ground_truth[key] = ground_truth[key]
        object_ground_truth = _absent_target_ground_truth(
            label, object_ground_truth)
        objects.append({
            "object_id": "additional_%02d" % index,
            "role": "additional",
            "label": label,
            "target": label,
            "ground_truth": object_ground_truth,
        })
    return objects


def _shuffle_scenes_and_shots(selected, rng):
    """Order shots by shuffled scene, then shuffled shots within each scene."""
    groups = {}
    for path, meta in selected:
        key = (_meta_run_id(meta, path), _scene_id(meta, path))
        groups.setdefault(key, []).append(path)
    keys = list(groups)
    rng.shuffle(keys)
    ordered = []
    for key in keys:
        shots = groups[key]
        rng.shuffle(shots)
        ordered.extend(shots)
    return ordered


def _as_int(value, default=1):
    try:
        return int(value)
    except (TypeError, ValueError):
        return default


def iter_captures(root, run_id=None, capture=None, rng=None):
    """Yield complete shot directories, optionally shuffled by ``rng``.

    ``vision_capture`` writes multi-shot scenes as ``<capture_id>/shot_NN/``;
    older single-shot captures keep ``left.jpg`` and ``meta.json`` directly in
    ``<capture_id>/``. Both layouts are discovered here. ``--capture`` may point
    at either one shot directory or a whole scene directory.

    Discovery is sorted so the set of shots is deterministic; ``main`` supplies
    a seeded random generator so scenes and the shots inside each scene are
    shuffled reproducibly. Callers that omit ``rng`` keep the sorted order
    (useful for tests and tooling that needs a stable listing).
    """
    if capture:
        start = os.path.abspath(os.path.expanduser(capture))
        if _is_shot_dir(start):
            paths = [start]
        else:
            paths = []
            for current, directories, files in os.walk(start):
                directories.sort()
                if _is_shot_dir(current):
                    paths.append(current)
    else:
        root = os.path.abspath(os.path.expanduser(root))
        paths = []
        for current, directories, files in os.walk(root):
            directories.sort()
            if _is_shot_dir(current):
                paths.append(current)
    paths = sorted(paths)

    selected = []
    for path in paths:
        try:
            meta = _read_meta(path)
        except (OSError, ValueError):
            continue
        if run_id and _meta_run_id(meta, path) != run_id:
            continue
        selected.append((path, meta))
    if rng is not None:
        ordered = _shuffle_scenes_and_shots(selected, rng)
    else:
        ordered = [path for path, _ in selected]
    for path in ordered:
        yield path


def shot_id(meta, path=None):
    """Return the pairing key for one shot.

    Flat legacy captures keep their ``capture_id`` as the ID. Multi-shot scenes
    append ``_shot_NN`` so every shot is paired across models without two
    shots of the same scene colliding in the trial CSV.
    """
    fallback = os.path.basename(os.path.dirname(path)) if path else "capture"
    capture_id = str(meta.get("capture_id") or meta.get("scene_id") or fallback)
    index = meta.get("shot_index")
    count = _as_int(meta.get("shot_count"), 1)
    if count > 1 and index not in (None, ""):
        return "%s_shot_%02d" % (capture_id, _as_int(index))
    return capture_id


def _image_relative_path(meta, path, eye):
    """Return the saved JPEG path relative to the captures root."""
    fallback = os.path.basename(os.path.dirname(path)) if path else "capture"
    capture_id = str(meta.get("capture_id") or meta.get("scene_id") or fallback)
    run_id = _meta_run_id(meta, path)
    index = meta.get("shot_index")
    count = _as_int(meta.get("shot_count"), 1)
    if count > 1 and index not in (None, ""):
        shot = "shot_%02d" % _as_int(index)
        return os.path.join(run_id, capture_id, shot, eye + ".jpg")
    return os.path.join(run_id, capture_id, eye + ".jpg")


def load_capture(path):
    """Load a capture's metadata and the two rectified JPEG byte strings."""
    with open(os.path.join(path, "meta.json")) as handle:
        meta = json.load(handle)
    images = {}
    for eye in ("left", "right"):
        with open(os.path.join(path, "%s.jpg" % eye), "rb") as handle:
            images[eye + "_jpeg"] = handle.read()
    return meta, images


def evaluate_capture(path, config, pipeline=None, client=None,
                     depth_client=None):
    """Replay one shot for every object and return a /vision/result-style dict.

    Top-level fields describe the shot; ``result["objects"]`` holds one entry
    per scored object with its own ``id``, target, ground truth, and pipeline
    answers. The flat ``results`` list keeps the older single-shot shape for
    inspection tools.
    """
    meta, images = load_capture(path)
    name = vision_pipelines.pipeline_name(pipeline, config)
    capture_id = str(meta.get("capture_id") or os.path.basename(path))
    scene_id = str(meta.get("scene_id") or capture_id)
    base_id = shot_id(meta, path)
    result = {
        "id": base_id,
        "scene_id": scene_id,
        "shot_index": _as_int(meta.get("shot_index"), 1),
        "shot_count": _as_int(meta.get("shot_count"), 1),
        "target": str(meta.get("target") or ""),
        "pipeline": name,
        "models": [],
        "objects": [],
        "results": [],
        "stereo": True,
        "image_source": "rectified_color",
        "image": _image_relative_path(meta, path, "left"),
        "capture_dir": path,
    }
    for obj in scene_objects(meta):
        entries = vision_pipelines.run_pipeline(
            name, obj["target"], images["left_jpeg"], images["right_jpeg"],
            config, client=client, depth_client=depth_client)
        # The primary object keeps the historic shot ID so existing CSVs and
        # paired analyses remain comparable; additional objects get a suffix.
        suffix = "" if obj["role"] == "primary" else "__%s" % obj["object_id"]
        object_result = dict(result)
        object_result.update({
            "id": base_id + suffix,
            "shot_id": base_id,
            "object_id": obj["object_id"],
            "object_role": obj["role"],
            "label": obj["label"],
            "target": obj["target"],
            "ground_truth": obj["ground_truth"],
            "objects": [],
            "results": entries,
            "models": [entry.get("model", "unknown") for entry in entries],
        })
        result["objects"].append(object_result)
        result["results"].extend(entries)
    result["models"] = list(dict.fromkeys(
        entry.get("model", "unknown") for entry in result["results"]))
    return result, meta


def _default_output(directory, name):
    return os.path.join(directory, name)


def _requested_pipelines(explicit=None):
    """Return the pipelines one evaluator invocation should run.

    Omitting ``--pipeline`` (or passing ``all``) runs every known pipeline in the
    canonical order. An explicit pipeline name keeps the older one-pipeline
    behaviour. Environment/YAML pipeline selection governs the live node; the
    offline evaluator is intentionally all-pipeline by default.
    """
    value = "" if explicit is None else str(explicit).strip().lower()
    if value in ("", "all", "*"):
        return list(vision_pipelines.PIPELINES)
    return [vision_pipelines.pipeline_name(value)]


def _with_pipeline_suffix(path, pipeline):
    """Return ``path`` with ``_pipeline`` inserted before its extension."""
    if not path:
        return path
    base, extension = os.path.splitext(path)
    return "%s_%s%s" % (base, pipeline, extension)


def _selected_backends(values, resolver, available):
    """Resolve optional repeatable CLI filters to a unique backend list."""
    if not values:
        return list(available)
    return list(dict.fromkeys(resolver(value) for value in values))


def _run_key(pipeline, detector, depth=None, include_models=True):
    """Build a filesystem-safe run key for one pipeline/model combination."""
    parts = [pipeline]
    if include_models:
        parts.append(detector)
        if pipeline == vision_pipelines.STEREO_NET:
            parts.append(depth)
    return "__".join(part for part in parts if part)


def _matrix_runs(pipelines, config, args):
    """Return every ``(pipeline, config, run_key)`` combination to evaluate.

    ``triangulation`` needs one detector; ``stereo-net`` needs a detector and a
    depth model. Omitted CLI filters mean all known backends, so the default
    invocation covers the whole matrix. The caller adds model names to each key
    when more than one configuration per pipeline is present.
    """
    detectors = _selected_backends(
        args.detector, vision_config.canonical_detector_backend,
        vision_config.DETECTOR_BACKENDS)
    depths = _selected_backends(
        args.depth_model, vision_config.canonical_depth_backend,
        vision_config.DEPTH_BACKENDS)
    runs = []
    for pipeline in pipelines:
        for detector in detectors:
            if pipeline == vision_pipelines.STEREO_NET:
                for depth in depths:
                    runs.append({
                        "pipeline": pipeline,
                        "detector": detector,
                        "depth": depth,
                        "config": vision_config.with_model_selection(
                            config, detector=detector, depth=depth),
                        "key": pipeline,
                    })
            else:
                runs.append({
                    "pipeline": pipeline,
                    "detector": detector,
                    "depth": None,
                    "config": vision_config.with_model_selection(
                        config, detector=detector),
                    "key": pipeline,
                })
    return runs


def _matrix_mode(runs):
    """Return True when at least one pipeline has multiple model configs."""
    pipelines = {run["pipeline"] for run in runs}
    return len(runs) > len(pipelines)


def _log(message):
    """Print progress immediately so long model calls do not look stalled."""
    print(message, flush=True)


def _pipeline_status(pipeline, config, detector=None, depth=None):
    """Describe the active pipeline configuration for progress messages."""
    detector = (detector
                or vision_config.get(config, "open_vocab", "name")
                or "unknown")
    parts = ["pipeline=%s" % pipeline, "detector=%s" % detector]
    if pipeline == vision_pipelines.STEREO_NET:
        depth = (depth
                 or vision_config.get(config, "stereo-net", "name")
                 or "unknown")
        parts.append("depth=%s" % depth)
    return " ".join(parts)


def _reported_models(result, pipeline):
    """Collect model names actually reported by one shot's pipeline answers."""
    models = {}
    for entry in result.get("results", []):
        if pipeline == vision_pipelines.STEREO_NET:
            models["depth"] = models.get("depth") or entry.get("model")
            models["detector"] = (models.get("detector")
                                  or entry.get("detector_model"))
        else:
            models["detector"] = models.get("detector") or entry.get("model")
    return models


def _configure_pipeline(pipeline, config):
    """Tell the host services which models ``pipeline`` should use.

    The HTTP processes are started without a model selection, so this must run
    before the first shot of each pipeline.
    """
    if pipeline == vision_pipelines.STEREO_NET:
        depth_client.configure(config)
    yolo_client.configure(config)


def _unload_pipeline(pipeline, config):
    """Release the host models used by ``pipeline`` after its evaluation.

    The host HTTP services stay alive, but their loaded detector/depth models and
    caches are dropped. The next pipeline therefore starts with fresh model
    loads instead of sharing weights with the previous configuration.
    ``stereo-net`` also uses the detector, so both host services are unloaded.
    """
    status = {}
    if pipeline == vision_pipelines.STEREO_NET:
        status["depth"] = depth_client.unload(config)
    status["detector"] = yolo_client.unload(config)
    return status


def _resource_metric_clients(pipeline):
    """Return the host service processes contributing to this pipeline."""
    clients = [("detector", yolo_client)]
    if pipeline == vision_pipelines.STEREO_NET:
        clients.append(("depth", depth_client))
    return clients


def _begin_resource_metrics(pipeline, config):
    """Reset per-process metric windows; never block a run if metrics fail."""
    result = {
        "sampling": {"interval_s": 1.0, "gpu_interval_s": 5.0},
        "processes": {},
    }
    for label, client in _resource_metric_clients(pipeline):
        try:
            client.reset_metrics(config)
            result["processes"][label] = {"reset_ok": True}
        except Exception as error:
            result["processes"][label] = {
                "reset_ok": False,
                "available": False,
                "error": str(error),
            }
    return result


def _finish_resource_metrics(pipeline, config, result):
    """Collect CPU/RAM/GPU usage for each host service process in this run."""
    for label, client in _resource_metric_clients(pipeline):
        entry = result.setdefault("processes", {}).setdefault(label, {})
        try:
            body = client.metrics(config)
            body.pop("ok", None)
            entry.update(body)
        except Exception as error:
            entry.update({"available": False, "error": str(error)})
    return result


DETECTION_SCORE_WEIGHT = 0.65
RESOURCE_SCORE_WEIGHT = 0.35
RESOURCE_METRIC_PATHS = (
    ("detector_cpu", ("detector", "cpu", "percent_avg")),
    ("detector_ram", ("detector", "ram", "rss_mb_peak")),
    ("detector_gpu_memory", ("detector", "gpu", "process_memory_mb_peak")),
    ("depth_cpu", ("depth", "cpu", "percent_avg")),
    ("depth_ram", ("depth", "ram", "rss_mb_peak")),
    ("depth_gpu_memory", ("depth", "gpu", "process_memory_mb_peak")),
)
RESOURCE_CSV_FIELDS = (
    ("detector_cpu_percent_avg", ("detector", "cpu", "percent_avg")),
    ("detector_cpu_percent_peak", ("detector", "cpu", "percent_peak")),
    ("detector_ram_rss_mb_avg", ("detector", "ram", "rss_mb_avg")),
    ("detector_ram_rss_mb_peak", ("detector", "ram", "rss_mb_peak")),
    ("detector_gpu_memory_mb_avg", ("detector", "gpu", "process_memory_mb_avg")),
    ("detector_gpu_memory_mb_peak", ("detector", "gpu", "process_memory_mb_peak")),
    ("detector_gpu_utilization_percent_avg",
     ("detector", "gpu", "device_utilization_percent_avg")),
    ("detector_gpu_utilization_percent_peak",
     ("detector", "gpu", "device_utilization_percent_peak")),
    ("depth_cpu_percent_avg", ("depth", "cpu", "percent_avg")),
    ("depth_cpu_percent_peak", ("depth", "cpu", "percent_peak")),
    ("depth_ram_rss_mb_avg", ("depth", "ram", "rss_mb_avg")),
    ("depth_ram_rss_mb_peak", ("depth", "ram", "rss_mb_peak")),
    ("depth_gpu_memory_mb_avg", ("depth", "gpu", "process_memory_mb_avg")),
    ("depth_gpu_memory_mb_peak", ("depth", "gpu", "process_memory_mb_peak")),
    ("depth_gpu_utilization_percent_avg",
     ("depth", "gpu", "device_utilization_percent_avg")),
    ("depth_gpu_utilization_percent_peak",
     ("depth", "gpu", "device_utilization_percent_peak")),
)


def _finite_number(value):
    """Return a finite float or None for blanks and non-numeric values."""
    try:
        number = float(value)
    except (TypeError, ValueError):
        return None
    return number if math.isfinite(number) else None


def _resource_metric_value(processes, path):
    value = processes
    for key in path:
        if not isinstance(value, dict):
            return None
        value = value.get(key)
        if value is None:
            return None
    return _finite_number(value)


def _resource_csv_values(manifest):
    """Return flat per-process resource columns for a run's trial rows."""
    processes = ((manifest.get("resource_metrics") or {}).get("processes")
                 or {})
    values = {}
    for field, path in RESOURCE_CSV_FIELDS:
        number = _resource_metric_value(processes, path)
        values[field] = "" if number is None else "%.3f" % number
    return values


def _resource_component_values(manifest):
    """Extract the comparable low-is-better resource values for one run."""
    processes = ((manifest.get("resource_metrics") or {}).get("processes")
                 or {})
    values = {name: _resource_metric_value(processes, path)
              for name, path in RESOURCE_METRIC_PATHS}
    # GPU utilization is device-wide, so record it once rather than once per
    # service process. Prefer the detector process, then the depth process.
    for label in ("detector", "depth"):
        utilization = _resource_metric_value(
            processes, (label, "gpu", "device_utilization_percent_avg"))
        if utilization is not None:
            values["gpu_utilization"] = utilization
            break
    return values


def _resource_efficiencies(manifests):
    """Normalize resource usage across runs; best gets 1.0, worst gets 0.0."""
    vectors = {}
    for index, manifest in enumerate(manifests):
        key = manifest.get("run_key", str(index))
        vectors[key] = _resource_component_values(manifest)
    normalized = {key: {} for key in vectors}
    for component in sorted({name for vector in vectors.values()
                             for name, value in vector.items()
                             if value is not None}):
        pairs = [(key, vector[component]) for key, vector in vectors.items()
                 if vector.get(component) is not None]
        if not pairs:
            continue
        low = min(value for _, value in pairs)
        high = max(value for _, value in pairs)
        for key, value in pairs:
            normalized[key][component] = (
                1.0 if high <= low else (high - value) / (high - low))
    efficiencies = {}
    for key, scores in normalized.items():
        efficiencies[key] = (round(sum(scores.values()) / len(scores), 3)
                             if scores else None)
    return vectors, normalized, efficiencies


def _with_fields(fields, additions):
    result = list(fields or [])
    for name in additions:
        if name not in result:
            result.append(name)
    return result


def _apply_resource_scoring(manifests, args):
    """Add per-process usage, efficiency, and 65/35 overall score to runs."""
    vectors, normalized, efficiencies = _resource_efficiencies(manifests)
    for manifest in manifests:
        run_key = manifest.get("run_key")
        efficiency = efficiencies.get(run_key)
        csv_values = _resource_csv_values(manifest)
        rows, fields = llm_trials.read_csv(manifest["trial_csv"])
        for row in rows:
            row.update(csv_values)
            detection = _finite_number(row.get("score"))
            if efficiency is None:
                row["resource_efficiency"] = ""
                row["overall_score"] = detection if detection is not None else ""
            else:
                row["resource_efficiency"] = "%.3f" % efficiency
                row["overall_score"] = "%.3f" % (
                    DETECTION_SCORE_WEIGHT * (detection or 0.0)
                    + RESOURCE_SCORE_WEIGHT * efficiency)
        fields = _with_fields(
            fields,
            tuple(name for name, _ in RESOURCE_CSV_FIELDS)
            + ("resource_efficiency", "overall_score"))
        llm_trials.write_csv(manifest["trial_csv"], rows, fields)
        manifest["resource_scoring"] = {
            "weights": {
                "detection": DETECTION_SCORE_WEIGHT,
                "resources": RESOURCE_SCORE_WEIGHT,
            },
            "efficiency": efficiency,
            "raw_usage": vectors.get(run_key, {}),
            "component_efficiencies": normalized.get(run_key, {}),
        }
        manifest["summary"] = llm_trials.aggregate(
            rows, args.tolerance, args.bearing_tolerance)
        with open(manifest["summary_json"], "w") as handle:
            json.dump(manifest, handle, indent=2)
    return {
        "weights": {
            "detection": DETECTION_SCORE_WEIGHT,
            "resources": RESOURCE_SCORE_WEIGHT,
        },
        "components": list(RESOURCE_METRIC_PATHS) + [
            ("gpu_utilization", ("gpu", "device_utilization_percent_avg"))],
        "efficiencies": efficiencies,
    }


def _pipeline_outputs(args, output_root, run_key, multiple_runs):
    """Return (trial CSV, results JSONL, summary JSON) for one matrix run."""
    if not multiple_runs:
        return (
            args.output_csv or _default_output(
                output_root, "vision_eval_trials.csv"),
            args.results_json or _default_output(
                output_root, "vision_eval_results.jsonl"),
            args.summary_json or _default_output(
                output_root, "vision_eval_summary.json"))
    return (
        _with_pipeline_suffix(args.output_csv, run_key) if args.output_csv
        else _default_output(output_root,
                             "vision_eval_%s_trials.csv" % run_key),
        _with_pipeline_suffix(args.results_json, run_key) if args.results_json
        else _default_output(output_root,
                             "vision_eval_%s_results.jsonl" % run_key),
        _with_pipeline_suffix(args.summary_json, run_key) if args.summary_json
        else _default_output(output_root,
                             "vision_eval_%s_summary.json" % run_key))


def _all_summary_output(args, output_root):
    """Return the manifest path tying together an all-pipeline run."""
    if args.summary_json:
        return _with_pipeline_suffix(args.summary_json, "all")
    return _default_output(output_root, "vision_eval_all_summary.json")


def _all_trials_output(args, output_root):
    """Return the combined CSV path for an all-pipeline run."""
    if args.output_csv:
        return _with_pipeline_suffix(args.output_csv, "all")
    return _default_output(output_root, "vision_eval_all_trials.csv")


def _is_pilot_capture_root(path):
    """Recognise a pilot capture tree even without an explicit ``--pilot``."""
    return "pilot_captures" in os.path.abspath(path).split(os.sep)


def _capture_root(path):
    """Infer the captures root from an explicit shot or scene directory."""
    path = os.path.abspath(os.path.expanduser(path))
    if re.match(r"^shot_\d+$", os.path.basename(path)):
        return os.path.dirname(os.path.dirname(os.path.dirname(path)))
    return os.path.dirname(os.path.dirname(path))


def _build_parser():
    parser = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--captures-dir", default=None,
                        help="capture root (default: data/vision/captures, "
                             "or data/vision/pilot_captures with --pilot)")
    parser.add_argument("--pilot", action="store_true",
                        help="read pilot captures and name the fresh output "
                             "directory pilot_vision_eval_* (explicit paths win)")
    parser.add_argument("--capture", default=None,
                        help="evaluate one shot directory or a whole scene "
                             "directory with all of its shots")
    parser.add_argument("--run-id", default=None,
                        help="only evaluate captures from this run id")
    parser.add_argument("--config", default=None, help="detector YAML path")
    parser.add_argument("--pipeline", default=None,
                        help="vision pipeline: triangulation|stereo-net|all "
                             "(default: all; NAME evaluates one pipeline only)")
    parser.add_argument("--detector", action="append", default=None,
                        help="restrict the detector matrix to this backend "
                             "(repeatable; default: all detectors)")
    parser.add_argument("--depth-model", action="append", default=None,
                        help="restrict the stereo-net depth matrix to this "
                             "backend or weights name (repeatable; default: "
                             "all depth models)")
    parser.add_argument("--tolerance", type=float, default=0.25,
                        help="distance tolerance in metres")
    parser.add_argument("--bearing-tolerance", type=float, default=5.0,
                        help="lateral bearing tolerance in degrees")
    parser.add_argument("--limit", type=int, default=0,
                        help="stop after this many shots (0 = all)")
    parser.add_argument("--seed", type=int, default=None,
                        help="scene/shot shuffle seed (default: random; "
                             "recorded in the summary manifest)")
    parser.add_argument("--output-csv", default=None, help="trial CSV path")
    parser.add_argument("--results-json", default=None, help="full results JSONL")
    parser.add_argument("--summary-json", default=None, help="aggregate JSON path")
    parser.add_argument("--overlays-dir", default=None,
                        help="directory for annotated detection images "
                             "(default: vision_eval_overlays beside outputs)")
    parser.add_argument("--no-overlays", action="store_true",
                        help="do not write annotated detection images")
    parser.add_argument("--json", action="store_true",
                        help="print the per-model summary as JSON")
    return parser


def _evaluate_pipeline(shots, root, config, args, pipeline, outputs,
                       run_key=None):
    """Evaluate one pipeline/config over the shared order and write outputs."""
    run_key = run_key or pipeline
    output_csv, results_json, summary_json = outputs
    rows = []
    results = []
    scene_order = []
    shots_per_scene = {}
    objects_per_scene = {}
    objects_evaluated = 0
    detector_model = None
    depth_model = None
    overlays = []
    save_overlays = bool(getattr(args, "save_overlays", True))
    overlays_dir = getattr(args, "overlays_dir", None)
    artifacts = getattr(args, "artifact_tracker", None)
    _log("[eval] starting %s tolerance=%.3f bearing_tolerance=%.3f"
         % (_pipeline_status(pipeline, config), args.tolerance,
            args.bearing_tolerance))
    resource_metrics = _begin_resource_metrics(pipeline, config)
    for path in shots:
        try:
            shot_meta = _read_meta(path)
        except (OSError, ValueError):
            shot_meta = {}
        scene_id = _scene_id(shot_meta, path)
        shot_label = shot_id(shot_meta, path)
        _log("[eval] processing %s scene=%s shot=%s"
             % (_pipeline_status(pipeline, config, detector_model,
                                 depth_model),
                scene_id, shot_label))
        try:
            result, meta = evaluate_capture(path, config, pipeline)
        except Exception as error:
            print("Failed to replay %s with %s: %s"
                  % (path, pipeline, error), file=sys.stderr)
            continue
        reported = _reported_models(result, pipeline)
        detector_model = reported.get("detector") or detector_model
        depth_model = reported.get("depth") or depth_model
        results.append(result)
        scene_id = result.get("scene_id") or "captures"
        if scene_id not in shots_per_scene:
            scene_order.append(scene_id)
            shots_per_scene[scene_id] = 0
        shots_per_scene[scene_id] += 1
        ground_truth = meta.get("ground_truth") or {}
        object_results = result.get("objects")
        if not object_results:
            # Older replay helpers may still return the flat shot-level shape.
            object_results = [{
                "id": result.get("id", ""),
                "target": result.get("target", ""),
                "ground_truth": ground_truth,
                "results": result.get("results", []),
            }]
        if save_overlays and overlays_dir:
            for object_result in object_results:
                try:
                    made = vision_overlay.write_object_overlays(
                        path, object_result, config, overlays_dir, run_key,
                        root, artifacts=artifacts)
                except Exception as error:
                    print("Failed to write detection overlay for %s: %s"
                          % (object_result.get("id", shot_label), error),
                          file=sys.stderr)
                    continue
                object_result["overlays"] = made
                overlays.extend(made.values())
        objects_evaluated += len(object_results)
        objects_per_scene[scene_id] = (
            objects_per_scene.get(scene_id, 0) + len(object_results))
        for object_result in object_results:
            object_ground_truth = object_result.get("ground_truth", ground_truth)
            for entry in object_result.get("results", []):
                model = entry.get("model") or "unknown"
                rows.append(llm_trials.vision_row(
                    object_result, entry, model,
                    meta.get("run_id") or "captures", args.tolerance,
                    ground_truth=object_ground_truth,
                    bearing_tolerance=args.bearing_tolerance))

    if not rows:
        _log("[eval] finished %s shots=%d scenes=%d objects=%d rows=0"
             % (_pipeline_status(pipeline, config, detector_model,
                                 depth_model),
                len(shots), len(scene_order), objects_evaluated))
        print("No model rows produced for %s" % pipeline, file=sys.stderr)
        return None
    llm_trials.write_csv(output_csv, rows, llm_trials.VISION_FIELDS)
    os.makedirs(os.path.dirname(os.path.abspath(results_json)), exist_ok=True)
    with open(results_json, "w") as handle:
        for result in results:
            handle.write(json.dumps(result) + "\n")

    summaries = llm_trials.aggregate(
        rows, args.tolerance, args.bearing_tolerance)
    resource_metrics = _finish_resource_metrics(
        pipeline, config, resource_metrics)
    manifest = {
        "kind": "vision_eval",
        "created_at": datetime.now().isoformat(timespec="seconds"),
        "captures_dir": root,
        # `captures` and `capture_order` are retained for older tooling; each
        # entry is now one shot, which may be one of several in a scene.
        "captures": len(shots),
        "capture_order": [os.path.relpath(path, root) for path in shots],
        "shots": len(shots),
        "shot_order": [os.path.relpath(path, root) for path in shots],
        "scenes": len(scene_order),
        "scene_order": scene_order,
        "shots_per_scene": shots_per_scene,
        "objects": objects_evaluated,
        "objects_per_scene": objects_per_scene,
        "shuffle_seed": args.seed,
        "rows": len(rows),
        "pipeline": pipeline,
        "run_key": run_key,
        "detector_backend": vision_config.detector_backend(config),
        "depth_backend": (vision_config.depth_backend(config)
                          if pipeline == vision_pipelines.STEREO_NET else None),
        "models": sorted({row["model"] for row in rows}),
        "distance_tolerance": args.tolerance,
        "bearing_tolerance": args.bearing_tolerance,
        "config_path": config.get("config_path"),
        "trial_csv": output_csv,
        "results_json": results_json,
        "summary_json": summary_json,
        "overlays_dir": overlays_dir if save_overlays else None,
        "overlay_count": len(overlays),
        "overlay_images": overlays,
        "resource_metrics": resource_metrics,
        "summary": summaries,
    }
    os.makedirs(os.path.dirname(os.path.abspath(summary_json)), exist_ok=True)
    with open(summary_json, "w") as handle:
        json.dump(manifest, handle, indent=2)

    _log("[eval] finished %s shots=%d scenes=%d objects=%d rows=%d "
         "overlays=%d csv=%s"
         % (_pipeline_status(pipeline, config, detector_model, depth_model),
            len(shots), len(scene_order), objects_evaluated, len(rows),
            len(overlays), output_csv))
    return manifest


class _SigintInterrupted(BaseException):
    """Raised by the SIGINT handler so the run can clean up before returning.

    This deliberately derives from BaseException, not Exception: per-shot and
    per-pipeline error handlers catch Exception so one bad capture cannot stop
    the batch, and SIGINT must bypass those handlers to reach main().
    """


def _sigint_handler(signum, frame):
    """Turn Ctrl+C into a normal cleanup path instead of an abrupt exit."""
    raise _SigintInterrupted()


class _ArtifactTracker:
    """Snapshot output paths so an interrupted run leaves no new artifacts."""

    def __init__(self):
        self._snapshots = {}
        self._directories = {}

    def track_dir(self, path):
        """Remember a directory so interrupt cleanup can remove it if empty."""
        absolute = os.path.abspath(path)
        if absolute not in self._directories:
            self._directories[absolute] = os.path.isdir(absolute)

    def track_new_dir(self, path):
        """Remember a directory this invocation created for SIGINT cleanup."""
        self._directories[os.path.abspath(path)] = False

    def track(self, *paths):
        """Remember whether each output file existed before this run."""
        for path in paths:
            absolute = os.path.abspath(path)
            if absolute in self._snapshots:
                continue
            try:
                with open(absolute, "rb") as handle:
                    self._snapshots[absolute] = (True, handle.read())
            except FileNotFoundError:
                self._snapshots[absolute] = (False, None)
            except OSError:
                # A directory or unreadable path is not ours to remove/restore.
                self._snapshots[absolute] = (True, None)

    def cleanup(self):
        """Delete new artifacts and restore files that existed before the run."""
        removed = 0
        restored = 0
        for path, (existed, data) in self._snapshots.items():
            try:
                if existed:
                    if data is not None:
                        directory = os.path.dirname(path)
                        if directory:
                            os.makedirs(directory, exist_ok=True)
                        with open(path, "wb") as handle:
                            handle.write(data)
                        restored += 1
                elif os.path.exists(path):
                    os.remove(path)
                    removed += 1
            except OSError as error:
                print("Could not clean partial artifact %s: %s"
                      % (path, error), file=sys.stderr)
        self._snapshots.clear()
        # Deepest first so nested overlay directories can be removed too.
        for path, existed in sorted(
                self._directories.items(),
                key=lambda item: item[0].count(os.sep), reverse=True):
            if existed or not os.path.isdir(path):
                continue
            try:
                os.rmdir(path)
            except OSError:
                # A directory with pre-existing contents is not ours to remove.
                pass
        self._directories.clear()
        return removed, restored

    def commit(self):
        """Forget snapshots after a successful run; keep the written outputs."""
        self._snapshots.clear()
        self._directories.clear()


def _run(args, artifacts):
    """Evaluate every requested pipeline/model combination and return a code."""
    config = vision_config.load_config(args.config)
    pipelines = _requested_pipelines(args.pipeline)
    runs = _matrix_runs(pipelines, config, args)
    matrix_mode = _matrix_mode(runs)
    if matrix_mode:
        for run in runs:
            run["key"] = _run_key(run["pipeline"], run["detector"],
                                  run["depth"], include_models=True)
    multiple_runs = len(runs) > 1
    if args.captures_dir:
        root = os.path.abspath(os.path.expanduser(args.captures_dir))
    elif args.capture:
        root = _capture_root(args.capture)
    else:
        root = vision_config.default_capture_dir(pilot=args.pilot)
    seed = args.seed if args.seed is not None else secrets.randbelow(2 ** 32)
    args.seed = seed
    rng = random.Random(seed)
    shots = list(iter_captures(root, args.run_id, args.capture, rng=rng))
    if args.limit:
        shots = shots[:args.limit]
    if not shots:
        print("No shots found under %s" % root, file=sys.stderr)
        return 1

    # Every invocation gets its own directory under the shared data tree so
    # successive runs never overwrite each other. Pilot runs get a distinct
    # directory prefix. The directory is tracked for SIGINT cleanup.
    output_root = vision_config.new_eval_run_dir(
        root, seed=seed,
        pilot=args.pilot or _is_pilot_capture_root(root))
    artifacts.track_new_dir(output_root)
    print("Writing evaluation outputs to %s" % output_root)

    args.save_overlays = not args.no_overlays
    args.overlays_dir = (
        os.path.abspath(os.path.expanduser(args.overlays_dir))
        if args.overlays_dir
        else os.path.join(output_root, "vision_eval_overlays"))
    args.artifact_tracker = artifacts
    if args.save_overlays:
        artifacts.track_dir(args.overlays_dir)

    print("Processing %d shot(s) in randomized scene/shot order (seed %d)"
          % (len(shots), seed))

    manifests = []
    failed_runs = []
    unloads = {}
    for run in runs:
        pipeline = run["pipeline"]
        run_config = run["config"]
        run_key = run["key"]
        outputs = _pipeline_outputs(args, output_root, run_key, multiple_runs)
        artifacts.track(*outputs)
        configured = False
        run_error = None
        try:
            _configure_pipeline(pipeline, run_config)
            configured = True
            manifest = _evaluate_pipeline(
                shots, root, run_config, args, pipeline, outputs, run_key)
        except BaseException as error:
            run_error = error
            raise
        finally:
            # Tear this configuration's host models down before the next run
            # loads its own, even if evaluation of this one failed. Do not
            # attempt an unload when configuration never reached the service,
            # and do not let an unload error hide the original failure (or a
            # SIGINT that main() still needs to clean up for).
            if configured:
                try:
                    unloads[run_key] = _unload_pipeline(pipeline, run_config)
                except Exception as error:
                    print("Failed to unload host model(s) for %s: %s"
                          % (run_key, error), file=sys.stderr)
                    if run_error is None:
                        raise
                else:
                    print("Unloaded host model(s) for %s" % run_key)
        if manifest is None:
            failed_runs.append(run_key)
            continue
        manifests.append(manifest)

    # A pipeline is only reported as failed when none of its configurations
    # produced rows; individual configuration failures stay in `failed_runs`.
    succeeded = {manifest["pipeline"] for manifest in manifests}
    failed_pipelines = [
        pipeline for pipeline in dict.fromkeys(
            run["pipeline"] for run in runs) if pipeline not in succeeded]

    if not manifests:
        return 1

    resource_scoring = _apply_resource_scoring(manifests, args)

    if multiple_runs:
        all_rows = []
        fields = None
        for manifest in manifests:
            rows, row_fields = llm_trials.read_csv(manifest["trial_csv"])
            fields = fields or row_fields
            all_rows.extend(rows)
        combined_csv = _all_trials_output(args, output_root)
        all_summary = _all_summary_output(args, output_root)
        artifacts.track(combined_csv, all_summary)
        llm_trials.write_csv(
            combined_csv, all_rows, fields or llm_trials.VISION_FIELDS)
        combined = {
            "kind": "vision_eval_all",
            "created_at": datetime.now().isoformat(timespec="seconds"),
            "captures_dir": root,
            "output_dir": output_root,
            "captures": len(shots),
            "shots": len(shots),
            "shot_order": manifests[0]["shot_order"],
            "scenes": manifests[0]["scenes"],
            "scene_order": manifests[0]["scene_order"],
            "shuffle_seed": seed,
            "pipelines": list(dict.fromkeys(
                manifest["pipeline"] for manifest in manifests)),
            "run_keys": [run["key"] for run in runs],
            "failed_pipelines": failed_pipelines,
            "failed_runs": failed_runs,
            "unloads": unloads,
            "resource_scoring": resource_scoring,
            "trial_csv": combined_csv,
            "rows": len(all_rows),
            "overlays_dir": (args.overlays_dir if args.save_overlays else None),
            "overlay_count": sum(
                manifest.get("overlay_count", 0) for manifest in manifests),
            "runs": {
                manifest["run_key"]: {
                    "pipeline": manifest["pipeline"],
                    "detector_backend": manifest["detector_backend"],
                    "depth_backend": manifest["depth_backend"],
                    "trial_csv": manifest["trial_csv"],
                    "results_json": manifest["results_json"],
                    "summary_json": manifest["summary_json"],
                    "rows": manifest["rows"],
                    "objects": manifest["objects"],
                    "models": manifest["models"],
                    "overlay_count": manifest.get("overlay_count", 0),
                    "resource_metrics": manifest.get("resource_metrics"),
                    "resource_scoring": manifest.get("resource_scoring"),
                }
                for manifest in manifests
            },
        }
        os.makedirs(os.path.dirname(os.path.abspath(all_summary)), exist_ok=True)
        with open(all_summary, "w") as handle:
            json.dump(combined, handle, indent=2)
        print("All-run CSV and manifest written to %s and %s"
              % (combined_csv, all_summary))

    # The run has finished writing everything; Ctrl+C during summary printing
    # should not remove completed artifacts.
    artifacts.commit()
    if args.json:
        if multiple_runs:
            print(json.dumps({
                manifest["run_key"]: manifest["summary"]
                for manifest in manifests
            }, indent=2))
        else:
            llm_trials.print_summaries(manifests[0]["summary"], as_json=True)
    else:
        for manifest in manifests:
            if multiple_runs:
                print("\n=== run: %s ===" % manifest["run_key"])
            llm_trials.print_summaries(manifest["summary"])
    return 1 if failed_runs else 0


def main(argv=None):
    """Replay every saved shot through one or all vision pipelines."""
    args = _build_parser().parse_args(argv)
    artifacts = _ArtifactTracker()
    previous_handler = None
    try:
        previous_handler = signal.signal(signal.SIGINT, _sigint_handler)
    except (OSError, ValueError):  # not running in the main thread
        pass
    try:
        try:
            return _run(args, artifacts)
        except (KeyboardInterrupt, _SigintInterrupted):
            removed, restored = artifacts.cleanup()
            print("SIGINT received; removed %d new artifact file(s), "
                  "restored %d existing file(s)"
                  % (removed, restored), file=sys.stderr)
            return 130
    finally:
        if previous_handler is not None:
            try:
                signal.signal(signal.SIGINT, previous_handler)
            except (OSError, ValueError):
                pass


if __name__ == "__main__":
    sys.exit(main())
