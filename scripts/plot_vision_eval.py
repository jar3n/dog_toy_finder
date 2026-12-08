#!/usr/bin/env python3
"""Process every generated vision_eval result in one place.

One script produces the full results package: comparison plots, metric tables,
paired significance tests, equal-weight pairwise rankings, the weighted
significant-only ranking, and the standalone manual-accuracy chart. It reads the
trial CSVs and label CSVs written by the evaluator and reviewer and never
contacts a host vision service.

Dependencies: see ``scripts/requirements-vision-plots.txt``.

Modes::

    python3 scripts/plot_vision_eval.py                     # all (default)
    python3 scripts/plot_vision_eval.py --mode eval         # plots + ranking
    python3 scripts/plot_vision_eval.py --mode rank         # ranking only
    python3 scripts/plot_vision_eval.py --mode accuracy     # accuracy chart only
    python3 scripts/plot_vision_eval.py --list-metrics      # metric catalogue

``vision_eval`` creates a fresh
``data/vision/vision_eval_<timestamp>_seed_<seed>`` directory for every
invocation. This script uses the newest matching directory, or an explicit
``--eval-dir``, and writes its plots inside that same directory. ``all`` also
refreshes ``data/vision/ranking.csv`` and ``data/vision/accuracy.png``.

The weighted ranking needs pandas and scipy; when either is missing the plots
still succeed and a status file records why the ranking was skipped. Pass
``--no-weighted-ranking`` to skip it, or ``--weights`` to choose a different
weights file.
"""

from __future__ import annotations

import argparse
import csv
import glob
import importlib.util
import itertools
import json
import math
import os
import re
import secrets
import shutil
import sys
from datetime import datetime
from pathlib import Path
from statistics import NormalDist

import numpy as np

import matplotlib
matplotlib.use("Agg")
import matplotlib.patheffects as pe
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.patches import Patch
from matplotlib.ticker import MaxNLocator

DETECTORS = ("yolo_world", "yoloe_26", "grounding_dino")
DEPTHS = ("lite_any_stereo", "fast_foundation_stereo", "rt_igevpp")

RESOURCE_COLUMNS = {
    "detector_cpu": ("detector_cpu_percent_avg", "detector_cpu_percent_peak"),
    "detector_ram": ("detector_ram_rss_mb_avg", "detector_ram_rss_mb_peak"),
    "detector_gpu_memory": (
        "detector_gpu_memory_mb_avg", "detector_gpu_memory_mb_peak"),
    "detector_gpu_utilization": (
        "detector_gpu_utilization_percent_avg",
        "detector_gpu_utilization_percent_peak"),
    "depth_cpu": ("depth_cpu_percent_avg", "depth_cpu_percent_peak"),
    "depth_ram": ("depth_ram_rss_mb_avg", "depth_ram_rss_mb_peak"),
    "depth_gpu_memory": (
        "depth_gpu_memory_mb_avg", "depth_gpu_memory_mb_peak"),
    "depth_gpu_utilization": (
        "depth_gpu_utilization_percent_avg",
        "depth_gpu_utilization_percent_peak"),
}
RESOURCE_CSV_FIELDS = tuple(
    field for pair in RESOURCE_COLUMNS.values() for field in pair)

DETECTOR_LABELS = {
    "yolo_world": "YOLO-World",
    "yoloe_26": "YOLOE-26",
    "grounding_dino": "Grounding DINO",
}
DEPTH_LABELS = {
    "lite_any_stereo": "LiteAnyStereo",
    "fast_foundation_stereo": "FastFoundation",
    "rt_igevpp": "RT-IGEVPP",
}
DETECTOR_COLORS = {
    "yolo_world": "#1f77b4",
    "yoloe_26": "#ff7f0e",
    "grounding_dino": "#9467bd",
}
PIPELINE_ORDER = ("triangulation", "stereo-net")
RESOURCE_PROCESS_COLORS = {"detector": "#4c72b0", "depth": "#dd8452"}
RESOURCE_DEVICE_COLOR = "#8172b3"

plt.rcParams.update({
    "figure.facecolor": "white",
    "axes.facecolor": "white",
    "axes.grid": True,
    "axes.axisbelow": True,
    "axes.edgecolor": "#cccccc",
    "axes.labelcolor": "#444444",
    "axes.titlesize": 13,
    "axes.titleweight": "bold",
    "grid.alpha": 0.30,
    "grid.color": "#cccccc",
    "text.color": "#222222",
    "xtick.color": "#555555",
    "ytick.color": "#333333",
    "font.size": 10,
})


def as_float(value):
    if value is None:
        return None
    text = str(value).strip()
    if not text:
        return None
    try:
        number = float(text)
    except ValueError:
        return None
    return number if math.isfinite(number) else None


def as_rate(value):
    if value is None:
        return None
    text = str(value).strip().lower()
    if not text:
        return None
    if text in ("true", "1", "yes", "y"):
        return 1.0
    if text in ("false", "0", "no", "n"):
        return 0.0
    return as_float(text)


def stats(values):
    finite = [float(value) for value in values
              if value is not None and math.isfinite(float(value))]
    if not finite:
        return {"n": 0, "mean": None, "ci95": 0.0, "rmse": None,
                "rmse_var": None, "rmse_ci95": 0.0,
                "min": None, "max": None}
    count = len(finite)
    mean = sum(finite) / count
    squared = [value * value for value in finite]
    rmse = math.sqrt(sum(squared) / count)
    if count > 1:
        variance = sum((value - mean) ** 2 for value in finite) / (
            count - 1)
        sem = math.sqrt(variance / count)
        ci95 = 1.96 * sem
        # Delta-method variance of RMSE from the variance of the squared
        # errors: Var(sqrt(mean(squared))) ~= Var(mean(squared)) / (4 * rmse^2).
        squared_mean = sum(squared) / count
        squared_variance = sum(
            (value - squared_mean) ** 2 for value in squared) / (count - 1)
        rmse_var = (squared_variance / count / (4.0 * rmse * rmse)
                    if rmse > 0 else 0.0)
        rmse_ci95 = 1.96 * math.sqrt(rmse_var)
    else:
        ci95 = 0.0
        rmse_var = 0.0
        rmse_ci95 = 0.0
    return {
        "n": count,
        "mean": mean,
        "ci95": ci95,
        "rmse": rmse,
        "rmse_var": rmse_var,
        "rmse_ci95": rmse_ci95,
        "min": min(finite),
        "max": max(finite),
    }


def _betacf(a, b, x):
    """Continued fraction for the regularized incomplete beta function."""
    max_iterations = 200
    epsilon = 3.0e-14
    tiny = 1.0e-300
    qab = a + b
    qap = a + 1.0
    qam = a - 1.0
    c = 1.0
    d = 1.0 - qab * x / qap
    if abs(d) < tiny:
        d = tiny
    d = 1.0 / d
    h = d
    for m in range(1, max_iterations + 1):
        m2 = 2 * m
        aa = m * (b - m) * x / ((qam + m2) * (a + m2))
        d = 1.0 + aa * d
        if abs(d) < tiny:
            d = tiny
        c = 1.0 + aa / c
        if abs(c) < tiny:
            c = tiny
        d = 1.0 / d
        h *= d * c
        aa = -(a + m) * (qab + m) * x / ((a + m2) * (qap + m2))
        d = 1.0 + aa * d
        if abs(d) < tiny:
            d = tiny
        c = 1.0 + aa / c
        if abs(c) < tiny:
            c = tiny
        d = 1.0 / d
        delta = d * c
        h *= delta
        if abs(delta - 1.0) < epsilon:
            break
    return h


def _regularized_beta(a, b, x):
    """Regularized incomplete beta function I_x(a, b)."""
    if x <= 0.0:
        return 0.0
    if x >= 1.0:
        return 1.0
    front = math.exp(
        math.lgamma(a + b) - math.lgamma(a) - math.lgamma(b)
        + a * math.log(x) + b * math.log(1.0 - x))
    if x < (a + 1.0) / (a + b + 2.0):
        return front * _betacf(a, b, x) / a
    return 1.0 - front * _betacf(b, a, 1.0 - x) / b


def _t_two_sided_p(statistic, degrees):
    """Two-sided p-value for a Student t statistic."""
    if degrees <= 0 or statistic is None or not math.isfinite(statistic):
        return 1.0
    return _regularized_beta(
        degrees / 2.0, 0.5, degrees / (degrees + statistic * statistic))


def paired_t_test(values_a, values_b):
    """Return (t statistic, two-sided p) for paired numeric samples."""
    differences = [a - b for a, b in zip(values_a, values_b)]
    count = len(differences)
    if count < 2:
        return None, 1.0
    mean = sum(differences) / count
    variance = sum((value - mean) ** 2 for value in differences) / (
        count - 1)
    if variance <= 0.0:
        return (None, 1.0) if abs(mean) < 1e-15 else (None, 0.0)
    statistic = mean / math.sqrt(variance / count)
    return statistic, _t_two_sided_p(statistic, count - 1)


def mcnemar_exact_p(only_a, only_b):
    """Exact two-sided McNemar p-value from discordant pair counts."""
    discordant = only_a + only_b
    if discordant == 0:
        return 1.0
    tail = sum(math.comb(discordant, index)
               for index in range(min(only_a, only_b) + 1)) / (
        2.0 ** discordant)
    return min(1.0, 2.0 * tail)


def holm_adjust(p_values):
    """Holm-Bonferroni adjusted p-values, preserving input order."""
    count = len(p_values)
    adjusted = [1.0] * count
    running = 0.0
    for rank, index in enumerate(
            sorted(range(count), key=lambda idx: p_values[idx])):
        value = min(1.0, p_values[index] * (count - rank))
        running = max(running, value)
        adjusted[index] = running
    return adjusted



def read_trials(path):
    with open(path, newline="") as handle:
        return list(csv.DictReader(handle))


def shot_from_ask_id(ask_id):
    """Return the ``shot_NN`` part of a shot or additional-object ask id."""
    value = re.sub(r"__additional_\d+$", "", str(ask_id or "").strip())
    match = re.search(r"_shot_(\d+)$", value)
    return "shot_%s" % match.group(1) if match else None


def read_label_map(path):
    """Read one model's manual overlay-review CSV as {(scenario, shot): 0/1}.

    ``review_vision_overlays.py`` labels a triangulation left/right pair once by
    default. If a file also contains stray per-image rows from an older run,
    only the pair rows are used so each shot counts once, matching the
    stereo-net rows and the evaluation trials.
    """
    if not path or not os.path.isfile(path):
        return {}
    with open(path, newline="") as handle:
        rows = list(csv.DictReader(handle))
    if not rows:
        return {}
    if any(row.get("image") == "pair" for row in rows):
        rows = [row for row in rows if row.get("image") == "pair"]
    labels = {}
    for row in rows:
        correct = str(row.get("correct") or "").strip().lower()
        if correct in ("yes", "no"):
            labels[(row.get("scenario"), row.get("shot"))] = (
                1.0 if correct == "yes" else 0.0)
    return labels


def _legacy_cpu_divisor(summary):
    """Scale old psutil CPU values into 0–100% of total logical CPU capacity."""
    processes = (summary.get("resource_metrics") or {}).get("processes") or {}
    if any((process.get("cpu") or {}).get("logical_cpus")
           for process in processes.values()):
        return 1.0
    return float(os.cpu_count() or 1)


def _system_ram_total_mb():
    """Return total physical memory in MB, or None if it is unavailable."""
    sysconf = getattr(os, "sysconf", None)
    if sysconf is None:
        return None
    try:
        pages = sysconf("SC_PHYS_PAGES")
        page_size = sysconf("SC_PAGE_SIZE")
    except (OSError, ValueError, AttributeError):
        return None
    if not pages or not page_size:
        return None
    return pages * page_size / (1024.0 * 1024.0)


def _summary_ram_percent(summary, process_name):
    """Read a service's RAM percentage from a run summary manifest."""
    processes = (summary.get("resource_metrics") or {}).get("processes") or {}
    ram = (processes.get(process_name) or {}).get("ram") or {}
    value = as_float(ram.get("percent_avg"))
    if value is None:
        rss_mb = as_float(ram.get("rss_mb_avg"))
        total_mb = _system_ram_total_mb()
        if rss_mb is not None and total_mb:
            value = 100.0 * rss_mb / total_mb
    return stats([value] if value is not None else [])


def _resource_axis_max(values):
    """Choose a readable percentage axis ceiling, capped at 100%."""
    upper = max([float(value) for value in values if value is not None]
                + [0.0])
    if upper <= 0:
        return 1.0
    padded = upper * 1.25
    if padded <= 1.0:
        step = 0.2
    elif padded <= 10.0:
        step = 1.0
    elif padded <= 25.0:
        step = 5.0
    else:
        step = 10.0
    return min(100.0, math.ceil(padded / step) * step)


def _score_columns(rows):
    """Build per-row scoring columns, using manual accuracy when available.

    Automated rows are used only when a row has no manual overlay label, so the
    overall score and every plot that ranks by score prefer the manual check.
    """
    columns = {
        "automated_overall_score": [
            as_float(row.get("overall_score"))
            if str(row.get("overall_score") or "").strip()
            else as_float(row.get("score"))
            for row in rows],
        "detection_score": [as_float(row.get("score")) for row in rows],
        "resource_efficiency": [
            as_float(row.get("resource_efficiency")) for row in rows],
        "latency": [as_float(row.get("latency_s")) for row in rows],
        "visible": [as_rate(row.get("visible_correct")) for row in rows],
        "distance_ok": [
            as_rate(row.get("distance_within_tolerance")) for row in rows],
        "distance_error": [
            as_float(row.get("distance_error_m")) for row in rows],
        "bearing_ok": [
            as_rate(row.get("bearing_within_tolerance")) for row in rows],
        "bearing_error": [
            as_float(row.get("bearing_error_deg")) for row in rows],
        "obstacle": [as_rate(row.get("obstacle_correct")) for row in rows],
        "manual_accuracy": [
            as_rate(row.get("manual_correct")) for row in rows],
    }
    manual = columns["manual_accuracy"]
    resource = columns["resource_efficiency"]
    automated = columns["automated_overall_score"]
    columns["score"] = []
    for manual_score, efficiency, fallback in zip(manual, resource, automated):
        if manual_score is not None and efficiency is not None:
            columns["score"].append(
                0.65 * manual_score + 0.35 * efficiency)
        elif manual_score is not None:
            columns["score"].append(manual_score)
        else:
            columns["score"].append(fallback)
    return columns


def read_config(captures_dir, run_key, rows=None, labels=None):
    summary_path = os.path.join(
        captures_dir, "vision_eval_%s_summary.json" % run_key)
    trials_path = os.path.join(
        captures_dir, "vision_eval_%s_trials.csv" % run_key)
    with open(summary_path) as handle:
        summary = json.load(handle)
    if rows is None:
        rows = read_trials(trials_path)

    if labels:
        for row in rows:
            key = (scene_from_ask_id(row.get("ask_id")),
                   shot_from_ask_id(row.get("ask_id")))
            row["manual_correct"] = labels.get(key)

    pipeline = summary.get("pipeline") or (
        "triangulation" if run_key.startswith("triangulation") else "stereo-net")
    detector = summary.get("detector_backend") or next(
        (name for name in DETECTORS if name in run_key), "unknown")
    depth = summary.get("depth_backend") or next(
        (name for name in DEPTHS if name in run_key), None)
    summary_rows = summary.get("summary") or []
    model = summary.get("models") or []
    model_name = model[0] if isinstance(model, list) and model else (
        summary_rows[0].get("model", "") if summary_rows else "")

    columns = _score_columns(rows)
    cpu_divisor = _legacy_cpu_divisor(summary)
    for field in RESOURCE_CSV_FIELDS:
        values = [as_float(row.get(field)) for row in rows]
        if "cpu_percent" in field and cpu_divisor != 1.0:
            values = [None if value is None else value / cpu_divisor
                      for value in values]
        columns[field] = values
    out = {
        "run_key": run_key,
        "pipeline": pipeline,
        "detector": detector,
        "depth": depth,
        "model": model_name,
        "rows": len(rows),
        "errors": sum(1 for row in rows if str(row.get("error") or "").strip()),
        "trials_csv": trials_path,
        "summary_json": summary_path,
    }
    for name, values in columns.items():
        out[name] = stats(values)
    out["manual_labelled"] = out["manual_accuracy"]["n"]
    out["detector_ram_percent"] = _summary_ram_percent(summary, "detector")
    out["depth_ram_percent"] = _summary_ram_percent(summary, "depth")
    for source, target in (("distance_error", "distance_rmse"),
                           ("bearing_error", "bearing_rmse")):
        out[target] = {
            "n": out[source]["n"],
            "mean": out[source]["rmse"],
            "ci95": out[source]["rmse_ci95"],
            "rmse": out[source]["rmse"],
            "variance": out[source]["rmse_var"],
            "min": None,
            "max": None,
        }
    if pipeline == "triangulation":
        out["short"] = "T · %s" % DETECTOR_LABELS.get(detector, detector)
        out["detail"] = "triangulation / %s" % detector
    else:
        out["short"] = "S · %s + %s" % (
            DETECTOR_LABELS.get(detector, detector),
            DEPTH_LABELS.get(depth, depth or "?"))
        out["detail"] = "stereo-net / %s / %s" % (detector, depth)
    return out


METRIC_FIELDS = (
    "rows", "shots", "errors",
    "score_mean", "score_ci95",
    "detection_performance_mean", "detection_performance_ci95",
    "resource_efficiency_mean", "resource_efficiency_ci95",
    "visible_mean", "visible_ci95",
    "distance_ok_mean", "distance_mae_m", "distance_mae_ci95",
    "distance_rmse_m", "distance_rmse_ci95", "distance_rmse_variance",
    "distance_n",
    "bearing_ok_mean", "bearing_mae_deg", "bearing_mae_ci95",
    "bearing_rmse_deg", "bearing_rmse_ci95", "bearing_rmse_variance",
    "bearing_n",
    "latency_s", "latency_ci95", "obstacle_mean",
    "manual_accuracy_mean", "manual_accuracy_ci95", "manual_n",
    "automated_overall_score_mean", "automated_overall_score_ci95",
)

PAIRWISE_METRICS = (
    {"key": "manual_accuracy", "label": "Manual localisation accuracy",
     "field": "manual_correct", "test": "mcnemar", "higher_better": True,
     "unit": "share", "percent": True},
    {"key": "detection_score", "label": "Automated detection score",
     "field": "score", "test": "paired_t", "higher_better": True,
     "unit": "score", "percent": False},
    {"key": "distance_error", "label": "Distance absolute error",
     "field": "distance_error_m", "test": "paired_t", "higher_better": False,
     "unit": "m", "percent": False},
    {"key": "bearing_error", "label": "Bearing absolute error",
     "field": "bearing_error_deg", "test": "paired_t",
     "higher_better": False, "unit": "deg", "percent": False},
    {"key": "latency", "label": "Latency", "field": "latency_s",
     "test": "paired_t", "higher_better": False, "unit": "s",
     "percent": False},
)


def scene_from_ask_id(ask_id):
    """Return the scene id behind a shot or additional-object ask id."""
    value = re.sub(r"__additional_\d+$", "", str(ask_id or "").strip())
    return re.sub(r"_shot_\d+$", "", value) or "unknown"


def object_instance_from_ask_id(ask_id):
    match = re.search(r"__additional_(\d+)$", str(ask_id or ""))
    return "additional_%02d" % int(match.group(1)) if match else "primary"


def annotate_rows(rows, config):
    """Attach scene/object/config keys used by the drill-down tables."""
    for row in rows:
        row["scene"] = scene_from_ask_id(row.get("ask_id"))
        row["object"] = (row.get("target") or "unknown").strip()
        row["object_instance"] = object_instance_from_ask_id(
            row.get("ask_id"))
        for key in ("run_key", "pipeline", "detector", "depth", "model"):
            row[key] = config.get(key, "")
        row["config"] = config.get("short", "")
    return rows


def metrics_for_rows(rows):
    """Compute the comparison metrics for an arbitrary slice of trial rows."""
    columns = _score_columns(rows)
    result = {
        "rows": len(rows),
        "shots": len({row.get("ask_id") for row in rows}),
        "errors": sum(1 for row in rows
                      if str(row.get("error") or "").strip()),
    }
    computed = {name: stats(values) for name, values in columns.items()}
    for name, stat in computed.items():
        result["%s_mean" % name] = stat["mean"]
        result["%s_ci95" % name] = stat["ci95"]
    result["detection_performance_mean"] = result.pop("detection_score_mean")
    result["detection_performance_ci95"] = result.pop("detection_score_ci95")
    result["distance_mae_m"] = computed["distance_error"]["mean"]
    result["distance_mae_ci95"] = computed["distance_error"]["ci95"]
    result["distance_rmse_m"] = computed["distance_error"]["rmse"]
    result["distance_rmse_ci95"] = computed["distance_error"]["rmse_ci95"]
    result["distance_rmse_variance"] = computed["distance_error"]["rmse_var"]
    result["distance_n"] = computed["distance_error"]["n"]
    result["bearing_mae_deg"] = computed["bearing_error"]["mean"]
    result["bearing_mae_ci95"] = computed["bearing_error"]["ci95"]
    result["bearing_rmse_deg"] = computed["bearing_error"]["rmse"]
    result["bearing_rmse_ci95"] = computed["bearing_error"]["rmse_ci95"]
    result["bearing_rmse_variance"] = computed["bearing_error"]["rmse_var"]
    result["bearing_n"] = computed["bearing_error"]["n"]
    result["latency_s"] = computed["latency"]["mean"]
    result["manual_n"] = computed["manual_accuracy"]["n"]
    return result


def group_records(rows, group_fields, context_fields=()):
    """Aggregate trial rows by ``group_fields`` into statistic records."""
    groups = {}
    for row in rows:
        key = tuple(str(row.get(field) or "") for field in group_fields)
        groups.setdefault(key, []).append(row)
    records = []
    for key, group in groups.items():
        record = dict(zip(group_fields, key))
        for field in context_fields:
            if field not in record:
                record[field] = group[0].get(field, "")
        record.update(metrics_for_rows(group))
        records.append(record)
    return records


def write_records_csv(path, records, leading_fields):
    fields = list(leading_fields) + [
        name for name in METRIC_FIELDS
        if any(name in record for record in records)]
    with open(path, "w", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=fields, extrasaction="ignore")
        writer.writeheader()
        for record in records:
            row = {}
            for field in fields:
                value = record.get(field)
                row[field] = ("%.6f" % value) if isinstance(value, float) else value
            writer.writerow(row)


def write_records_json(path, records):
    with open(path, "w") as handle:
        json.dump(records, handle, indent=2)


def _pair_value_map(rows, field):
    values = {}
    for row in rows:
        value = (as_rate(row.get(field)) if field == "manual_correct"
                 else as_float(row.get(field)))
        if value is not None:
            values[(row.get("run_id"), row.get("ask_id"))] = value
    return values


def _cohens_dz(differences):
    count = len(differences)
    if count < 2:
        return None
    mean = sum(differences) / count
    variance = sum((value - mean) ** 2 for value in differences) / (
        count - 1)
    if variance <= 0.0:
        return None
    return mean / math.sqrt(variance)


def build_pairwise_tests(run_rows, configs):
    """Compare every configuration pair on the same shots.

    Binary manual labels use an exact McNemar test. Continuous metrics use a
    paired t-test on the per-shot differences. Holm adjustment is applied
    within each metric across every configuration pair.
    """
    config_by_key = {config["run_key"]: config for config in configs}
    run_keys = [config["run_key"] for config in configs]
    value_maps = {
        metric["key"]: {
            run_key: _pair_value_map(run_rows.get(run_key, []),
                                     metric["field"])
            for run_key in run_keys}
        for metric in PAIRWISE_METRICS
    }
    records = []
    for metric in PAIRWISE_METRICS:
        metric_records = []
        for key_a, key_b in itertools.combinations(run_keys, 2):
            map_a = value_maps[metric["key"]][key_a]
            map_b = value_maps[metric["key"]][key_b]
            pair_keys = sorted(set(map_a) & set(map_b))
            if len(pair_keys) < 2:
                continue
            values_a = [map_a[key] for key in pair_keys]
            values_b = [map_b[key] for key in pair_keys]
            mean_a = sum(values_a) / len(values_a)
            mean_b = sum(values_b) / len(values_b)
            difference = mean_a - mean_b
            if abs(difference) < 1e-12:
                better = "tie"
            elif (difference > 0.0) == metric["higher_better"]:
                better = "model_a"
            else:
                better = "model_b"

            record = {
                "metric": metric["key"],
                "metric_label": metric["label"],
                "model_a": key_a,
                "model_a_short": config_by_key[key_a]["short"],
                "model_b": key_b,
                "model_b_short": config_by_key[key_b]["short"],
                "n_pairs": len(pair_keys),
                "mean_a": mean_a,
                "mean_b": mean_b,
                "difference": difference,
                "better": better,
                "unit": metric["unit"],
                "higher_is_better": metric["higher_better"],
                "significant": False,
            }
            if metric["test"] == "mcnemar":
                only_a = sum(1 for value_a, value_b in zip(values_a, values_b)
                             if value_a == 1.0 and value_b == 0.0)
                only_b = sum(1 for value_a, value_b in zip(values_a, values_b)
                             if value_a == 0.0 and value_b == 1.0)
                record.update({
                    "test": "McNemar exact",
                    "statistic": float(only_a - only_b),
                    "p_value": mcnemar_exact_p(only_a, only_b),
                    "discordant_a_only": only_a,
                    "discordant_b_only": only_b,
                    "effect_size": None,
                })
            else:
                statistic, p_value = paired_t_test(values_a, values_b)
                record.update({
                    "test": "Paired t-test",
                    "statistic": statistic,
                    "p_value": p_value,
                    "discordant_a_only": None,
                    "discordant_b_only": None,
                    "effect_size": _cohens_dz(
                        [value_a - value_b
                         for value_a, value_b in zip(values_a, values_b)]),
                })
            metric_records.append(record)

        adjusted = holm_adjust(
            [record["p_value"] for record in metric_records])
        for record, p_adjusted in zip(metric_records, adjusted):
            record["p_holm"] = p_adjusted
            record["significant"] = p_adjusted < 0.05
        records.extend(metric_records)
    return records


def _pair_value_text(value, metric, signed=False):
    if value is None:
        return "n/a"
    if metric["percent"]:
        return ("%+.1f pp" % (100.0 * value) if signed
                else "%.1f%%" % (100.0 * value))
    digits = 3 if metric["unit"] in ("score", "m", "s") else 2
    prefix = "%+.*f" if signed else "%.*f"
    text = prefix % (digits, value)
    return text if metric["unit"] == "score" else "%s %s" % (text, metric["unit"])


def _pairwise_significance_stars(p_value):
    if p_value is None:
        return "n/a"
    if p_value < 0.001:
        return "***"
    if p_value < 0.01:
        return "**"
    if p_value < 0.05:
        return "*"
    return "ns"


def pairwise_report_lines(pairwise):
    """Build the markdown summary for the pairwise significance section."""
    if not pairwise:
        return []
    lines = [
        "",
        "## Pairwise significance",
        "",
        "Every configuration is compared against every other configuration on "
        "the same paired shots. Manual localisation accuracy uses an exact "
        "McNemar test on the paired yes/no overlay labels. Continuous metrics "
        "use a paired t-test over the same shots. P-values are Holm-adjusted "
        "within each metric across all configuration pairs; `significant` means "
        "adjusted p < 0.05.",
        "",
        "| Metric | Pairs tested | Significant after Holm | Strongest significant pair |",
        "| --- | ---: | ---: | --- |",
    ]
    metric_by_key = {metric["key"]: metric for metric in PAIRWISE_METRICS}
    for metric in PAIRWISE_METRICS:
        records = [record for record in pairwise
                   if record["metric"] == metric["key"]]
        if not records:
            continue
        significant = [record for record in records if record["significant"]]
        strongest = min(significant, key=lambda rec: rec["p_holm"]) if (
            significant) else None
        if strongest:
            if strongest["better"] == "model_a":
                better_short = strongest["model_a_short"]
            elif strongest["better"] == "model_b":
                better_short = strongest["model_b_short"]
            else:
                better_short = "tie"
            pair_text = "%s vs %s; %s better (%s, Holm p=%.3g)" % (
                strongest["model_a_short"], strongest["model_b_short"],
                better_short,
                _pair_value_text(strongest["difference"], metric,
                                 signed=True),
                strongest["p_holm"])
        else:
            pair_text = "none"
        lines.append("| %s | %d | %d | %s |" % (
            metric["label"], len(records), len(significant), pair_text))

    lines.extend([
        "",
        "The strongest significant pairs are listed below; the complete "
        "pairwise table is in `pairwise_significance.csv` and "
        "`pairwise_significance.json`.",
        "",
        "- [Pairwise effect panels](pairwise_effects.png)",
        "- [Pairwise significance summary](pairwise_significance_summary.png)",
    ])
    for metric in PAIRWISE_METRICS:
        if any(record["metric"] == metric["key"] for record in pairwise):
            lines.append("- [%s significance heatmap]"
                         "(significance_%s.png)" % (
                             metric["label"], metric["key"]))
    lines.extend([
        "",
        "| Metric | Comparison | Better model | Difference | Holm p |",
        "| --- | --- | --- | ---: | ---: |",
    ])
    for metric in PAIRWISE_METRICS:
        records = [record for record in pairwise
                   if record["metric"] == metric["key"]
                   and record["significant"]]
        for record in sorted(records, key=lambda rec: rec["p_holm"])[:5]:
            if record["better"] == "model_a":
                better = record["model_a_short"]
            elif record["better"] == "model_b":
                better = record["model_b_short"]
            else:
                better = "tie"
            lines.append("| %s | %s vs %s | %s | %s | %.3g |" % (
                metric["label"], record["model_a_short"],
                record["model_b_short"], better,
                _pair_value_text(record["difference"], metric, signed=True),
                record["p_holm"]))
    return lines


def pairwise_ranking_report_lines(ranking):
    """Build the markdown leaderboard from pairwise wins."""
    if not ranking:
        return []
    lines = [
        "",
        "## Pairwise ranking",
        "",
        "Each configuration pair contributes one win to the configuration with "
        "the better mean on that metric, one loss to the other, and half a win "
        "to each side when the means tie. The overall win rate averages the "
        "metrics that have pairwise comparisons equally (all five when manual "
        "labels are present). The significant-only ranking treats "
        "non-significant pairs as ties, so it reflects only the ordering "
        "supported by the Holm-adjusted tests. The all-outcome and "
        "significant-only charts are separate.",
        "",
        "- [Overall pairwise ranking](pairwise_ranking.png)",
        "- [Significant-only overall pairwise ranking]"
        "(pairwise_significant_ranking.png)",
        "- [Per-metric pairwise rankings](pairwise_ranking_by_metric.png)",
        "- [Significant-only per-metric pairwise rankings]"
        "(pairwise_significant_ranking_by_metric.png)",
        "- Full data: `pairwise_ranking.csv` and `pairwise_ranking.json`",
        "",
        "| Rank | Configuration | Win rate | Significant-only | W-L-T | Manual | Detection | Distance | Bearing | Latency |",
        "| ---: | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |",
    ]
    for record in sorted(ranking, key=lambda item: (
            item["rank"], -item["win_rate"], item["short"])):
        metric_cells = []
        for metric in PAIRWISE_METRICS:
            metric_rank = record.get("%s_rank" % metric["key"])
            metric_cells.append("#%d" % metric_rank
                                if metric_rank is not None else "n/a")
        lines.append("| #%d | %s | %.1f%% | %.1f%% | %d-%d-%d | %s |" % (
            record["rank"], record["short"], 100.0 * record["win_rate"],
            100.0 * record["significant_win_rate"], record["wins"],
            record["losses"], record["ties"], " | ".join(metric_cells)))
    return lines


def _weighted_metric_label(key):
    base, _, subset = key.partition("@")
    text = base.replace("_", " ").replace("rmse", "RMSE").replace("mae", "MAE")
    if subset:
        text += " (%s)" % subset.replace("_", " ")
    return text


def weighted_ranking_report_lines(payload):
    """Build the weighted-ranking section from the native ranking payload."""
    records = (payload or {}).get("ranking") or []
    if not records:
        return []
    metrics = (payload.get("metrics") or
               sorted(records[0].get("rates") or {}))
    weights = payload.get("weights") or {}
    metric_weights = weights.get("metrics") or {}
    total_weight = sum(value for value in metric_weights.values()
                       if value > 0)
    weight_text = ", ".join(
        "%s %g" % (_weighted_metric_label(name), value)
        for name, value in sorted(metric_weights.items(),
                                  key=lambda item: -item[1]) if value > 0)
    lines = [
        "",
        "## Weighted significant-only pairwise ranking",
        "",
        "`scripts/plot_vision_eval.py` compares every configuration pair on "
        "the shots they share, Holm-corrects the tests within each metric, and "
        "weights the per-metric significant-only win rates with `weights.json` "
        "(or the built-in defaults). A significant winner gets one win, the "
        "loser one loss, and a non-significant pair is half a win for each "
        "side, so the score reflects only the ordering supported by the "
        "Holm-adjusted tests. Resource efficiency is compared deterministically "
        "because it has no per-shot variance.",
        "",
        "Weights: %s%s." % (
            weight_text or "built-in defaults",
            " (total %g)" % total_weight if total_weight else ""),
        "",
        "- [Weighted significant-only ranking chart](weighted_ranking.png)",
        "- Full data: `weighted_ranking.csv`, `weighted_ranking.json`, and "
        "`weighted_ranking_report.txt`",
        "",
        "| Rank | Configuration | Weighted score | %s |" % " | ".join(
            _weighted_metric_label(metric) for metric in metrics),
        "| ---: | --- | ---: | %s |" % " | ".join(
            "---:" for _ in metrics),
    ]
    for record in sorted(records, key=lambda item: item["rank"]):
        cells = ["%.1f%%" % (100.0 * record["rates"].get(metric, 0.0))
                 for metric in metrics]
        lines.append("| #%d | %s | %.1f%% | %s |" % (
            record["rank"], record["config"], 100.0 * record["score"],
            " | ".join(cells)))
    return lines


def write_pairwise_table(path, records):
    fields = (
        "metric", "metric_label", "model_a", "model_a_short", "model_b",
        "model_b_short", "n_pairs", "mean_a", "mean_b", "difference",
        "better", "test", "statistic", "p_value", "p_holm", "significant",
        "unit", "higher_is_better", "effect_size", "discordant_a_only",
        "discordant_b_only",
    )
    with open(path, "w", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=fields,
                                extrasaction="ignore")
        writer.writeheader()
        for record in records:
            row = {}
            for field in fields:
                value = record.get(field)
                if field in ("p_value", "p_holm") and value is not None:
                    row[field] = "%.6g" % value
                elif field == "statistic" and value is not None:
                    row[field] = "%.6f" % value
                elif isinstance(value, float):
                    row[field] = "%.6f" % value
                elif value is None:
                    row[field] = ""
                else:
                    row[field] = value
            writer.writerow(row)


def plot_significance_heatmap(path, configs, pairwise, metric_key, subtitle):
    """Plot Holm-adjusted pairwise significance as a labelled matrix."""
    records = [record for record in pairwise
               if record["metric"] == metric_key]
    if not records:
        return
    metric = next(item for item in PAIRWISE_METRICS
                  if item["key"] == metric_key)
    items = [config for config in configs
             if config[metric_key]["mean"] is not None]
    items.sort(key=lambda config: mean_of(config, metric_key),
               reverse=metric["higher_better"])
    if len(items) < 2:
        return
    names = [config["run_key"] for config in items]
    labels = [config["short"] for config in items]
    p_lookup = {}
    for record in records:
        p_lookup[(record["model_a"], record["model_b"])] = record["p_holm"]
        p_lookup[(record["model_b"], record["model_a"])] = record["p_holm"]

    size = len(items)
    grid = [[float("nan")] * size for _ in range(size)]
    max_log = 0.0
    for row_index, key_a in enumerate(names):
        for col_index, key_b in enumerate(names):
            if row_index == col_index:
                grid[row_index][col_index] = 0.0
                continue
            p_value = p_lookup.get((key_a, key_b))
            if p_value is None:
                continue
            value = -math.log10(max(p_value, 1e-300))
            grid[row_index][col_index] = value
            max_log = max(max_log, value)

    fig, ax = plt.subplots(figsize=(13.5, 11.0))
    fig.subplots_adjust(left=0.34, right=0.92, top=0.88, bottom=0.20)
    _decorate(fig, ax, "Pairwise significance: %s" % metric["label"],
              subtitle, "configuration")
    colormap = plt.get_cmap("YlGnBu").copy()
    colormap.set_bad("#eeeeee")
    image = ax.imshow(grid, cmap=colormap, vmin=0.0,
                      vmax=max(3.0, min(12.0, max_log)),
                      aspect="auto", interpolation="nearest")
    ax.set_xticks(range(size))
    ax.set_xticklabels(labels, rotation=55, ha="right", fontsize=8)
    ax.set_yticks(range(size))
    ax.set_yticklabels(labels, fontsize=8)
    ax.tick_params(length=0)
    for row_index, key_a in enumerate(names):
        for col_index, key_b in enumerate(names):
            if row_index == col_index:
                text = "—"
            else:
                p_value = p_lookup.get((key_a, key_b))
                text = (_pairwise_significance_stars(p_value)
                        if p_value is not None else "n/a")
            ax.text(col_index, row_index, text, ha="center", va="center",
                    fontsize=10, color="#111111", fontweight="bold")
    colorbar = fig.colorbar(image, ax=ax, fraction=0.035, pad=0.02)
    colorbar.set_label("-log10(Holm-adjusted p)", fontsize=9)
    colorbar.ax.tick_params(labelsize=8)
    fig.text(0.34, 0.055,
             "*** Holm p < 0.001 · ** < 0.01 · * < 0.05 · ns not significant",
             fontsize=9, color="#555555", ha="left")
    fig.savefig(path, dpi=200)
    plt.close(fig)


def plot_pairwise_effects(path, pairwise, subtitle):
    """Plot every paired comparison as a volcano-style effect panel.

    The x axis is the mean paired difference in the model-A-minus-model-B
    direction, flipped for lower-is-better metrics so that positive always
    favours model A. The y axis is the Holm-adjusted significance.
    """
    metric_items = [metric for metric in PAIRWISE_METRICS
                    if any(record["metric"] == metric["key"]
                           for record in pairwise)]
    if not metric_items:
        return
    columns = 2
    rows = int(math.ceil(len(metric_items) / float(columns)))
    fig, axes = plt.subplots(rows, columns, figsize=(15, 4.6 * rows + 1.4))
    axes = list(axes.flat) if hasattr(axes, "flat") else [axes]
    fig.subplots_adjust(left=0.07, right=0.97, top=0.90, bottom=0.07,
                        hspace=0.55, wspace=0.22)
    threshold = -math.log10(0.05)
    for ax, metric in zip(axes, metric_items):
        records = [record for record in pairwise
                   if record["metric"] == metric["key"]
                   and record.get("p_holm") is not None]
        if not records:
            ax.axis("off")
            continue
        effect_scale = 100.0 if metric["percent"] else 1.0
        effects = [
            (record["difference"] if metric["higher_better"]
             else -record["difference"]) * effect_scale
            for record in records]
        significance = [
            -math.log10(max(record["p_holm"], 1e-300))
            for record in records]
        colors = ["#c0392b" if record["significant"] else "#9aa4ad"
                  for record in records]
        markers = ["^" if record["model_a"].startswith("triangulation")
                   else "o" for record in records]
        for marker in ("^", "o"):
            indices = [index for index, item in enumerate(markers)
                       if item == marker]
            if not indices:
                continue
            ax.scatter([effects[index] for index in indices],
                       [significance[index] for index in indices],
                       s=46, marker=marker,
                       c=[colors[index] for index in indices],
                       edgecolors="#333333", linewidths=0.5, alpha=0.86,
                       zorder=3)
        ax.axhline(threshold, color="#555555", linestyle="--", linewidth=1.0)
        ax.axvline(0.0, color="#bbbbbb", linewidth=0.8)
        ax.set_title("%s · %d/%d significant" % (
            metric["label"], sum(1 for record in records
                                 if record["significant"]), len(records)),
            fontsize=11, fontweight="bold", loc="left")
        unit = "%" if metric["percent"] else " %s" % metric["unit"]
        ax.set_xlabel("mean paired difference (model A - model B%s)" % unit,
                      fontsize=9)
        ax.set_ylabel("-log10(Holm p)", fontsize=9)
        ax.tick_params(labelsize=8)
        for side in ("top", "right"):
            ax.spines[side].set_visible(False)
        ax.grid(True, alpha=0.25, linewidth=0.6)
    for ax in axes[len(metric_items):]:
        ax.axis("off")
    handles = [
        Line2D([0], [0], marker="^", color="none", markerfacecolor="#c0392b",
               markeredgecolor="#333333", markersize=8,
               label="significant · triangulation (A)"),
        Line2D([0], [0], marker="o", color="none", markerfacecolor="#c0392b",
               markeredgecolor="#333333", markersize=8,
               label="significant · stereo-net (A)"),
        Line2D([0], [0], marker="o", color="none", markerfacecolor="#9aa4ad",
               markeredgecolor="#333333", markersize=8,
               label="not significant"),
        Line2D([0], [0], color="#555555", linestyle="--", linewidth=1.0,
               label="Holm p = 0.05"),
    ]
    fig.legend(handles=handles, loc="upper center", ncol=4, frameon=False,
               fontsize=9, bbox_to_anchor=(0.5, 0.965))
    fig.suptitle("Pairwise paired-test effects", fontsize=17,
                 fontweight="bold", y=0.995)
    fig.text(0.055, 0.945,
             "%s · positive x favours model A · marker shape = model A "
             "pipeline" % subtitle, fontsize=9, color="#777777",
             ha="left", va="top")
    fig.savefig(path, dpi=200)
    plt.close(fig)


def plot_pairwise_summary(path, pairwise, subtitle):
    """Stack significant and non-significant pair counts by metric."""
    if not pairwise:
        return
    items = []
    for metric in PAIRWISE_METRICS:
        records = [record for record in pairwise
                   if record["metric"] == metric["key"]]
        if records:
            significant = sum(1 for record in records
                              if record["significant"])
            items.append((metric["label"], significant, len(records)))
    if not items:
        return

    fig, ax = plt.subplots(figsize=(12, max(4.2, 0.62 * len(items) + 2.2)))
    fig.subplots_adjust(left=0.32, right=0.90, top=0.80, bottom=0.12)
    _decorate(fig, ax, "Pairwise significance summary", subtitle,
              "number of configuration pairs")
    y = list(range(len(items)))
    significant = [item[1] for item in items]
    remaining = [item[2] - item[1] for item in items]
    ax.barh(y, significant, color="#c0392b", height=0.62,
            label="significant (Holm p < 0.05)")
    ax.barh(y, remaining, left=significant, color="#b8c2cc", height=0.62,
            label="not significant")
    ax.set_yticks(y)
    ax.set_yticklabels([item[0] for item in items], fontsize=9)
    ax.invert_yaxis()
    ax.set_xlim(0, max(item[2] for item in items) * 1.18)
    for index, (_, count, total) in enumerate(items):
        ax.text(total + 0.4, index, "%d / %d (%.0f%%)" % (
            count, total, 100.0 * count / total), va="center", fontsize=9,
            fontweight="bold", color="#222222")
    ax.legend(loc="lower right", frameon=False, fontsize=9)
    fig.savefig(path, dpi=200)
    plt.close(fig)


def _blank_counter():
    return {"wins": 0, "losses": 0, "ties": 0}


def _tally(counter, model_key, winner, record):
    if winner == "tie":
        counter["ties"] += 1
    elif ((winner == "model_a" and model_key == record["model_a"])
          or (winner == "model_b" and model_key == record["model_b"])):
        counter["wins"] += 1
    else:
        counter["losses"] += 1


def _win_rate(counter):
    total = counter["wins"] + counter["losses"] + counter["ties"]
    if not total:
        return None
    return (counter["wins"] + 0.5 * counter["ties"]) / total


def _pair_winner(record):
    mean_a = record.get("mean_a")
    mean_b = record.get("mean_b")
    if mean_a is None or mean_b is None or mean_a == mean_b:
        return "tie"
    a_better = ((mean_a > mean_b) == record["higher_is_better"])
    return "model_a" if a_better else "model_b"


def _rank_records(records, rate_field, rank_field, mean_field=None,
                  higher_better=True):
    """Assign competition ranks from a pairwise win-rate field."""
    eligible = [record for record in records if record.get(rate_field) is not None]
    if not eligible:
        return
    def sort_key(record):
        mean = record.get(mean_field) if mean_field else None
        mean_key = ((-mean if higher_better else mean)
                    if mean is not None else 0.0)
        return (-record[rate_field], mean_key, record["short"])
    eligible.sort(key=sort_key)
    previous = None
    rank = 0
    for position, record in enumerate(eligible, start=1):
        rate = record[rate_field]
        if previous is None or abs(rate - previous) > 1e-12:
            rank = position
            previous = rate
        record[rank_field] = rank


def build_pairwise_ranking(pairwise, configs):
    """Rank configurations from their pairwise wins across every metric.

    Each pair contributes one win to the better mean on that metric, one loss
    to the other configuration, and half a win to each side when the means
    tie. ``significant_win_rate`` instead treats non-significant pairs as
    ties, so it shows which ordering the Holm-corrected tests actually
    support. Overall rates average the metrics with pairwise comparisons
    equally (all five when manual labels are present).
    """
    metric_keys = [metric["key"] for metric in PAIRWISE_METRICS]
    all_counters = {
        config["run_key"]: {key: _blank_counter() for key in metric_keys}
        for config in configs}
    significant_counters = {
        config["run_key"]: {key: _blank_counter() for key in metric_keys}
        for config in configs}
    for record in pairwise:
        metric_key = record["metric"]
        if metric_key not in metric_keys:
            continue
        winner = _pair_winner(record)
        for model_key in (record["model_a"], record["model_b"]):
            if model_key not in all_counters:
                continue
            _tally(all_counters[model_key][metric_key], model_key, winner,
                   record)
            if record["significant"]:
                _tally(significant_counters[model_key][metric_key],
                       model_key, winner, record)
            else:
                significant_counters[model_key][metric_key]["ties"] += 1

    ranking = []
    for config in configs:
        key = config["run_key"]
        overall = _blank_counter()
        significant_overall = _blank_counter()
        record = {
            "run_key": key,
            "short": config["short"],
            "config": config["short"],
            "pipeline": config["pipeline"],
            "detector": config["detector"],
            "depth": config["depth"],
        }
        for metric in PAIRWISE_METRICS:
            metric_key = metric["key"]
            counter = all_counters[key][metric_key]
            significant_counter = significant_counters[key][metric_key]
            for field in ("wins", "losses", "ties"):
                record["%s_%s" % (metric_key, field)] = counter[field]
                overall[field] += counter[field]
                significant_overall[field] += significant_counter[field]
            record["%s_win_rate" % metric_key] = _win_rate(counter)
            record["%s_significant_win_rate" % metric_key] = _win_rate(
                significant_counter)
            record["%s_mean" % metric_key] = config[metric_key]["mean"]
        record.update({
            "wins": overall["wins"],
            "losses": overall["losses"],
            "ties": overall["ties"],
            "win_rate": _win_rate(overall),
            "significant_wins": significant_overall["wins"],
            "significant_losses": significant_overall["losses"],
            "significant_ties": significant_overall["ties"],
            "significant_win_rate": _win_rate(significant_overall),
        })
        ranking.append(record)

    for metric in PAIRWISE_METRICS:
        metric_key = metric["key"]
        _rank_records(ranking, "%s_win_rate" % metric_key,
                      "%s_rank" % metric_key, "%s_mean" % metric_key,
                      metric["higher_better"])
        _rank_records(ranking, "%s_significant_win_rate" % metric_key,
                      "%s_significant_rank" % metric_key,
                      "%s_mean" % metric_key, metric["higher_better"])

    def overall_sort_key(record):
        return (-record["win_rate"], -record["significant_win_rate"],
                record["short"])
    ordered = sorted(ranking, key=overall_sort_key)
    previous = None
    rank = 0
    for position, record in enumerate(ordered, start=1):
        if previous is None or abs(record["win_rate"] - previous) > 1e-12:
            rank = position
            previous = record["win_rate"]
        record["rank"] = rank

    significant_ordered = sorted(
        ranking, key=lambda record: (-record["significant_win_rate"],
                                     -record["win_rate"], record["short"]))
    previous = None
    rank = 0
    for position, record in enumerate(significant_ordered, start=1):
        rate = record["significant_win_rate"]
        if previous is None or abs(rate - previous) > 1e-12:
            rank = position
            previous = rate
        record["significant_rank"] = rank
    return ranking


def write_pairwise_ranking_table(path, ranking):
    fields = [
        "rank", "significant_rank", "short", "run_key", "pipeline",
        "detector", "depth", "win_rate", "wins", "losses", "ties",
        "significant_win_rate", "significant_wins", "significant_losses",
        "significant_ties",
    ]
    for metric in PAIRWISE_METRICS:
        key = metric["key"]
        fields.extend([
            "%s_rank" % key, "%s_win_rate" % key,
            "%s_significant_rank" % key, "%s_significant_win_rate" % key,
            "%s_wins" % key, "%s_losses" % key, "%s_ties" % key,
        ])
    with open(path, "w", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=fields, extrasaction="ignore")
        writer.writeheader()
        for record in sorted(ranking, key=lambda item: item["rank"]):
            row = {}
            for field in fields:
                value = record.get(field)
                if isinstance(value, float):
                    row[field] = "%.6f" % value
                else:
                    row[field] = value
            writer.writerow(row)


def plot_pairwise_ranking(path, ranking, subtitle, significant=False):
    """Plot overall pairwise win rates for all or significant-only outcomes."""
    rate_field = "significant_win_rate" if significant else "win_rate"
    rank_field = "significant_rank" if significant else "rank"
    count_fields = (("significant_wins", "significant_losses",
                     "significant_ties") if significant
                    else ("wins", "losses", "ties"))
    items = sorted(
        [record for record in ranking if record.get(rate_field) is not None],
        key=lambda record: (record[rank_field], -record[rate_field],
                            record["short"]))
    if not items:
        return
    fig, ax = plt.subplots(figsize=(14, max(4.8, 0.54 * len(items) + 2.6)))
    fig.subplots_adjust(left=0.36, right=0.93, top=0.84, bottom=0.12)
    title = ("Significant-only pairwise ranking across all metrics"
             if significant else "Pairwise ranking across all metrics")
    xlabel = ("mean significant-only pairwise win rate across all metrics"
              if significant
              else "mean pairwise win rate across all metrics")
    _decorate(fig, ax, title, subtitle, xlabel)
    y = list(range(len(items)))
    rates = [record[rate_field] for record in items]
    colors = [DETECTOR_COLORS.get(record["detector"], "#666666")
              for record in items]
    ax.barh(y, rates, color=colors, height=0.66, alpha=0.92)
    ax.set_yticks(y)
    ax.set_yticklabels(["#%d  %s" % (record[rank_field], record["short"])
                        for record in items], fontsize=9)
    ax.invert_yaxis()
    ax.set_xlim(0.0, 1.12)
    ax.xaxis.set_major_formatter(
        plt.FuncFormatter(lambda value, _: "%.0f%%" % (100.0 * value)))
    for index, record in enumerate(items):
        ax.annotate("%.1f%%  (%d-%d-%d)" % (
                        100.0 * record[rate_field],
                        record[count_fields[0]], record[count_fields[1]],
                        record[count_fields[2]]),
                    xy=(record[rate_field], index), xytext=(5, 0),
                    textcoords="offset points", va="center", fontsize=8,
                    color="#333333", zorder=5)
    _detector_legend(ax)
    fig.savefig(path, dpi=200)
    plt.close(fig)


def plot_pairwise_metric_ranking(path, ranking, subtitle, significant=False):
    """Plot the all-outcome or significant-only pairwise ranking per metric."""
    rate_suffix = "significant_win_rate" if significant else "win_rate"
    rank_suffix = "significant_rank" if significant else "rank"
    metric_items = []
    for metric in PAIRWISE_METRICS:
        field = "%s_%s" % (metric["key"], rate_suffix)
        if any(record.get(field) is not None for record in ranking):
            metric_items.append(metric)
    if not metric_items:
        return
    columns = 2
    rows = int(math.ceil(len(metric_items) / float(columns)))
    fig, axes = plt.subplots(rows, columns,
                             figsize=(19.0, max(9.0, 5.1 * rows + 1.2)))
    axes = list(axes.flat) if hasattr(axes, "flat") else [axes]
    fig.subplots_adjust(left=0.15, right=0.98, top=0.90, bottom=0.08,
                        wspace=0.42, hspace=0.42)
    for ax, metric in zip(axes, metric_items):
        key = metric["key"]
        rate_field = "%s_%s" % (key, rate_suffix)
        rank_field = "%s_%s" % (key, rank_suffix)
        items = sorted(
            [record for record in ranking
             if record.get(rate_field) is not None],
            key=lambda record: (record[rank_field], -record[rate_field],
                                record["short"]))
        y = list(range(len(items)))
        rates = [record[rate_field] for record in items]
        colors = [DETECTOR_COLORS.get(record["detector"], "#666666")
                  for record in items]
        ax.barh(y, rates, color=colors, height=0.66, alpha=0.92)
        ax.set_yticks(y)
        ax.set_yticklabels(["#%d  %s" % (record[rank_field], record["short"])
                            for record in items], fontsize=7.2)
        ax.invert_yaxis()
        ax.set_xlim(0.0, 1.08)
        ax.xaxis.set_major_formatter(
            plt.FuncFormatter(lambda value, _: "%.0f%%" % (100.0 * value)))
        ax.set_title(metric["label"], fontsize=10.5, fontweight="bold",
                     loc="left")
        for side in ("top", "right", "left"):
            ax.spines[side].set_visible(False)
        ax.tick_params(axis="y", length=0)
        ax.tick_params(axis="x", labelsize=8)
        ax.grid(True, axis="x", alpha=0.25, linewidth=0.6)
        for index, record in enumerate(items):
            ax.annotate("%.1f%%" % (100.0 * record[rate_field]),
                        xy=(record[rate_field], index), xytext=(4, 0),
                        textcoords="offset points", va="center",
                        fontsize=7.2, color="#333333", zorder=5)
    for ax in axes[len(metric_items):]:
        ax.axis("off")
    handles = [Patch(facecolor=DETECTOR_COLORS[detector],
                     label=DETECTOR_LABELS[detector])
               for detector in DETECTORS]
    fig.legend(handles=handles, loc="upper center",
               ncol=len(handles), frameon=False, fontsize=9,
               bbox_to_anchor=(0.55, 0.955))
    title = ("Significant-only pairwise ranking by metric"
             if significant else "Pairwise ranking by metric")
    fig.suptitle(title, fontsize=17, fontweight="bold", y=0.995)
    fig.text(0.055, 0.935, subtitle, fontsize=9, color="#777777",
             ha="left", va="top")
    fig.savefig(path, dpi=200)
    plt.close(fig)


def plot_weighted_ranking(path, payload, subtitle):
    """Plot the weighted significant-only ranking from the native payload."""
    items = sorted(payload.get("ranking") or [],
                   key=lambda record: (record["rank"], -record["score"],
                                       record["config"]))
    if not items:
        return
    fig, ax = plt.subplots(figsize=(14, max(4.8, 0.54 * len(items) + 2.6)))
    fig.subplots_adjust(left=0.36, right=0.93, top=0.84, bottom=0.12)
    weights = payload.get("weights") or {}
    metric_weights = weights.get("metrics") or {}
    total_weight = sum(value for value in metric_weights.values()
                       if value > 0) or 1.0
    weight_text = ", ".join(
        "%s %d%%" % (_weighted_metric_label(name),
                     round(100 * value / total_weight))
        for name, value in sorted(metric_weights.items(),
                                  key=lambda item: -item[1]) if value > 0)
    _decorate(fig, ax, "Weighted significant-only pairwise ranking", subtitle,
              "weighted mean significant-only pairwise win rate")
    if weight_text:
        fig.text(0.36, 0.035, "weights: %s" % weight_text, fontsize=8,
                 color="#666666", ha="left", va="bottom")
    y = list(range(len(items)))
    scores = [record["score"] for record in items]
    colors = []
    for record in items:
        parts = record["run_key"].split("__")
        detector = parts[1] if len(parts) > 1 else ""
        colors.append(DETECTOR_COLORS.get(detector, "#666666"))
    ax.barh(y, scores, color=colors, height=0.66, alpha=0.92)
    ax.set_yticks(y)
    ax.set_yticklabels(["#%d  %s" % (record["rank"], record["config"])
                        for record in items], fontsize=9)
    ax.invert_yaxis()
    ax.set_xlim(0.0, 1.08)
    ax.xaxis.set_major_formatter(
        plt.FuncFormatter(lambda value, _: "%.0f%%" % (100.0 * value)))
    for index, record in enumerate(items):
        ax.text(record["score"] + 0.012, index, "%.1f%%" % (
            100.0 * record["score"]), va="center", fontsize=8,
            color="#333333")
    _detector_legend(ax)
    fig.savefig(path, dpi=200)
    plt.close(fig)


def mean_of(config, key):
    return config[key]["mean"] if config[key]["mean"] is not None else 0.0


def value_text(value, digits=3, percent=False):
    if value is None:
        return "n/a"
    if percent:
        return "%.1f%%" % (100.0 * value)
    return "%.*f" % (digits, value)


def _detector_legend(ax):
    handles = [Patch(facecolor=DETECTOR_COLORS[detector],
                     label=DETECTOR_LABELS[detector])
               for detector in DETECTORS]
    ax.legend(handles=handles, loc="lower center",
              bbox_to_anchor=(0.5, 1.01), ncol=3, frameon=False, fontsize=9)


def _decorate(fig, ax, title, subtitle, xlabel):
    fig.suptitle(title, fontsize=17, fontweight="bold", y=0.985)
    fig.text(0.055, 0.950, subtitle, fontsize=9, color="#777777",
             ha="left", va="top")
    ax.set_xlabel(xlabel, fontsize=10)
    for side in ("top", "right", "left"):
        ax.spines[side].set_visible(False)
    ax.tick_params(axis="y", length=0)


def plot_hbar(path, configs, key, title, xlabel, subtitle, fmt=None,
              higher_better=True, show_error=False):
    items = [config for config in configs if config[key]["mean"] is not None]
    items.sort(key=lambda cfg: mean_of(cfg, key), reverse=higher_better)
    if fmt is None:
        fmt = lambda value: value_text(value)

    fig, ax = plt.subplots(figsize=(14, max(4.6, 0.52 * len(items) + 2.4)))
    fig.subplots_adjust(left=0.34, right=0.94, top=0.87, bottom=0.10)
    _decorate(fig, ax, title, subtitle, xlabel)

    y = list(range(len(items)))
    means = [mean_of(config, key) for config in items]
    errors = [config[key]["ci95"] for config in items]
    colors = [DETECTOR_COLORS.get(config["detector"], "#666666")
              for config in items]
    ax.barh(y, means, xerr=errors, color=colors, height=0.68,
            error_kw={"ecolor": "#222222", "capsize": 3, "linewidth": 1.0},
            alpha=0.92)
    ax.set_yticks(y)
    ax.set_yticklabels(["%s\n%s" % (cfg["short"], cfg["detail"])
                        for cfg in items], fontsize=9)
    ax.invert_yaxis()
    upper = max([mean + error for mean, error in zip(means, errors)] + [0.0])
    ax.set_xlim(0, upper * 1.10 if upper > 0 else 1.0)
    ax.xaxis.set_major_formatter(
        plt.FuncFormatter(lambda value, _: fmt(value)))
    for index, mean in enumerate(means):
        label = fmt(mean)
        if show_error and errors[index]:
            label = "%s ± %s" % (label, fmt(errors[index]))
        ax.text(min(mean + errors[index] + upper * 0.015, ax.get_xlim()[1]),
                index, label, va="center", ha="left", fontsize=9)
    _detector_legend(ax)
    fig.savefig(path, dpi=200)
    plt.close(fig)


def plot_grouped_bars(path, configs, subtitle):
    items = sorted(configs, key=lambda cfg: mean_of(cfg, "score"),
                   reverse=True)
    fig, ax = plt.subplots(figsize=(14, max(4.6, 0.55 * len(items) + 2.4)))
    fig.subplots_adjust(left=0.34, right=0.94, top=0.88, bottom=0.10)
    _decorate(fig, ax, "Within-tolerance rate by configuration", subtitle,
              "share of applicable rows within configured tolerance")

    y = list(range(len(items)))
    distance = [mean_of(cfg, "distance_ok") for cfg in items]
    bearing = [mean_of(cfg, "bearing_ok") for cfg in items]
    ax.barh([index + 0.20 for index in y], distance, height=0.38,
            color="#1f77b4", label="distance ≤ tolerance")
    ax.barh([index - 0.20 for index in y], bearing, height=0.38,
            color="#2ca02c", label="bearing ≤ tolerance")
    ax.set_yticks(y)
    ax.set_yticklabels(["%s\n%s" % (cfg["short"], cfg["detail"])
                        for cfg in items], fontsize=9)
    ax.invert_yaxis()
    ax.set_xlim(0, 1.10)
    ax.xaxis.set_major_formatter(plt.FuncFormatter(lambda value, _: "%.0f%%" % (100 * value)))
    for index, (left, right) in enumerate(zip(distance, bearing)):
        ax.text(min(left + 0.01, 1.08), index + 0.20, "%.1f%%" % (100 * left),
                va="center", fontsize=8)
        ax.text(min(right + 0.01, 1.08), index - 0.20, "%.1f%%" % (100 * right),
                va="center", fontsize=8)
    ax.legend(loc="lower center", bbox_to_anchor=(0.5, 1.01), ncol=2,
              frameon=False, fontsize=10)
    fig.savefig(path, dpi=200)
    plt.close(fig)


def plot_stacked_accuracy(path, configs, subtitle):
    """Overlay automated detection and manual localisation accuracy per config.

    The two rates are independent checks, so bars are drawn on top of each other
    at the same y position (not summed) for direct comparison.
    """
    items = [config for config in configs
             if config["manual_accuracy"]["mean"] is not None]
    if not items:
        return
    items.sort(key=lambda cfg: (mean_of(cfg, "manual_accuracy"),
                                mean_of(cfg, "detection_score")), reverse=True)
    fig, ax = plt.subplots(figsize=(14, max(4.6, 0.55 * len(items) + 2.4)))
    fig.subplots_adjust(left=0.34, right=0.94, top=0.88, bottom=0.10)
    _decorate(fig, ax, "Automated vs manual accuracy by configuration",
              subtitle, "accuracy rate (independent checks, bars overlaid)")

    y = list(range(len(items)))
    automated = [mean_of(cfg, "detection_score") for cfg in items]
    manual = [mean_of(cfg, "manual_accuracy") for cfg in items]
    ax.barh(y, automated, height=0.68, color="#1f77b4", alpha=0.55,
            label="Automated detection accuracy")
    ax.barh(y, manual, height=0.68, color="#2ca02c", alpha=0.55,
            label="Manual localisation accuracy")
    ax.set_yticks(y)
    ax.set_yticklabels(["%s\n%s" % (cfg["short"], cfg["detail"])
                        for cfg in items], fontsize=9)
    ax.invert_yaxis()
    upper = max(automated + manual + [0.0])
    ax.set_xlim(0, upper * 1.12 if upper > 0 else 1.0)
    ax.xaxis.set_major_formatter(
        plt.FuncFormatter(lambda value, _: "%.0f%%" % (100 * value)))
    for index, (auto, man) in enumerate(zip(automated, manual)):
        ax.text(min(auto + upper * 0.012, ax.get_xlim()[1]), index - 0.14,
                "auto %.1f%%" % (100 * auto), va="center", ha="left",
                fontsize=8, color="#1f4f7a")
        ax.text(min(man + upper * 0.012, ax.get_xlim()[1]), index + 0.14,
                "manual %.1f%%" % (100 * man), va="center", ha="left",
                fontsize=8, color="#1f6b3a")
    ax.legend(loc="lower center", bbox_to_anchor=(0.5, 1.01), ncol=2,
              frameon=False, fontsize=10)
    fig.savefig(path, dpi=200)
    plt.close(fig)


def _pipeline_resource_means(configs, pipeline, fields):
    """Average per-configuration resource means within one pipeline."""
    selected = [config for config in configs
                if config.get("pipeline") == pipeline]
    means = {}
    for field in fields:
        values = [(config.get(field) or {}).get("mean") for config in selected]
        usable = [value for value in values if value is not None]
        means[field] = sum(usable) / len(usable) if usable else None
    return means, len(selected)


def plot_resource_usage_by_pipeline(path, configs, subtitle):
    """Show average CPU, RAM, and device-wide GPU utilization per pipeline."""
    pipelines = [name for name in PIPELINE_ORDER
                 if any(config.get("pipeline") == name for config in configs)]
    pipelines += [name for name in dict.fromkeys(
        config.get("pipeline") for config in configs)
        if name and name not in pipelines]
    if not pipelines:
        return

    panels = (
        ("detector_cpu_percent_avg", "depth_cpu_percent_avg",
         "Mean CPU usage", "percent", lambda value: "%.1f%%" % value),
        ("detector_ram_percent", "depth_ram_percent",
         "Mean RAM usage", "percent of system RAM",
         lambda value: "%.1f%%" % value),
        ("detector_gpu_utilization_percent_avg", None,
         "Mean GPU utilization", "device-wide percent",
         lambda value: "%.1f%%" % value),
    )
    fields = [field for detector_field, depth_field, _, _, _ in panels
              for field in (detector_field, depth_field) if field]
    data = {}
    for pipeline in pipelines:
        data[pipeline] = _pipeline_resource_means(configs, pipeline, fields)

    fig, axes = plt.subplots(1, len(panels), figsize=(15, 6.5))
    fig.subplots_adjust(left=0.07, right=0.98, top=0.82, bottom=0.20,
                        wspace=0.28)
    fig.suptitle("Mean resource usage by pipeline", fontsize=17,
                 fontweight="bold", y=0.985)
    fig.text(0.055, 0.950, subtitle, fontsize=9, color="#777777",
             ha="left", va="top")

    x = list(range(len(pipelines)))
    for ax, (detector_field, depth_field, title, xlabel, fmt) in zip(
            axes.ravel(), panels):
        ax.set_title("%s (%s)" % (title, xlabel), fontsize=11, pad=8)
        related = [detector_field] + ([depth_field] if depth_field else [])
        if not any(data[name][0][field] is not None
                   for name in pipelines for field in related):
            ax.text(0.5, 0.5, "no telemetry available", ha="center",
                    va="center", transform=ax.transAxes, fontsize=10,
                    color="#777777")
            ax.set_xticks([])
            ax.set_yticks([])
            ax.spines["top"].set_visible(False)
            ax.spines["right"].set_visible(False)
            continue

        detector = [data[name][0][detector_field] or 0.0 for name in pipelines]
        if depth_field:
            depth = [data[name][0][depth_field] or 0.0 for name in pipelines]
            ax.bar(x, detector, color=RESOURCE_PROCESS_COLORS["detector"],
                   label="detector", width=0.58, alpha=0.95)
            ax.bar(x, depth, bottom=detector,
                   color=RESOURCE_PROCESS_COLORS["depth"],
                   label="depth", width=0.58, alpha=0.95)
            totals = [first + second for first, second in zip(detector, depth)]
        else:
            ax.bar(x, detector, color=RESOURCE_DEVICE_COLOR,
                   label="device-wide", width=0.58, alpha=0.95)
            totals = detector

        ax.set_xticks(x)
        ax.set_xticklabels([
            "%s\n(%d configs)" % (name, data[name][1]) for name in pipelines],
            fontsize=9)
        ax.yaxis.set_major_formatter(plt.FuncFormatter(
            lambda value, _: fmt(value)))
        axis_max = _resource_axis_max(totals)
        ax.set_ylim(0, axis_max)
        ax.yaxis.set_major_locator(MaxNLocator(nbins=6))
        for index, total in enumerate(totals):
            ax.text(index, min(total + 0.04 * axis_max, 0.97 * axis_max),
                    fmt(total), ha="center", va="bottom", fontsize=8)
        ax.spines["top"].set_visible(False)
        ax.spines["right"].set_visible(False)

    handles = [
        Patch(facecolor=RESOURCE_PROCESS_COLORS["detector"],
              label="detector service"),
        Patch(facecolor=RESOURCE_PROCESS_COLORS["depth"],
              label="depth service (stereo-net only)"),
        Patch(facecolor=RESOURCE_DEVICE_COLOR,
              label="device-wide GPU utilization"),
    ]
    fig.legend(handles=handles, loc="lower center", ncol=3,
               bbox_to_anchor=(0.5, 0.015), frameon=False, fontsize=10)
    fig.savefig(path, dpi=200)
    plt.close(fig)


def plot_resource_usage_by_config(path, configs, subtitle):
    """Show CPU, RAM, and GPU utilization for every pipeline configuration."""
    if not configs:
        return
    pipeline_order = {name: index for index, name in enumerate(PIPELINE_ORDER)}
    ordered = sorted(configs, key=lambda config: (
        pipeline_order.get(config.get("pipeline"), len(pipeline_order)),
        str(config.get("short") or config.get("run_key") or "")))
    panels = (
        (("detector_cpu_percent_avg", "depth_cpu_percent_avg"),
         "Mean CPU usage", "percent", lambda value: "%.1f%%" % value),
        (("detector_ram_percent", "depth_ram_percent"),
         "Mean RAM usage", "percent of system RAM",
         lambda value: "%.1f%%" % value),
        (("detector_gpu_utilization_percent_avg",),
         "Mean GPU utilization", "device-wide percent",
         lambda value: "%.1f%%" % value),
    )
    fields = {field for names, _, _, _ in panels for field in names}
    values = [
        {field: (config.get(field) or {}).get("mean") for field in fields}
        for config in ordered]
    y = list(range(len(ordered)))
    labels = [_tiny_config(str(config.get("short") or config.get("run_key")))
              for config in ordered]

    fig, axes = plt.subplots(
        1, len(panels), figsize=(16, max(7.5, 0.48 * len(ordered) + 2.8)))
    fig.subplots_adjust(left=0.13, right=0.98, top=0.84, bottom=0.16,
                        wspace=0.34)
    fig.suptitle("Resource usage by pipeline configuration", fontsize=17,
                 fontweight="bold", y=0.985)
    fig.text(0.055, 0.950, subtitle, fontsize=9, color="#777777",
             ha="left", va="top")
    fig.text(0.055, 0.925,
             "Axes are scaled to the observed maximum (capped at 100%): CPU "
             "share of logical capacity, RAM share of system memory, GPU "
             "device-wide utilization. Detector and depth CPU/RAM are stacked; "
             "GPU process memory is omitted because no telemetry was recorded.",
             fontsize=9, color="#777777", ha="left", va="top")

    for ax, (field_names, title, xlabel, fmt) in zip(axes, panels):
        ax.set_title("%s (%s)" % (title, xlabel), fontsize=11, pad=8)
        if not any(values[index][field] is not None
                   for index in range(len(ordered)) for field in field_names):
            ax.text(0.5, 0.5, "no telemetry available", ha="center",
                    va="center", transform=ax.transAxes, fontsize=10,
                    color="#777777")
            ax.set_xticks([])
            ax.set_yticks([])
            ax.spines["top"].set_visible(False)
            ax.spines["right"].set_visible(False)
            continue

        series = []
        if len(field_names) == 2:
            series = [
                (field_names[0], RESOURCE_PROCESS_COLORS["detector"]),
                (field_names[1], RESOURCE_PROCESS_COLORS["depth"]),
            ]
        else:
            series = [(field_names[0], RESOURCE_DEVICE_COLOR)]
        lefts = [0.0] * len(ordered)
        for field, color in series:
            widths = [values[index][field] or 0.0
                      for index in range(len(ordered))]
            ax.barh(y, widths, left=lefts, height=0.66, color=color,
                    alpha=0.95)
            lefts = [left + width for left, width in zip(lefts, widths)]
        axis_max = _resource_axis_max(lefts)
        ax.set_xlim(0, axis_max)
        ax.xaxis.set_major_locator(MaxNLocator(nbins=6))
        ax.set_yticks(y)
        ax.set_yticklabels(labels, fontsize=8)
        ax.invert_yaxis()
        ax.xaxis.set_major_formatter(plt.FuncFormatter(
            lambda value, _: fmt(value)))
        for index, total in enumerate(lefts):
            ax.text(min(total + 0.04 * axis_max, 0.97 * axis_max), index,
                    fmt(total), va="center", fontsize=7.5)
        for side in ("top", "right", "left"):
            ax.spines[side].set_visible(False)
        ax.tick_params(axis="y", length=0)

    handles = [
        Patch(facecolor=RESOURCE_PROCESS_COLORS["detector"],
              label="detector service"),
        Patch(facecolor=RESOURCE_PROCESS_COLORS["depth"],
              label="depth service (stereo-net only)"),
        Patch(facecolor=RESOURCE_DEVICE_COLOR,
              label="device-wide GPU utilization"),
    ]
    fig.legend(handles=handles, loc="lower center", ncol=3,
               bbox_to_anchor=(0.5, 0.015), frameon=False, fontsize=9)
    fig.savefig(path, dpi=200)
    plt.close(fig)


def plot_scatter(path, configs, subtitle):
    fig, ax = plt.subplots(figsize=(14, 8))
    fig.subplots_adjust(left=0.08, right=0.72, top=0.86, bottom=0.12)
    _decorate(fig, ax, "Accuracy versus latency", subtitle,
              "mean latency per scored object (s)")
    ax.set_ylabel("mean overall score")
    scores = [mean_of(cfg, "score") for cfg in configs]
    lower = max(0.0, min(scores) - 0.035) if scores else 0.0
    upper = min(1.0, max(scores) + 0.035) if scores else 1.0
    ax.set_ylim(lower, upper)
    ax.yaxis.set_major_locator(MaxNLocator(nbins=7))
    max_latency = max([mean_of(cfg, "latency") for cfg in configs] + [1.0])
    ax.set_xlim(0, max_latency * 1.15)
    ax.yaxis.set_major_formatter(
        plt.FuncFormatter(lambda value, _: "%.0f%%" % (100 * value)))

    # Number the points instead of labelling them in place; the matching
    # numbered legend avoids overlapping text when configurations cluster.
    ordered = sorted(configs, key=lambda cfg: mean_of(cfg, "score"),
                     reverse=True)
    handles = []
    for number, config in enumerate(ordered, start=1):
        x = mean_of(config, "latency")
        y = mean_of(config, "score")
        color = DETECTOR_COLORS.get(config["detector"], "#666666")
        marker = "s" if config["pipeline"] == "triangulation" else "o"
        ax.scatter([x], [y], s=280, marker=marker, color=color,
                   edgecolors="#222222", linewidths=1.0, zorder=3)
        label = ax.annotate(str(number), (x, y), ha="center", va="center",
                            fontsize=8, fontweight="bold", color="white",
                            zorder=4)
        label.set_path_effects([pe.withStroke(linewidth=2,
                                              foreground="#222222")])
        handles.append(Line2D([0], [0], marker=marker, color="none",
                              markerfacecolor=color, markeredgecolor="#222222",
                              markersize=7,
                              label="%2d. %s" % (number, config["short"])))
    ax.legend(handles=handles, title="Configurations (numbered)",
              loc="center left", bbox_to_anchor=(1.01, 0.5),
              frameon=False, fontsize=8, title_fontsize=9,
              handletextpad=0.6, borderaxespad=0.0)
    fig.text(0.74, 0.08, "Square = triangulation · circle = stereo-net",
             fontsize=8, color="#777777", ha="left")
    fig.savefig(path, dpi=200)
    plt.close(fig)


def plot_stereo_heatmaps(path, configs, subtitle):
    lookup = {}
    for config in configs:
        if config["pipeline"] == "stereo-net" and config["depth"]:
            lookup[(config["detector"], config["depth"])] = config
    panels = (
        ("mean score", "score", True, lambda v: value_text(v, 3), False),
        ("visible accuracy", "visible", True,
         lambda v: value_text(v, 3, percent=True), False),
        ("distance MAE (m; lower is better)", "distance_error", False,
         lambda v: value_text(v, 3), False),
        ("distance RMSE (m, 95% CI; lower is better)", "distance_rmse", False,
         lambda v: value_text(v, 3), True),
        ("bearing MAE (deg; lower is better)", "bearing_error", False,
         lambda v: value_text(v, 2), False),
        ("bearing RMSE (deg, 95% CI; lower is better)", "bearing_rmse", False,
         lambda v: value_text(v, 2), True),
    )
    fig, axes = plt.subplots(
        len(panels), 1, figsize=(12, max(14, 2.8 * len(panels) + 1.2)))
    fig.subplots_adjust(left=0.16, right=0.95, top=0.90, bottom=0.07,
                        hspace=0.55)
    fig.suptitle("Stereo-net detector × depth matrix", fontsize=17,
                 fontweight="bold", y=0.985)
    fig.text(0.055, 0.950, subtitle, fontsize=9, color="#777777",
             ha="left", va="top")

    for ax, (title, key, higher_better, fmt, show_error) in zip(axes, panels):
        grid = []
        ci_grid = []
        for detector in DETECTORS:
            row = []
            ci_row = []
            for depth in DEPTHS:
                config = lookup.get((detector, depth))
                value = config[key]["mean"] if config else None
                row.append(value if value is not None else float("nan"))
                ci_row.append(
                    (config[key]["ci95"] if config else None)
                    if show_error else None)
            grid.append(row)
            ci_grid.append(ci_row)
        valid = [value for row in grid for value in row
                 if math.isfinite(value)]
        low, high = (min(valid), max(valid)) if valid else (0.0, 1.0)
        cmap_name = "RdYlGn" if higher_better else "RdYlGn_r"
        colormap = plt.get_cmap(cmap_name).copy()
        colormap.set_bad("#eeeeee")
        image = ax.imshow(grid, cmap=colormap, vmin=low, vmax=high,
                          aspect="auto", interpolation="nearest")
        ax.set_xticks(range(len(DEPTHS)))
        ax.set_xticklabels([DEPTH_LABELS[depth] for depth in DEPTHS])
        ax.set_yticks(range(len(DETECTORS)))
        ax.set_yticklabels([DETECTOR_LABELS[detector]
                            for detector in DETECTORS])
        ax.set_title(title, loc="left")
        ax.tick_params(length=0)
        for row_index, row in enumerate(grid):
            for col_index, value in enumerate(row):
                text = fmt(value) if math.isfinite(value) else "n/a"
                ci = ci_grid[row_index][col_index]
                if ci is not None:
                    text = "%s\n± %s" % (text, fmt(ci))
                ax.text(col_index, row_index, text, ha="center", va="center",
                        fontsize=9 if ci is not None else 11, color="#111111")
        colorbar = fig.colorbar(image, ax=ax, fraction=0.025, pad=0.015)
        colorbar.ax.tick_params(labelsize=8)
    fig.text(0.16, 0.035,
             "Triangulation has no depth axis and is compared in the bar charts.",
             fontsize=9, color="#777777")
    fig.savefig(path, dpi=200)
    plt.close(fig)


def _tiny_config(label):
    replacements = (
        (" · ", " "), (" + ", "/"), ("Grounding DINO", "GDINO"),
        ("YOLO-World", "YW"), ("YOLOE-26", "YE26"),
        ("FastFoundation", "FF"), ("LiteAnyStereo", "LAS"),
        ("RT-IGEVPP", "RT"),
    )
    text = str(label)
    for old, new in replacements:
        text = text.replace(old, new)
    return text


def plot_object_heatmaps(path, object_records, object_summary, configs,
                         subtitle):
    objects = [record["object"] for record in sorted(
        object_summary, key=lambda rec: rec.get("score_mean") or 0.0,
        reverse=True)]
    config_names = [config["short"] for config in configs]
    lookup = {(record["object"], record["config"]): record
              for record in object_records}
    panels = (
        ("mean score", "score_mean", lambda value: value_text(value, 3)),
        ("visibility accuracy", "visible_mean",
         lambda value: value_text(value, 3, percent=True)),
    )
    fig, axes = plt.subplots(
        len(panels), 1, figsize=(18, 0.85 * len(objects) + 3.2))
    fig.subplots_adjust(left=0.20, right=0.94, top=0.88, bottom=0.10,
                        hspace=0.55)
    fig.suptitle("Per-object statistics by configuration", fontsize=17,
                 fontweight="bold", y=0.985)
    fig.text(0.055, 0.950, subtitle, fontsize=9, color="#777777",
             ha="left", va="top")
    for ax, (title, key, fmt) in zip(axes, panels):
        grid = []
        for obj in objects:
            row = []
            for cfg in config_names:
                value = (lookup.get((obj, cfg)) or {}).get(key)
                row.append(value if value is not None else float("nan"))
            grid.append(row)
        valid = [value for row in grid for value in row
                 if math.isfinite(value)]
        low, high = (min(valid), max(valid)) if valid else (0.0, 1.0)
        image = ax.imshow(grid, cmap="RdYlGn", vmin=low, vmax=high,
                          aspect="auto", interpolation="nearest")
        ax.set_xticks(range(len(config_names)))
        ax.set_xticklabels([_tiny_config(cfg) for cfg in config_names],
                           rotation=45, ha="right", fontsize=9)
        ax.set_yticks(range(len(objects)))
        ax.set_yticklabels(objects, fontsize=10)
        ax.set_title(title, loc="left")
        ax.tick_params(length=0)
        for row_index, row in enumerate(grid):
            for col_index, value in enumerate(row):
                text = fmt(value) if math.isfinite(value) else "n/a"
                ax.text(col_index, row_index, text, ha="center", va="center",
                        fontsize=9, color="#111111")
        colorbar = fig.colorbar(image, ax=ax, fraction=0.02, pad=0.015)
        colorbar.ax.tick_params(labelsize=8)
    fig.savefig(path, dpi=200)
    plt.close(fig)


def plot_scene_heatmap(path, scene_records, scene_summary, configs, subtitle):
    scenes = [record["scene"] for record in sorted(
        scene_summary, key=lambda rec: rec.get("score_mean") or 0.0)]
    config_names = [config["short"] for config in configs]
    lookup = {(record["scene"], record["config"]): record
              for record in scene_records}
    grid = []
    for scene in scenes:
        row = []
        for cfg in config_names:
            value = (lookup.get((scene, cfg)) or {}).get("score_mean")
            row.append(value if value is not None else float("nan"))
        grid.append(row)
    valid = [value for row in grid for value in row if math.isfinite(value)]
    low, high = (min(valid), max(valid)) if valid else (0.0, 1.0)
    fig, ax = plt.subplots(figsize=(18, max(8, 0.22 * len(scenes) + 2.5)))
    fig.subplots_adjust(left=0.28, right=0.94, top=0.88, bottom=0.16)
    fig.suptitle("Mean score by scene and configuration (hardest first)",
                 fontsize=17, fontweight="bold", y=0.985)
    fig.text(0.055, 0.950, subtitle, fontsize=9, color="#777777",
             ha="left", va="top")
    image = ax.imshow(grid, cmap="RdYlGn", vmin=low, vmax=high,
                      aspect="auto", interpolation="nearest")
    ax.set_xticks(range(len(config_names)))
    ax.set_xticklabels([_tiny_config(cfg) for cfg in config_names],
                       rotation=60, ha="right", fontsize=8)
    ax.set_yticks(range(len(scenes)))
    ax.set_yticklabels(scenes, fontsize=7)
    ax.tick_params(length=0)
    colorbar = fig.colorbar(image, ax=ax, fraction=0.02, pad=0.015)
    colorbar.ax.set_label("mean score")
    colorbar.ax.tick_params(labelsize=8)
    fig.savefig(path, dpi=200)
    plt.close(fig)


def plot_scene_difficulty(path, scene_summary, subtitle):
    records = sorted(scene_summary,
                     key=lambda rec: rec.get("score_mean") or 0.0)
    fig, ax = plt.subplots(figsize=(14, max(6, 0.20 * len(records) + 2.4)))
    fig.subplots_adjust(left=0.30, right=0.94, top=0.88, bottom=0.10)
    _decorate(fig, ax, "Scene difficulty across all configurations", subtitle,
              "mean score over all configurations")
    names = [record["scene"] for record in records]
    scores = [record.get("score_mean") or 0.0 for record in records]
    y = list(range(len(records)))
    ax.barh(y, scores, height=0.70, color="#4c78a8")
    ax.set_yticks(y)
    ax.set_yticklabels(names, fontsize=7)
    ax.invert_yaxis()
    ax.set_xlim(0, 1.0)
    for index, score in enumerate(scores):
        ax.text(min(score + 0.01, 0.99), index, "%.3f" % score,
                va="center", fontsize=7)
    fig.savefig(path, dpi=200)
    plt.close(fig)


def plot_object_difficulty(path, object_summary, subtitle):
    """Rank detectable objects by detection performance, hardest first."""
    records = []
    for record in object_summary or ():
        name = str(record.get("object") or "").strip()
        value = record.get("detection_performance_mean")
        if name and name.lower() != "none" and value is not None:
            records.append(record)
    records.sort(key=lambda rec: float(rec["detection_performance_mean"]))
    if not records:
        return

    scores = [float(rec["detection_performance_mean"]) for rec in records]
    ci = [float(rec.get("detection_performance_ci95") or 0.0)
          for rec in records]
    names = [str(rec["object"]) for rec in records]
    shots = [int(rec.get("shots") or 0) for rec in records]
    y = list(range(len(records)))
    low, high = min(scores), max(scores)
    cmap = plt.get_cmap("RdYlGn")
    colors = [
        cmap(0.10 + 0.80 * (score - low) / (high - low))
        if high > low else cmap(0.5) for score in scores]

    fig, (ax_perf, ax_checks) = plt.subplots(
        1, 2, figsize=(15, max(5.2, 0.70 * len(records) + 2.8)),
        gridspec_kw={"width_ratios": (1.10, 1.0)})
    fig.subplots_adjust(left=0.22, right=0.96, top=0.84, bottom=0.16,
                        wspace=0.38)
    fig.suptitle("Most difficult objects to detect", fontsize=17,
                 fontweight="bold", y=0.985)
    fig.text(0.055, 0.950, subtitle, fontsize=9, color="#777777",
             ha="left", va="top")
    fig.text(0.055, 0.925,
             "Ranked by detection performance (lower = harder); "
             "absent-target `none` captures are excluded",
             fontsize=9, color="#777777", ha="left", va="top")

    ax_perf.barh(y, scores, height=0.66, color=colors, xerr=ci,
                 error_kw={"ecolor": "#333333", "elinewidth": 1, "capsize": 3})
    ax_perf.set_yticks(y)
    ax_perf.set_yticklabels([
        "%s\n(%d shots)" % (name, count)
        for name, count in zip(names, shots)], fontsize=9)
    ax_perf.invert_yaxis()
    ax_perf.set_xlim(0, 1.0)
    ax_perf.set_xlabel("detection performance (0–1)")
    ax_perf.set_title("Hardest first · 95% CI", loc="left", fontsize=11)
    overall = sum(scores) / len(scores)
    ax_perf.axvline(overall, color="#555555", linestyle="--", linewidth=1)
    ax_perf.text(overall, -0.55, "mean", color="#555555", fontsize=8,
                 ha="center", va="bottom")
    for index, (score, error) in enumerate(zip(scores, ci)):
        ax_perf.text(min(score + error + 0.015, 0.98), index,
                     "%.3f" % score, va="center", fontsize=9)

    width = 0.25
    checks = (
        ("visibility", "visible_mean", "#4c72b0"),
        ("within distance", "distance_ok_mean", "#55a868"),
        ("within bearing", "bearing_ok_mean", "#c44e52"),
    )
    for offset, (label, key, color) in zip((-width, 0.0, width), checks):
        values = [float(rec.get(key) or 0.0) for rec in records]
        ax_checks.barh([index + offset for index in y], values,
                       height=width * 0.90, color=color, label=label)
    ax_checks.set_yticks(y)
    ax_checks.set_yticklabels([])
    ax_checks.invert_yaxis()
    ax_checks.set_xlim(0, 1.0)
    ax_checks.set_xlabel("row-wise success rate (0–1)")
    ax_checks.set_title("Which checks are failing", loc="left", fontsize=11)
    handles = [Patch(facecolor=color, label=label)
               for label, _, color in checks]
    ax_checks.legend(handles=handles, loc="lower center",
                     bbox_to_anchor=(0.5, -0.22), ncol=3,
                     frameon=False, fontsize=9)

    for ax in (ax_perf, ax_checks):
        for side in ("top", "right", "left"):
            ax.spines[side].set_visible(False)
        ax.tick_params(axis="y", length=0)
    fig.savefig(path, dpi=200)
    plt.close(fig)


def write_metrics_table(path, configs):
    fields = (
        "run_key", "pipeline", "detector", "depth", "model", "rows", "errors",
        "score_mean", "score_ci95",
        "automated_overall_score_mean", "automated_overall_score_ci95",
        "detection_performance_mean", "detection_performance_ci95",
        "resource_efficiency_mean", "resource_efficiency_ci95",
        *RESOURCE_CSV_FIELDS,
        "visible_mean", "visible_ci95",
        "distance_ok_mean", "distance_mae_m", "distance_mae_ci95",
        "distance_rmse_m", "distance_rmse_ci95", "distance_rmse_variance",
        "distance_n", "bearing_ok_mean", "bearing_mae_deg", "bearing_mae_ci95",
        "bearing_rmse_deg", "bearing_rmse_ci95", "bearing_rmse_variance",
        "bearing_n",
        "latency_s", "latency_ci95",
        "obstacle_mean", "manual_n", "manual_accuracy_mean",
        "manual_accuracy_ci95", "trials_csv", "summary_json",
    )
    with open(path, "w", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=fields)
        writer.writeheader()
        for config in configs:
            writer.writerow({
                "run_key": config["run_key"],
                "pipeline": config["pipeline"],
                "detector": config["detector"],
                "depth": config["depth"] or "",
                "model": config["model"],
                "rows": config["rows"],
                "errors": config["errors"],
                "score_mean": "%.6f" % mean_of(config, "score"),
                "score_ci95": "%.6f" % config["score"]["ci95"],
                "automated_overall_score_mean": "%.6f" % mean_of(
                    config, "automated_overall_score"),
                "automated_overall_score_ci95": "%.6f" % config[
                    "automated_overall_score"]["ci95"],
                "detection_performance_mean": "%.6f" % mean_of(
                    config, "detection_score"),
                "detection_performance_ci95": "%.6f" % config[
                    "detection_score"]["ci95"],
                "resource_efficiency_mean": (
                    "" if config["resource_efficiency"]["mean"] is None
                    else "%.6f" % config["resource_efficiency"]["mean"]),
                "resource_efficiency_ci95": (
                    "" if config["resource_efficiency"]["mean"] is None
                    else "%.6f" % config["resource_efficiency"]["ci95"]),
                **{
                    field: (
                        "" if config[field]["mean"] is None
                        else "%.6f" % config[field]["mean"])
                    for field in RESOURCE_CSV_FIELDS
                },
                "visible_mean": "%.6f" % mean_of(config, "visible"),
                "visible_ci95": "%.6f" % config["visible"]["ci95"],
                "distance_ok_mean": "%.6f" % mean_of(config, "distance_ok"),
                "distance_mae_m": "%.6f" % mean_of(config, "distance_error"),
                "distance_mae_ci95": "%.6f" % config["distance_error"]["ci95"],
                "distance_rmse_m": "%.6f" % mean_of(config, "distance_rmse"),
                "distance_rmse_ci95": "%.6f" % config["distance_rmse"]["ci95"],
                "distance_rmse_variance": "%.6f" % config[
                    "distance_rmse"]["variance"],
                "distance_n": config["distance_error"]["n"],
                "bearing_ok_mean": "%.6f" % mean_of(config, "bearing_ok"),
                "bearing_mae_deg": "%.6f" % mean_of(config, "bearing_error"),
                "bearing_mae_ci95": "%.6f" % config["bearing_error"]["ci95"],
                "bearing_rmse_deg": "%.6f" % mean_of(config, "bearing_rmse"),
                "bearing_rmse_ci95": "%.6f" % config["bearing_rmse"]["ci95"],
                "bearing_rmse_variance": "%.6f" % config[
                    "bearing_rmse"]["variance"],
                "bearing_n": config["bearing_error"]["n"],
                "latency_s": "%.6f" % mean_of(config, "latency"),
                "latency_ci95": "%.6f" % config["latency"]["ci95"],
                "obstacle_mean": "%.6f" % mean_of(config, "obstacle"),
                "manual_n": config["manual_accuracy"]["n"],
                "manual_accuracy_mean": (
                    "" if config["manual_accuracy"]["mean"] is None
                    else "%.6f" % config["manual_accuracy"]["mean"]),
                "manual_accuracy_ci95": (
                    "" if config["manual_accuracy"]["mean"] is None
                    else "%.6f" % config["manual_accuracy"]["ci95"]),
                "trials_csv": config["trials_csv"],
                "summary_json": config["summary_json"],
            })


def write_report(path, configs, combined, images, subtitle, drilldown=None,
                 object_summary=None, pairwise=None, ranking=None,
                 weighted_ranking=None):
    best = {
        "score": max(configs, key=lambda cfg: mean_of(cfg, "score")),
        "detection": max(configs, key=lambda cfg: mean_of(
            cfg, "detection_score")),
        "resource": max(
            [cfg for cfg in configs
             if cfg["resource_efficiency"]["mean"] is not None],
            key=lambda cfg: mean_of(cfg, "resource_efficiency"), default=None),
        "visible": max(configs, key=lambda cfg: mean_of(cfg, "visible")),
        "distance": min(
            [cfg for cfg in configs if cfg["distance_error"]["mean"] is not None],
            key=lambda cfg: cfg["distance_error"]["mean"], default=None),
        "bearing": min(
            [cfg for cfg in configs if cfg["bearing_error"]["mean"] is not None],
            key=lambda cfg: cfg["bearing_error"]["mean"], default=None),
        "distance_rmse": min(
            [cfg for cfg in configs
             if cfg["distance_rmse"]["mean"] is not None],
            key=lambda cfg: cfg["distance_rmse"]["mean"], default=None),
        "bearing_rmse": min(
            [cfg for cfg in configs
             if cfg["bearing_rmse"]["mean"] is not None],
            key=lambda cfg: cfg["bearing_rmse"]["mean"], default=None),
        "latency": min(configs, key=lambda cfg: mean_of(cfg, "latency")),
        "manual": max(
            [cfg for cfg in configs
             if cfg["manual_accuracy"]["mean"] is not None],
            key=lambda cfg: mean_of(cfg, "manual_accuracy"), default=None),
    }
    lines = [
        "# Vision pipeline configuration comparison",
        "",
        subtitle,
        "",
        "Generated from `vision_eval_all_summary.json` and the per-run trial CSVs. "
        "Plots are rendered with matplotlib.",
        "Each configuration scored the same %d shots in the same shuffled order."
        % int(combined.get("shots") or 0),
        "",
        "## Headline results",
        "",
        "- Best mean overall score (65%% manual localisation + 35%% resource efficiency): **%s** (%.3f)" % (
            best["score"]["short"], mean_of(best["score"], "score")),
        "- Best detection performance: **%s** (%.3f)" % (
            best["detection"]["short"],
            mean_of(best["detection"], "detection_score")),
    ]
    detectable = [
        rec for rec in (object_summary or ())
        if str(rec.get("object") or "").strip().lower() != "none"
        and rec.get("detection_performance_mean") is not None]
    if detectable:
        hardest = min(
            detectable, key=lambda rec: float(rec["detection_performance_mean"]))
        lines.append(
            "- Hardest object to detect: **%s** (%.3f detection performance, "
            "%d shots)" % (
                hardest["object"],
                float(hardest["detection_performance_mean"]),
                int(hardest.get("shots") or 0)))
    if best["resource"]:
        lines.append("- Best resource efficiency: **%s** (%.3f)" % (
            best["resource"]["short"],
            mean_of(best["resource"], "resource_efficiency")))
    lines.append("- Best target-visibility accuracy: **%s** (%.1f%%)" % (
        best["visible"]["short"], 100 * mean_of(best["visible"], "visible")))
    if best["manual"]:
        lines.append(
            "- Best manual localisation accuracy from overlay labels: **%s** "
            "(%.1f%% of %d labelled shots)" % (
                best["manual"]["short"],
                100 * mean_of(best["manual"], "manual_accuracy"),
                best["manual"]["manual_accuracy"]["n"]))
    if best["distance"]:
        lines.append("- Lowest distance MAE: **%s** (%.3f m)" % (
            best["distance"]["short"],
            best["distance"]["distance_error"]["mean"]))
    if best["distance_rmse"]:
        lines.append("- Lowest distance RMSE: **%s** (%.3f m)" % (
            best["distance_rmse"]["short"],
            mean_of(best["distance_rmse"], "distance_rmse")))
    if best["bearing"]:
        lines.append("- Lowest bearing MAE: **%s** (%.2f°)" % (
            best["bearing"]["short"],
            best["bearing"]["bearing_error"]["mean"]))
    if best["bearing_rmse"]:
        lines.append("- Lowest bearing RMSE: **%s** (%.2f°)" % (
            best["bearing_rmse"]["short"],
            mean_of(best["bearing_rmse"], "bearing_rmse")))
    lines.extend([
        "- Fastest mean latency: **%s** (%.3f s)" % (
            best["latency"]["short"], mean_of(best["latency"], "latency")),
        "",
        "## Plots",
        "",
    ])
    for name, filename in images:
        lines.append("- [%s](%s)" % (name, filename))
    lines.extend([
        "",
        "The accuracy-versus-latency plot uses numbered markers with a matching "
        "numbered legend so clustered configurations do not produce overlapping labels. "
        "Its y-axis is zoomed to the observed score range.",
        "The resource-usage-by-pipeline figure averages each configuration's "
        "mean CPU, RAM, and device-wide GPU utilization within its pipeline. "
        "Each axis is scaled to its observed maximum, capped at 100%: CPU is "
        "a share of total logical CPU capacity, RAM is a share of system "
        "memory, and GPU utilization is device-wide. Older CSVs with psutil "
        "per-core CPU percentages are scaled by the logical core count. "
        "Detector and depth "
        "service usage are stacked where both apply. Panels with no usable "
        "telemetry are labelled `no telemetry available`.",
        "The per-configuration resource chart shows the same CPU, RAM, and GPU "
        "utilization metrics for each matrix run, with each axis scaled to its "
        "observed maximum (capped at 100%). "
        "Detector and depth service CPU/RAM are stacked, GPU utilization is "
        "device-wide, and GPU process memory is omitted because no telemetry "
        "was recorded.",
        "The object-difficulty chart ranks detectable labels from hardest to "
        "easiest by detection performance with 95% confidence intervals; the "
        "right panel shows visibility, distance, and bearing success rates. "
        "Absent-target `none` captures are excluded because they are not objects "
        "to detect.",
    ])
    if any(config["manual_accuracy"]["n"] for config in configs):
        lines.extend([
            "Manual localisation accuracy is the share of shots where the "
            "overlay reviewer judged the detector's selected object correct. "
            "It comes from the per-model CSVs in the eval folder's `labels/` written "
            "by `scripts/review_vision_overlays.py`; a missing CSV leaves that "
            "configuration at `n/a`. This check is separate from the automated "
            "detection score because it also catches the right object measured "
            "the wrong way or a nearby distractor selected instead.",
            "The automated-vs-manual chart overlays both rates at the same "
            "position for each configuration. The two rates are independent "
            "checks, so neither bar length is a combined score; compare the "
            "bar lengths directly.",
        ])
    drilldown = drilldown or {}
    if drilldown:
        lines.extend([
            "",
            "## Scene and object drill-down",
            "",
            "- [Per-object × configuration](per_object_metrics.csv) · "
            "[JSON](per_object_metrics.json)",
            "- [Per-scene × configuration](per_scene_metrics.csv) · "
            "[JSON](per_scene_metrics.json)",
            "- [Per-scene × object × configuration](per_scene_object_metrics.csv) · "
            "[JSON](per_scene_object_metrics.json)",
            "- [Object summary across configurations](per_object_summary.csv)",
            "- [Scene summary across configurations](per_scene_summary.csv)",
            "",
            "### Per-object summary (all configurations)",
            "",
            "| Object | Shots | Score | Visibility | Distance MAE | Distance RMSE (95% CI) | Bearing MAE | Bearing RMSE (95% CI) |",
            "| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |",
        ])
        for record in sorted(drilldown["object_summary"],
                             key=lambda rec: rec.get("score_mean") or 0.0,
                             reverse=True):
            lines.append("| %s | %d | %.3f | %.1f%% | %.3f m | %.3f ± %.3f m | %.2f° | %.2f ± %.2f° |" % (
                record["object"], record["shots"],
                record.get("score_mean") or 0.0,
                100 * (record.get("visible_mean") or 0.0),
                record.get("distance_mae_m") or 0.0,
                record.get("distance_rmse_m") or 0.0,
                record.get("distance_rmse_ci95") or 0.0,
                record.get("bearing_mae_deg") or 0.0,
                record.get("bearing_rmse_deg") or 0.0,
                record.get("bearing_rmse_ci95") or 0.0))
        scenes = sorted(drilldown["scene_summary"],
                        key=lambda rec: rec.get("score_mean") or 0.0)
        lines.extend(["", "### Hardest and easiest scenes", ""])
        for label, subset in (("Hardest", scenes[:5]),
                              ("Easiest", list(reversed(scenes[-5:])))):
            lines.append("- %s scenes:" % label)
            for record in subset:
                lines.append("  - `%s`: score %.3f, visibility %.1f%%, %d shots" % (
                    record["scene"], record.get("score_mean") or 0.0,
                    100 * (record.get("visible_mean") or 0.0),
                    record["shots"]))
    lines.extend(pairwise_report_lines(pairwise or []))
    lines.extend(pairwise_ranking_report_lines(ranking or []))
    lines.extend(weighted_ranking_report_lines(weighted_ranking or {}))
    lines.extend([
        "",
        "## All configurations",
        "",
        "| Configuration | Overall | Detection performance | Efficiency | Visibility | Manual localisation | Distance MAE | Distance RMSE (95% CI) | Within distance | Bearing MAE | Bearing RMSE (95% CI) | Within bearing | Latency | Rows |",
        "| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |",
    ])
    for config in sorted(configs, key=lambda cfg: mean_of(cfg, "score"),
                         reverse=True):
        efficiency = config["resource_efficiency"]["mean"]
        manual = config["manual_accuracy"]["mean"]
        manual_text = ("n/a" if manual is None else
                       "%.1f%% (%d)" % (100 * manual,
                                        config["manual_accuracy"]["n"]))
        lines.append("| %s (`%s`) | %.3f ± %.3f | %.3f | %s | %.1f%% | %s | %.3f m | %.3f ± %.3f m | %.1f%% | %.2f° | %.2f ± %.2f° | %.1f%% | %.3f s | %d |" % (
            config["short"], config["run_key"],
            mean_of(config, "score"), config["score"]["ci95"],
            mean_of(config, "detection_score"),
            "n/a" if efficiency is None else "%.3f" % efficiency,
            100 * mean_of(config, "visible"),
            manual_text,
            config["distance_error"]["mean"] or 0.0,
            mean_of(config, "distance_rmse"),
            config["distance_rmse"]["ci95"],
            100 * mean_of(config, "distance_ok"),
            config["bearing_error"]["mean"] or 0.0,
            mean_of(config, "bearing_rmse"),
            config["bearing_rmse"]["ci95"],
            100 * mean_of(config, "bearing_ok"),
            mean_of(config, "latency"), config["rows"]))
    lines.extend([
        "",
        "## Scoring rubric",
        "",
        "### Detection score (per row)",
        "",
        "`llm_trials analyze` re-scores every row with the same rubric as "
        "`llm_trials score`. Defaults are a 0.25 m distance tolerance and a 5° "
        "bearing tolerance; `--tolerance` and `--bearing-tolerance` override "
        "them. Each applicable check is binary (0 or 1) and the row's detection "
        "`score` is their mean, rounded to three decimals. Blank checks are "
        "not applicable and are excluded rather than counted as failures.",
        "",
        "- `visible_correct` is always included once ground truth is present: "
        "the reported `target_visible` must equal `gt_target_visible`.",
        "- For an absent target (`gt_target_visible=false`), only "
        "`visible_correct` applies, plus `obstacle_correct` when "
        "`gt_obstacle_ahead` is filled. A correct non-detection scores 1.0 and "
        "a reported detection scores 0 for visibility. `vision_eval` forces "
        "captures labelled `none` to this case and clears their distance, "
        "offset, and bearing.",
        "- For a visible target, add `distance_within_tolerance` when both the "
        "answer and ground truth have distance (`abs(predicted - truth) <= "
        "tolerance`), `bearing_within_tolerance` when both have lateral "
        "bearing (`abs(predicted - truth) <= bearing tolerance`), and "
        "`obstacle_correct` when `gt_obstacle_ahead` is filled.",
        "- `distance_error_m` and `bearing_error_deg` are absolute errors. "
        "MAE and RMSE use only rows with a nonblank error; RMSE is the square "
        "root of the mean squared error over that same subset.",
        "",
        "### Resource efficiency and overall score",
        "",
        "Resource efficiency is one number per configuration, shared by all of "
        "that configuration's rows. It is the unweighted mean of the available "
        "low-is-better components: detector CPU average, detector RAM RSS peak, "
        "detector GPU process-memory peak, depth CPU average, depth RAM RSS "
        "peak, depth GPU process-memory peak, and device-wide GPU utilization "
        "average. Each component is min-max normalized across the configurations "
        "in this evaluation: the lowest usage scores 1.0, the highest 0.0, with "
        "linear interpolation between. Missing components are skipped; a run "
        "without any usable component has blank efficiency.",
        "",
        "The plotted/report `overall_score` uses manual localisation accuracy "
        "instead of the automated detection score: `overall_score = 0.65 × "
        "manual_accuracy + 0.35 × resource_efficiency`. If manual labels are "
        "missing for a row, that row falls back to the automated overall score; "
        "if efficiency is blank, it falls back to manual accuracy. The CSV "
        "`score` column remains the automated detection score from `vision_eval`, "
        "and `automated_overall_score` preserves the original automated "
        "accuracy+resource score for reference.",
        "",
        "### Statistical comparisons",
        "",
        "Vision rows are paired by `run_id` + `ask_id` (`run_id` + `prompt` for "
        "planning). Descriptive statistics use every nonblank numeric value "
        "for a model and metric; paired comparisons keep only matched IDs where "
        "both models have that metric. Differences are `model_a - model_b`. "
        "Confidence intervals are t-based at the requested level, paired "
        "t-tests are two-sided, p-values receive a Holm correction across all "
        "comparisons, `effect_dz` is Cohen's dz, and win/tie/loss counts use "
        "strictly positive, equal, and negative differences. The statistical "
        "`score` metric is detection-only; the report overall score uses manual "
        "accuracy when labels are available.",
        "",
        "The plot confidence intervals use a normal approximation "
        "(1.96 × SEM) over rows. RMSE error bars use the delta-method variance "
        "of the root mean squared error from the variance of the squared errors: "
        "`Var(RMSE) ≈ Var(mean squared error) / (4 × RMSE²)`; the same variance "
        "is written to the metrics CSV/JSON.",
        "",
    ])
    with open(path, "w") as handle:
        handle.write("\n".join(lines))


def _vision_data_dir(path):
    """Return the shared data/vision root containing ``path``, if any."""
    current = os.path.abspath(path)
    while True:
        parent = os.path.dirname(current)
        if (os.path.basename(current) == "vision"
                and os.path.basename(parent) == "data"):
            return current
        if parent == current:
            break
        current = parent
    return os.path.dirname(os.path.abspath(path).rstrip(os.sep))


def _find_eval_dir(captures_dir, pilot, explicit=None):
    """Resolve the per-invocation directory holding a completed matrix."""
    if explicit:
        return os.path.abspath(os.path.expanduser(explicit))
    summary = "vision_eval_all_summary.json"
    if os.path.isfile(os.path.join(captures_dir, summary)):
        return captures_dir
    data_dir = _vision_data_dir(captures_dir)
    pattern = "pilot_vision_eval_*" if pilot else "vision_eval_*"
    candidates = [
        path for path in glob.glob(os.path.join(data_dir, pattern))
        if os.path.isdir(path)
        and os.path.isfile(os.path.join(path, summary))]
    if candidates:
        return max(candidates, key=os.path.getmtime)
    for directory in (data_dir, captures_dir):
        if os.path.isfile(os.path.join(directory, summary)):
            return directory
    raise SystemExit(
        "No vision_eval_all_summary.json found under %s or %s"
        % (data_dir, captures_dir))


# ---------------------------------------------------------------------------
# Weighted pairwise ranking
# ---------------------------------------------------------------------------
RANK_DEFAULT_WEIGHTS = {
    "metrics": {
        "bearing_rmse_penalized": 5,
        "distance_rmse_penalized": 6,
        "bearing_mae_penalized": 4,
        "distance_mae_penalized": 5,
        "latency": 2,
        "efficiency": 1,
    },
    "penalties": {"distance_m": 2.0, "bearing_deg": 20.0},
    "efficiency_components": {
        "detector_cpu_percent_avg": 2,
        "depth_cpu_percent_avg": 2,
        "detector_ram_rss_mb_peak": 2,
        "depth_ram_rss_mb_peak": 2,
        "detector_gpu_utilization_percent_avg": 1,
    },
}

# name -> (description, higher_is_better, is_binary)
RANK_METRICS = {
    "distance_mae": ("mean absolute distance error (m); misses count as error = true distance", False, False),
    "distance_rmse": ("distance RMSE (tested via squared error); misses included", False, False),
    "bearing_mae": ("mean absolute bearing error (deg); misses included", False, False),
    "bearing_rmse": ("bearing RMSE (tested via squared error); misses included", False, False),
    "manual_accuracy": ("overlay reviewer judged the selected object correct", True, True),
    "detection_score": ("vision_eval score = mean of visible, distance-hit, bearing-hit, obstacle checks (redundant with those metrics; off by default)", True, False),
    "latency": ("seconds per shot", False, False),
    "efficiency": ("resource efficiency (min-max over configs, config-level, no test)", True, False),
    "visible_accuracy": ("reported target_visible == ground truth", True, True),
    "recall": ("target reported visible when it really is (visible-target shots only)", True, True),
    "false_positive_rate": ("target reported when absent (only 3 'none' shots - very low power)", False, True),
    "distance_hit": ("distance within 0.25 m tolerance (misses count as failures)", True, True),
    "bearing_hit": ("bearing within 5 deg tolerance (misses on centred scenes count as hits!)", True, True),
    "lateral_offset_mae": ("mean absolute lateral offset error (m); misses included", False, False),
    "distance_mae_detected": ("distance MAE only on shots where target was reported", False, False),
    "distance_rmse_detected": ("distance RMSE only on shots where target was reported", False, False),
    "bearing_mae_detected": ("bearing MAE only on shots where target was reported", False, False),
    "bearing_rmse_detected": ("bearing RMSE only on shots where target was reported", False, False),
    "lateral_offset_mae_detected": ("lateral offset MAE only on reported shots", False, False),
    "distance_mae_correct": ("distance MAE only on shots the reviewer judged correct", False, False),
    "distance_rmse_correct": ("distance RMSE only on shots judged correct", False, False),
    "bearing_mae_correct": ("bearing MAE only on shots judged correct", False, False),
    "bearing_rmse_correct": ("bearing RMSE only on shots judged correct", False, False),
    "lateral_offset_mae_correct": ("lateral offset MAE only on shots judged correct", False, False),
    "distance_hit_correct": ("distance within tolerance, on shots judged correct", True, True),
    "success_distance": ("shot is correct AND distance within tolerance (all shots)", True, True),
    "success_bearing": ("shot is correct AND bearing within tolerance (all shots)", True, True),
    "success_both": ("shot is correct AND distance AND bearing within tolerance (all shots)", True, True),
    "distance_mae_penalized": ("distance abs error if correct, else the distance penalty (all shots)", False, False),
    "distance_rmse_penalized": ("distance RMSE; incorrect shots get the distance penalty (all shots)", False, False),
    "bearing_mae_penalized": ("bearing abs error if correct, else the bearing penalty (all shots)", False, False),
    "bearing_rmse_penalized": ("bearing RMSE; incorrect shots get the bearing penalty (all shots)", False, False),
    "bearing_hit_correct": ("bearing within tolerance, on shots judged correct", True, True),
    "distance_hit_detected": ("distance within tolerance, given a reported target", True, True),
    "bearing_hit_detected": ("bearing within tolerance, given a reported target", True, True),
}

RANK_OBJECTS = ["green_and_blue_ball", "white_bottle", "black_bottle", "drinking_glass"]
RANK_SUBSETS = ["occluded", "unoccluded", "near", "mid", "far", "offaxis", "onaxis"] + RANK_OBJECTS
RANK_PRETTY_DET = {"grounding_dino": "Grounding DINO", "yolo_world": "YOLO-World", "yoloe_26": "YOLOE-26"}
RANK_PRETTY_DEPTH = {"fast_foundation_stereo": "FastFoundation", "lite_any_stereo": "LiteAnyStereo",
                     "rt_igevpp": "RT-IGEVPP"}
RANK_SCENE_RE = re.compile(r"^(?P<obj>.+?)_d(?P<d>[0-9p]+)_o(?P<s>[pm])(?P<o>[0-9p]+)(?P<rest>.*)$")

_RANK_DEPS = None


def _rank_deps():
    """Import pandas/numpy/scipy lazily so plotting works without them."""
    global _RANK_DEPS
    if _RANK_DEPS is None:
        import numpy as np
        import pandas as pd
        from scipy import stats
        _RANK_DEPS = (np, pd, stats)
    return _RANK_DEPS


def rank_num(value):
    return float(value.replace("p", "."))


def rank_pretty(key):
    parts = key.split("__")
    if parts[0] == "triangulation":
        return "T · %s" % RANK_PRETTY_DET.get(parts[1], parts[1])
    return "S · %s + %s" % (
        RANK_PRETTY_DET.get(parts[1], parts[1]),
        RANK_PRETTY_DEPTH.get(parts[2], parts[2]))


def rank_find_run_dir(root, run_dir=None):
    if run_dir:
        return os.path.abspath(run_dir)
    candidates = sorted(
        path for path in glob.glob(os.path.join(root, "vision_eval_*"))
        if os.path.isdir(path))
    if not candidates:
        raise SystemExit("No vision_eval_* folder found under %s" % root)
    return candidates[-1]


def rank_load_trials(run_dir, labels_dir=None):
    np, pd, _ = _rank_deps()
    frames = []
    for path in sorted(glob.glob(os.path.join(
            run_dir, "vision_eval_*_trials.csv"))):
        if path.endswith("all_trials.csv"):
            continue
        key = os.path.basename(path)[len("vision_eval_"):-len("_trials.csv")]
        frame = pd.read_csv(path)
        frame["cfg"] = key
        frames.append(frame)
    if not frames:
        raise SystemExit("No per-config *_trials.csv files found")
    trials = pd.concat(frames, ignore_index=True)
    trials["scene"] = trials["ask_id"].str.replace(
        r"_shot_\d+$", "", regex=True)
    trials["shot"] = trials["ask_id"].str.extract(r"(shot_\d+)$")[0]

    labels_dir = labels_dir or os.path.join(run_dir, "labels")
    labelled = []
    for path in glob.glob(os.path.join(labels_dir, "*__*.csv")):
        key = os.path.basename(path)[:-4]
        frame = pd.read_csv(path)
        frame = frame[frame["image"] == (
            "pair" if key.startswith("triangulation") else "left")].copy()
        frame["cfg"] = key
        labelled.append(frame)
    if labelled:
        labels = pd.concat(labelled)
        labels["manual"] = (
            labels["correct"].str.lower() == "yes").astype(float)
        trials = trials.merge(
            labels[["cfg", "scenario", "shot", "manual"]],
            left_on=["cfg", "scene", "shot"],
            right_on=["cfg", "scenario", "shot"], how="left")
    else:
        trials["manual"] = np.nan
        print("warning: no label CSVs found in %s - manual metrics unavailable"
              % labels_dir, file=sys.stderr)

    features = trials["scene"].map(
        lambda scene: RANK_SCENE_RE.match(scene).groupdict()
        if RANK_SCENE_RE.match(scene) else {})
    frame = pd.DataFrame(list(features), index=trials.index)
    trials["obj"] = frame["obj"]
    trials["dist_true"] = frame["d"].map(rank_num)
    trials["offset"] = [
        (-1 if side == "m" else 1) * rank_num(offset)
        if isinstance(offset, str) else np.nan
        for side, offset in zip(frame["s"], frame["o"])]
    trials["occluded"] = frame["rest"].fillna("").str.contains("occ")
    return trials


def rank_shot_table(trials, pen_d=2.0, pen_b=20.0):
    """One column per per-shot metric (NaN where not applicable)."""
    gt_vis = trials["gt_target_visible"].astype(bool)
    reported = trials["target_visible"].astype(bool)
    detected = gt_vis & reported
    de, be = trials["distance_error_m"], trials["bearing_error_deg"]
    lo = (trials["center_offset_m"] - trials["gt_center_offset_m"]).abs()
    table = _rank_deps()[1].DataFrame(index=trials.index)
    table["distance_mae"], table["distance_rmse"] = de, de ** 2
    table["bearing_mae"], table["bearing_rmse"] = be, be ** 2
    table["manual_accuracy"] = trials["manual"]
    table["detection_score"] = trials["score"]
    table["latency"] = trials["latency_s"]
    table["visible_accuracy"] = trials["visible_correct"].astype(float)
    table["recall"] = reported.astype(float).where(gt_vis)
    table["false_positive_rate"] = reported.astype(float).where(~gt_vis)
    table["distance_hit"] = trials["distance_within_tolerance"].astype(float)
    table["bearing_hit"] = trials["bearing_within_tolerance"].astype(float)
    table["lateral_offset_mae"] = lo
    for name, series in (("distance_mae", de), ("bearing_mae", be),
                         ("lateral_offset_mae", lo)):
        table["%s_detected" % name] = series.where(detected)
    table["distance_rmse_detected"] = (de ** 2).where(detected)
    table["bearing_rmse_detected"] = (be ** 2).where(detected)
    correct = trials["manual"] == 1
    has_label = trials["manual"].notna()
    for name, series in (
            ("distance_mae", de), ("bearing_mae", be),
            ("lateral_offset_mae", lo), ("distance_rmse", de ** 2),
            ("bearing_rmse", be ** 2)):
        table["%s_correct" % name] = series.where(correct & has_label)
    ok = correct & has_label
    table["distance_mae_penalized"] = de.where(ok, pen_d).where(
        de.notna() & has_label)
    table["distance_rmse_penalized"] = (de.where(ok, pen_d) ** 2).where(
        de.notna() & has_label)
    table["bearing_mae_penalized"] = be.where(ok, pen_b).where(
        be.notna() & has_label)
    table["bearing_rmse_penalized"] = (be.where(ok, pen_b) ** 2).where(
        be.notna() & has_label)
    dh = trials["distance_within_tolerance"].astype(float)
    bh = trials["bearing_within_tolerance"].astype(float)
    table["success_distance"] = (ok.astype(float) * dh).where(
        dh.notna() & has_label)
    table["success_bearing"] = (ok.astype(float) * bh).where(
        bh.notna() & has_label)
    table["success_both"] = (ok.astype(float) * dh * bh).where(
        dh.notna() & bh.notna() & has_label)
    table["distance_hit_correct"] = trials[
        "distance_within_tolerance"].astype(float).where(correct & has_label)
    table["bearing_hit_correct"] = trials[
        "bearing_within_tolerance"].astype(float).where(correct & has_label)
    table["distance_hit_detected"] = trials[
        "distance_within_tolerance"].astype(float).where(detected)
    table["bearing_hit_detected"] = trials[
        "bearing_within_tolerance"].astype(float).where(detected)
    return table


def rank_subset_mask(trials, name):
    distance, offset = trials["dist_true"], trials["offset"]
    return {
        "occluded": trials["occluded"],
        "unoccluded": ~trials["occluded"],
        "near": distance <= 0.5,
        "mid": distance == 1.0,
        "far": distance >= 1.5,
        "offaxis": offset.abs() > 0,
        "onaxis": offset == 0,
    }.get(name, trials["obj"] == name)


def rank_holm(p_values):
    np = _rank_deps()[0]
    values = np.asarray(p_values, float)
    order = np.argsort(values)
    count = len(values)
    adjusted = np.empty(count)
    running = 0.0
    for index, position in enumerate(order):
        running = max(running, (count - index) * values[position])
        adjusted[position] = min(1.0, running)
    return adjusted


def rank_pairwise_rates(wide, scenes, higher_better, binary, alpha, cluster,
                        binary_test):
    """Return (per-config rate, number of significant pairs, median n)."""
    _, pd, stats = _rank_deps()
    configs = list(wide.columns)
    rows, sizes = [], []
    for a, b in itertools.combinations(configs, 2):
        sample = wide[[a, b]].dropna()
        sizes.append(len(sample))
        if len(sample) < 3:
            rows.append((a, b, 0.0, 1.0))
            continue
        differences = sample[a] - sample[b]
        if binary and binary_test == "mcnemar":
            only_a = int(((sample[a] == 1) & (sample[b] == 0)).sum())
            only_b = int(((sample[a] == 0) & (sample[b] == 1)).sum())
            p_value = (1.0 if only_a + only_b == 0
                       else stats.binomtest(
                           only_a, only_a + only_b, 0.5).pvalue)
        else:
            if cluster:
                differences = differences.groupby(
                    scenes.reindex(differences.index)).mean()
            p_value = (1.0 if (len(differences) < 3
                               or differences.std(ddof=1) == 0)
                       else stats.ttest_1samp(differences, 0.0).pvalue)
        rows.append((a, b, float((sample[a] - sample[b]).mean()),
                     float(p_value)))
    frame = pd.DataFrame(rows, columns=["a", "b", "diff", "p"])
    frame["sig"] = rank_holm(frame["p"]) < alpha
    wins = dict.fromkeys(configs, 0.0)
    losses = dict.fromkeys(configs, 0.0)
    for _, row in frame[frame["sig"]].iterrows():
        a_wins = (row["diff"] > 0) == higher_better
        winner, loser = ((row["a"], row["b"]) if a_wins
                         else (row["b"], row["a"]))
        wins[winner] += 1
        losses[loser] += 1
    n = len(configs) - 1
    # Non-significant pairs are half a win for each side.
    rates = pd.Series(
        {cfg: (wins[cfg] + 0.5 * (n - wins[cfg] - losses[cfg])) / n
         for cfg in configs})
    median_n = int(_rank_deps()[0].median(sizes)) if sizes else 0
    return rates, int(frame["sig"].sum()), median_n


def rank_efficiency_values(trials, component_weights):
    np, pd, _ = _rank_deps()
    columns = [name for name, weight in component_weights.items()
               if weight > 0 and name in trials.columns]
    raw = trials.groupby("cfg")[columns].mean()
    normalized = pd.DataFrame({
        name: 1 - (raw[name] - raw[name].min()) / (
            raw[name].max() - raw[name].min())
        if raw[name].notna().any() and raw[name].max() != raw[name].min()
        else np.nan
        for name in columns})
    weights = pd.Series({name: component_weights[name] for name in columns})
    present = normalized.notna()
    return (normalized.fillna(0) * weights).sum(axis=1) / (
        present * weights).sum(axis=1)


def rank_deterministic_rates(values):
    configs = list(values.index)
    n = len(configs) - 1
    return _rank_deps()[1].Series({
        cfg: (sum(values[cfg] > values[other]
                  for other in configs if other != cfg)
              + 0.5 * sum(values[cfg] == values[other]
                          for other in configs if other != cfg)) / n
        for cfg in configs})


def rank_load_weights(path, overrides):
    weights = json.loads(json.dumps(RANK_DEFAULT_WEIGHTS))
    if path:
        with open(path) as handle:
            user = json.load(handle)
        weights["metrics"] = user.get("metrics", {})
        if "efficiency_components" in user:
            weights["efficiency_components"] = user["efficiency_components"]
        if "penalties" in user:
            weights["penalties"].update(user["penalties"])
    for item in overrides:
        key, value = item.split("=")
        if key.startswith("eff:"):
            weights["efficiency_components"][key[4:]] = float(value)
        elif key.startswith("penalty:"):
            weights["penalties"][key[8:]] = float(value)
        else:
            weights["metrics"][key] = float(value)
    return weights


def rank_validate(weights):
    for key in weights["metrics"]:
        base = key.split("@")[0]
        if base not in RANK_METRICS:
            raise SystemExit("Unknown metric '%s'. Use --list-metrics." % key)
        if "@" in key and key.split("@")[1] not in RANK_SUBSETS:
            raise SystemExit("Unknown subset in '%s'. Subsets: %s"
                             % (key, ", ".join(RANK_SUBSETS)))
        if "@" in key and base == "efficiency":
            raise SystemExit(
                "efficiency is config-level and cannot take a subset")


def rank_compute_rates(trials, table, active, weights, alpha, cluster,
                       binary_test):
    """Compute per-metric rate vectors for every active metric name."""
    np, pd, _ = _rank_deps()
    rates, info = {}, {}
    scenes = trials["scene"]
    for name in active:
        base, _, subset = name.partition("@")
        if base == "efficiency":
            rates[name] = rank_deterministic_rates(
                rank_efficiency_values(trials, weights["efficiency_components"]))
            info[name] = "deterministic"
            continue
        column = table[base].copy()
        if subset:
            column = column.where(rank_subset_mask(trials, subset))
        long = pd.DataFrame({
            "cfg": trials["cfg"], "ask_id": trials["ask_id"], "v": column})
        wide = long.pivot_table(index="ask_id", columns="cfg", values="v",
                                aggfunc="first")
        if (wide.empty or len(wide.columns) < 2
                or wide.notna().sum().min() == 0):
            print("warning: no data for %s; skipped" % name, file=sys.stderr)
            continue
        scene_series = pd.Series(
            wide.index.str.replace(r"_shot_\d+$", "", regex=True),
            index=wide.index)
        _, higher_better, binary = RANK_METRICS[base]
        rate, n_significant, median_n = rank_pairwise_rates(
            wide, scene_series, higher_better, binary, alpha,
            cluster == "scene", binary_test)
        rates[name] = rate
        info[name] = "%d sig pairs (median %d shared shots/pair)" % (
            n_significant, median_n)
    return pd.DataFrame(rates), info


def rank_raw_table(trials, table, active, weights):
    np, pd, _ = _rank_deps()
    output = {}
    for name in active:
        base, _, subset = name.partition("@")
        if base == "efficiency":
            output[name] = rank_efficiency_values(
                trials, weights["efficiency_components"])
            continue
        column = table[base]
        if subset:
            column = column.where(rank_subset_mask(trials, subset))
        grouped = column.groupby(trials["cfg"])
        output[name] = (np.sqrt(grouped.mean()) if "rmse" in base
                        else grouped.mean())
        if base.endswith("_correct") or base.endswith("_detected"):
            output[name + " (n)"] = column.notna().groupby(
                trials["cfg"]).sum()
    return pd.DataFrame(output)


def rank_score(rates, metrics):
    columns = [metric for metric in metrics
               if metric in rates.columns and metrics[metric] > 0]
    weights = _rank_deps()[1].Series({metric: metrics[metric]
                                      for metric in columns})
    return (rates[columns] * weights).sum(axis=1) / weights.sum(), columns


def run_native_ranking(root, run_dir=None, labels_dir=None, weights_path=None,
                       overrides=(), alpha=0.05, cluster="none",
                       binary_test="ttest", out_path=None, json_path=None,
                       raw=False, compare_path=None):
    """Rank configurations with weighted, Holm-corrected pairwise tests.

    Returns ``(payload, console_text)``. ``payload`` is the same structure
    written to the ranking JSON output.
    """
    _, pd, _ = _rank_deps()
    weights_source = weights_path
    if not weights_source:
        candidate = os.path.join(root, "weights.json")
        if os.path.isfile(candidate):
            weights_source = candidate
    weights = rank_load_weights(weights_source, overrides)
    rank_validate(weights)
    run_dir = rank_find_run_dir(root, run_dir)
    trials = rank_load_trials(run_dir, labels_dir)
    table = rank_shot_table(
        trials, weights["penalties"]["distance_m"],
        weights["penalties"]["bearing_deg"])

    compare_weights = None
    if compare_path:
        compare_weights = rank_load_weights(compare_path, [])
        rank_validate(compare_weights)
    active = sorted({
        key for item in ([weights] + ([compare_weights]
                                      if compare_weights else []))
        for key, value in item["metrics"].items() if value > 0})
    rates, info = rank_compute_rates(
        trials, table, active, weights, alpha, cluster, binary_test)
    if (compare_weights is not None
            and compare_weights["efficiency_components"]
            != weights["efficiency_components"]):
        print("note: --compare uses the efficiency component weights of the "
              "first weights set", file=sys.stderr)

    final, used = rank_score(rates, weights["metrics"])
    output = pd.DataFrame({
        "config": [rank_pretty(cfg) for cfg in final.index],
        "score": final.values}, index=final.index)
    output.insert(0, "run_key", final.index)
    output = pd.concat([output, rates[used].add_suffix(" rate")], axis=1)
    output["rank"] = output["score"].rank(
        ascending=False, method="min").astype(int)
    output = output.sort_values("score", ascending=False)

    lines = [
        "run: %s   shots/config: %d   test: paired t%s, Holm, alpha=%g"
        % (os.path.basename(run_dir),
           int(trials.groupby("cfg").size().iloc[0]),
           " (scene-clustered)" if cluster == "scene" else "", alpha)]
    total = sum(weights["metrics"][metric] for metric in used)
    lines.append(
        "weights (normalised %): " + ", ".join(
            "%s=%g (%d%%)" % (metric, weights["metrics"][metric],
                              round(100 * weights["metrics"][metric] / total))
            for metric in sorted(used,
                                 key=lambda name: -weights["metrics"][name])))
    display = output.copy()
    display["score"] = (display["score"] * 100).round(1).astype(str) + "%"
    for column in display.columns:
        if column.endswith(" rate"):
            display[column] = display[column].round(2)
    lines.append("")
    lines.append(display[["rank", "config", "score"]
                         + [column for column in display.columns
                            if column.endswith(" rate")]].to_string(index=False))

    if compare_weights is not None:
        compare_final, _ = rank_score(rates, compare_weights["metrics"])
        rank_a = final.rank(ascending=False, method="min").astype(int)
        rank_b = compare_final.rank(ascending=False, method="min").astype(int)
        compare = pd.DataFrame({
            "config": [rank_pretty(cfg) for cfg in final.index],
            "rank_A": rank_a, "rank_B": rank_b,
            "score_A": (final * 100).round(1),
            "score_B": (compare_final * 100).round(1)})
        compare["change"] = compare["rank_A"] - compare["rank_B"]
        lines.append("")
        lines.append("weights A (--weights/default) vs B (--compare):")
        lines.append(compare.sort_values("rank_A").to_string(index=False))

    if raw:
        raw_values = rank_raw_table(trials, table, used, weights)
        raw_values.index = [rank_pretty(cfg) for cfg in raw_values.index]
        lines.append("")
        lines.append("raw metric values (RMSE columns are sqrt of mean "
                     "squared error):")
        lines.append(raw_values.round(3).to_string())

    out_path = out_path or os.path.join(root, "ranking.csv")
    output.to_csv(out_path, index=False)
    lines.append("")
    lines.append("saved %s" % out_path)

    records = []
    for run_key, row in output.iterrows():
        records.append({
            "run_key": run_key,
            "config": row["config"],
            "score": float(row["score"]),
            "rank": int(row["rank"]),
            "rates": {metric: float(row["%s rate" % metric])
                      for metric in used},
        })
    payload = {
        "generated_at": datetime.now().isoformat(timespec="seconds"),
        "run_dir": run_dir,
        "weights_path": weights_source,
        "weights": weights,
        "alpha": alpha,
        "cluster": cluster,
        "binary_test": binary_test,
        "metrics": list(used),
        "metric_info": info,
        "ranking": records,
    }
    if json_path:
        with open(json_path, "w") as handle:
            json.dump(payload, handle, indent=2)
        lines.append("saved %s" % json_path)
    lines.append("per-metric significant pairs:")
    lines.extend("  %s: %s" % (key, value) for key, value in info.items())
    return payload, "\n".join(lines)


def run_weighted_ranking(output_root, output_dir, weights_path, labels_dir=None,
                         overrides=(), alpha=0.05, cluster="none",
                         binary_test="ttest", root_csv_path=None):
    """Rank configurations for one completed eval directory.

    The weighted ranking needs pandas and scipy. When either is unavailable the
    rest of the plotting run still succeeds and a status file records why the
    ranking was skipped.
    """
    data_dir = _vision_data_dir(output_root)
    csv_path = os.path.join(output_dir, "weighted_ranking.csv")
    json_path = os.path.join(output_dir, "weighted_ranking.json")
    log_path = os.path.join(output_dir, "weighted_ranking_report.txt")

    def write_status(message):
        with open(log_path, "w") as handle:
            handle.write(message.rstrip() + "\n")

    missing = [name for name in ("pandas", "scipy")
               if importlib.util.find_spec(name) is None]
    if missing:
        message = ("weighted ranking skipped: missing %s. Install "
                   "scripts/requirements-vision-plots.txt to enable it."
                   % ", ".join(missing))
        write_status(message)
        print(message)
        return None
    try:
        payload, text = run_native_ranking(
            data_dir, run_dir=output_root, labels_dir=labels_dir,
            weights_path=weights_path, overrides=overrides, alpha=alpha,
            cluster=cluster, binary_test=binary_test, out_path=csv_path,
            json_path=json_path)
    except SystemExit as exc:
        write_status("weighted ranking skipped: %s" % exc)
        print("Weighted ranking skipped: %s" % exc)
        return None
    except Exception as exc:  # pragma: no cover - defensive status path
        write_status("weighted ranking failed: %s" % exc)
        print("Weighted ranking failed; see %s" % log_path)
        return None
    write_status(text)
    if root_csv_path:
        shutil.copyfile(csv_path, root_csv_path)
    payload["_outputs"] = {
        "csv": csv_path,
        "json": json_path,
        "log": log_path,
    }
    return payload


# ---------------------------------------------------------------------------
# Standalone manual-accuracy chart
# ---------------------------------------------------------------------------
ACCURACY_FALLBACK_COLORS = [
    "#2ca02c", "#d62728", "#8c564b", "#e377c2", "#7f7f7f", "#bcbd22",
    "#17becf"]


def accuracy_latest_eval_dir(root):
    candidates = sorted(path for path in Path(root).glob("vision_eval_*")
                        if path.is_dir())
    return candidates[-1] if candidates else None


def accuracy_read_model(csv_path):
    """Return ``(scenario, shot, is_yes)`` rows for one model's label CSV."""
    with Path(csv_path).open(newline="") as handle:
        rows = list(csv.DictReader(handle))
    if not rows:
        return []
    if "correct" not in rows[0]:
        raise SystemExit(
            "%s has no 'correct' column - is it a review_vision_overlays.py "
            "label file?" % csv_path)
    if any(row.get("image") == "pair" for row in rows):
        rows = [row for row in rows if row.get("image") == "pair"]
    return [(row["scenario"], row["shot"],
             row["correct"].strip().lower() == "yes")
            for row in rows
            if row["correct"].strip().lower() in ("yes", "no")]


def accuracy_bootstrap_ci(yes, n, rng, n_boot, confidence):
    """Percentile bootstrap interval for a proportion."""
    p = yes / n
    draws = rng.binomial(n, p, size=n_boot) / n
    lo, hi = np.percentile(
        draws, [100 * (1 - confidence) / 2, 100 * (1 + confidence) / 2])
    return float(lo), float(hi)


def accuracy_wilson_ci(yes, n, confidence):
    z = NormalDist().inv_cdf(0.5 + confidence / 2)
    p = yes / n
    denominator = 1 + z * z / n
    centre = (p + z * z / (2 * n)) / denominator
    half = z * np.sqrt(
        p * (1 - p) / n + z * z / (4 * n * n)) / denominator
    return float(centre - half), float(centre + half)


def accuracy_describe_model(model):
    parts = model.split("__")
    method = parts[0]
    detector = DETECTOR_LABELS.get(
        parts[1], parts[1].replace("_", " ").title()) if len(parts) > 1 else model
    letter = {"stereo-net": "S", "triangulation": "T"}.get(
        method, method[:1].upper())
    if len(parts) > 2:
        depth = DEPTH_LABELS.get(
            parts[2], parts[2].replace("_", " ").title())
        main = "%s · %s + %s" % (letter, detector, depth)
    else:
        main = "%s · %s" % (letter, detector)
    return detector, main, " / ".join(parts)


def plot_manual_accuracy_chart(labels_dir, output, title, xlabel,
                               ci="bootstrap", confidence=0.95,
                               n_boot=10000, seed=None, dpi=150):
    """Write the standalone manual-accuracy bar chart and return its rows."""
    folder = Path(labels_dir)
    if not folder.is_dir():
        raise SystemExit("Not a folder: %s" % folder)
    files = sorted(path for path in folder.glob("*.csv")
                   if not path.name.startswith("summary"))
    if not files:
        raise SystemExit("No label CSVs found in %s" % folder)

    seed = seed if seed is not None else secrets.randbits(32)
    rng = np.random.default_rng(seed)
    configs = []
    shots = set()
    for path in files:
        rows = accuracy_read_model(path)
        if not rows:
            print("Skipping %s: no yes/no rows" % path.name)
            continue
        n, yes = len(rows), sum(row[2] for row in rows)
        shots.update((row[0], row[1]) for row in rows)
        if ci == "bootstrap":
            lo, hi = accuracy_bootstrap_ci(
                yes, n, rng, n_boot, confidence)
        else:
            lo, hi = accuracy_wilson_ci(yes, n, confidence)
        detector, main_label, sub_label = accuracy_describe_model(path.stem)
        configs.append({
            "model": path.stem, "detector": detector,
            "label": "%s\n%s" % (main_label, sub_label),
            "n": n, "yes": yes, "p": yes / n, "lo": lo, "hi": hi})
    if not configs:
        raise SystemExit("Nothing to plot.")

    configs.sort(key=lambda item: (-item["p"], item["model"]))
    ns = [item["n"] for item in configs]
    rows_text = ("%d" % ns[0] if min(ns) == max(ns)
                 else "%d–%d" % (min(ns), max(ns)))

    colors = dict(DETECTOR_COLORS)
    extra = iter(ACCURACY_FALLBACK_COLORS)
    for item in configs:
        colors.setdefault(item["detector"], next(extra, "#999999"))

    plt.rcParams["font.family"] = "DejaVu Sans"
    n_bars = len(configs)
    fig, ax = plt.subplots(figsize=(16.3, 10))
    fig.subplots_adjust(left=0.34, right=0.944, top=0.869, bottom=0.093)

    ys = np.arange(n_bars)
    ps = np.array([item["p"] for item in configs])
    los = np.array([item["lo"] for item in configs])
    his = np.array([item["hi"] for item in configs])

    ax.barh(ys, ps, height=0.68,
            color=[colors[item["detector"]] for item in configs],
            alpha=0.9, zorder=3)
    ax.errorbar(ps, ys, xerr=[ps - los, his - ps], fmt="none",
                ecolor="#222222", elinewidth=1.4, capsize=4.5,
                capthick=1.4, zorder=4)
    for y, p, hi in zip(ys, ps, his):
        ax.text(hi + 0.009, y, "%.1f%%" % (p * 100), va="center", ha="left",
                fontsize=13, color="#222222", zorder=5)

    ax.set_ylim(n_bars - 0.35, -0.65)
    ax.set_xlim(0, min(1.0, float(his.max()) + 0.08))
    ax.set_yticks(ys)
    ax.set_yticklabels([item["label"] for item in configs], fontsize=13,
                       color="#222222", linespacing=1.25)
    ax.tick_params(axis="y", length=0, pad=8)
    ax.tick_params(axis="x", length=4, labelsize=14, colors="#555555",
                   color="#bbbbbb")
    ax.xaxis.set_major_formatter(
        plt.FuncFormatter(lambda value, _: "%.1f%%" % (value * 100)))
    ax.grid(True, color="#e9e9e9", linewidth=1.0, zorder=0)
    ax.set_axisbelow(True)
    for side in ("top", "right", "left"):
        ax.spines[side].set_visible(False)
    ax.spines["bottom"].set_color("#bbbbbb")
    ax.set_xlabel(xlabel, fontsize=14, color="#444444", labelpad=8)

    seen = list(dict.fromkeys(item["detector"] for item in configs))
    order = [detector for detector in colors if detector in seen]
    ax.legend(handles=[Patch(facecolor=colors[detector], alpha=0.9,
                             label=detector) for detector in order],
              loc="lower center", bbox_to_anchor=(0.5, 1.004),
              ncol=len(order), frameon=False, fontsize=14, handlelength=1.8,
              handleheight=0.9, columnspacing=2.2)

    fig.text(0.5, 0.973, title, ha="center", va="center", fontsize=26,
             fontweight="bold", color="#222222")
    ci_text = "%d%% %s CI" % (round(confidence * 100), ci)
    seed_text = " · seed %d" % seed if ci == "bootstrap" else ""
    fig.text(0.055, 0.943,
             "labels: %s%s · %d shots · %s rows/config · %s · created %s"
             % (folder.name, seed_text, len(shots), rows_text, ci_text,
                datetime.now().isoformat(timespec="seconds")),
             ha="left", va="center", fontsize=13, color="#777777")

    Path(output).parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(output, dpi=dpi, facecolor="white")
    plt.close(fig)
    print("Wrote %s  (%d configurations, %s%s)"
          % (output, n_bars, ci_text,
             ", seed %d" % seed if ci == "bootstrap" else ""))
    for item in configs:
        print("  %5.1f%%  [%5.1f, %5.1f]  %3d/%-3d  %s" % (
            item["p"] * 100, item["lo"] * 100, item["hi"] * 100,
            item["yes"], item["n"], item["model"]))
    return configs


def _print_metric_catalogue():
    print("%-32s %-6s description" % ("metric", "dir"))
    for key, (description, higher_better, _) in RANK_METRICS.items():
        print("%-32s %-6s %s" % (
            key, "higher" if higher_better else "lower", description))
    print("\nsubsets (append as metric@subset): %s" % ", ".join(RANK_SUBSETS))
    print("efficiency components: any detector_*/depth_* numeric column in "
          "the trials CSVs, e.g.")
    print("  %s" % ", ".join(RANK_DEFAULT_WEIGHTS["efficiency_components"]))


def _resolve_labels_dir(root, explicit):
    if explicit:
        return os.path.abspath(os.path.expanduser(explicit))
    newest = accuracy_latest_eval_dir(root)
    if newest is not None and (newest / "labels").is_dir():
        return os.path.abspath(os.path.expanduser(str(newest / "labels")))
    fallback = os.path.join(root, "labels")
    return fallback if os.path.isdir(fallback) else None


def main(argv=None):
    repo_root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    default_data_dir = os.path.join(repo_root, "data", "vision")
    parser = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument(
        "--mode", choices=["all", "eval", "rank", "accuracy"], default="all",
        help="what to produce: all = eval plots + ranking + accuracy chart "
             "(default)")
    parser.add_argument(
        "--root", default=None,
        help="folder containing vision_eval_* runs (default: data/vision)")
    parser.add_argument(
        "--captures-dir",
        default=os.path.join(repo_root, "data", "vision", "captures"),
        help="capture directory; the newest matching eval folder is used")
    parser.add_argument(
        "--eval-dir", default=None,
        help="specific vision_eval_<timestamp>_seed_<seed> directory to plot")
    parser.add_argument(
        "--pilot", action="store_true",
        help="select pilot_vision_eval_* folders (auto-detected for pilot captures)")
    parser.add_argument(
        "--output-dir", default=None,
        help="plot output directory (default: <eval-dir>/vision_eval_plots)")
    parser.add_argument(
        "--labels-dir", default=None,
        help="folder of per-model overlay-review CSVs "
             "(default: <eval-dir>/labels)")
    parser.add_argument(
        "--no-labels", action="store_true",
        help="ignore manual overlay-review labels even if they exist")
    parser.add_argument(
        "--weights", default=None,
        help="weights JSON for the weighted ranking "
             "(default: <data/vision>/weights.json when present)")
    parser.add_argument(
        "--no-weighted-ranking", action="store_true",
        help="skip the weighted ranking and its outputs")
    parser.add_argument(
        "--set", action="append", default=[], metavar="NAME=WEIGHT",
        help="override one weight, e.g. --set latency=0 or "
             "--set eff:depth_cpu_percent_avg=3")
    parser.add_argument("--alpha", type=float, default=0.05)
    parser.add_argument(
        "--cluster", choices=["none", "scene"], default="none")
    parser.add_argument(
        "--binary-test", choices=["ttest", "mcnemar"], default="ttest")
    parser.add_argument(
        "--raw", action="store_true",
        help="rank mode: also print raw metric values per configuration")
    parser.add_argument(
        "--rank-out", default=None,
        help="rank mode CSV output (default: <root>/ranking.csv)")
    parser.add_argument(
        "--rank-json", default=None, help="rank mode optional JSON output")
    parser.add_argument(
        "--compare", default=None,
        help="rank mode: second weights JSON; print ranks under both")
    parser.add_argument(
        "--accuracy-output", default=None,
        help="accuracy chart output (default: <root>/accuracy.png)")
    parser.add_argument(
        "--accuracy-title", default="Detector accuracy by configuration")
    parser.add_argument(
        "--accuracy-xlabel", default="share of rows labelled correct")
    parser.add_argument(
        "--ci", choices=["bootstrap", "wilson"], default="bootstrap",
        help="accuracy chart interval type (default: bootstrap)")
    parser.add_argument(
        "--confidence", type=float, default=0.95,
        help="accuracy chart interval level (default: 0.95)")
    parser.add_argument(
        "--n-boot", type=int, default=10000,
        help="accuracy chart bootstrap resamples (default: 10000)")
    parser.add_argument(
        "--accuracy-seed", type=int, default=None,
        help="accuracy chart bootstrap seed (default: random, shown on chart)")
    parser.add_argument("--dpi", type=int, default=150)
    parser.add_argument("--list-metrics", action="store_true")
    parser.add_argument("--write-default-weights", metavar="FILE")
    args = parser.parse_args(argv)

    if args.write_default_weights:
        with open(args.write_default_weights, "w") as handle:
            json.dump(RANK_DEFAULT_WEIGHTS, handle, indent=2)
        print("wrote %s" % args.write_default_weights)
        return 0
    if args.list_metrics:
        _print_metric_catalogue()
        return 0

    root = (os.path.abspath(os.path.expanduser(args.root))
            if args.root else default_data_dir)

    if args.mode == "rank":
        labels_dir = (os.path.join(root, "__no_labels__")
                      if args.no_labels
                      else _resolve_labels_dir(root, args.labels_dir))
        _, text = run_native_ranking(
            root, run_dir=args.eval_dir, labels_dir=labels_dir,
            weights_path=(os.path.abspath(os.path.expanduser(args.weights))
                          if args.weights else None),
            overrides=args.set, alpha=args.alpha, cluster=args.cluster,
            binary_test=args.binary_test, out_path=args.rank_out,
            json_path=args.rank_json, raw=args.raw,
            compare_path=args.compare)
        print(text)
        return 0

    if args.mode == "accuracy":
        if args.no_labels:
            raise SystemExit("--no-labels cannot be used with --mode accuracy")
        labels_dir = _resolve_labels_dir(root, args.labels_dir)
        if not labels_dir:
            raise SystemExit("No labels directory found under %s" % root)
        plot_manual_accuracy_chart(
            labels_dir,
            args.accuracy_output or os.path.join(root, "accuracy.png"),
            args.accuracy_title, args.accuracy_xlabel, ci=args.ci,
            confidence=args.confidence, n_boot=args.n_boot,
            seed=args.accuracy_seed, dpi=args.dpi)
        return 0

    captures_dir = os.path.abspath(os.path.expanduser(args.captures_dir))
    pilot = args.pilot or "pilot_captures" in captures_dir.split(os.sep)
    output_root = _find_eval_dir(captures_dir, pilot, args.eval_dir)
    output_dir = os.path.abspath(os.path.expanduser(
        args.output_dir or os.path.join(output_root, "vision_eval_plots")))
    combined_path = os.path.join(output_root, "vision_eval_all_summary.json")
    with open(combined_path) as handle:
        combined = json.load(handle)
    run_keys = combined.get("run_keys") or []
    if not run_keys:
        raise SystemExit("No run_keys in %s" % combined_path)
    os.makedirs(output_dir, exist_ok=True)

    labels_dir = None
    if not args.no_labels:
        labels_dir = os.path.abspath(os.path.expanduser(
            args.labels_dir or os.path.join(output_root, "labels")))
        if not os.path.isdir(labels_dir):
            labels_dir = None

    data_dir = _vision_data_dir(output_root)
    weights_path = (os.path.abspath(os.path.expanduser(args.weights))
                    if args.weights else None)
    if weights_path is None:
        candidate = os.path.join(data_dir, "weights.json")
        if os.path.isfile(candidate):
            weights_path = candidate
    for name in ("weighted_ranking.csv", "weighted_ranking.json",
                 "weighted_ranking.png"):
        stale = os.path.join(output_dir, name)
        if os.path.exists(stale):
            os.remove(stale)
    weighted_ranking = None
    if args.no_weighted_ranking:
        pass
    elif args.no_labels:
        message = ("weighted ranking skipped: --no-labels was set; the default "
                   "weights use the manual overlay labels")
        with open(os.path.join(
                output_dir, "weighted_ranking_report.txt"), "w") as handle:
            handle.write(message + "\n")
        print(message)
    else:
        weighted_ranking = run_weighted_ranking(
            output_root, output_dir, weights_path, labels_dir=labels_dir,
            overrides=args.set, alpha=args.alpha, cluster=args.cluster,
            binary_test=args.binary_test,
            root_csv_path=(os.path.join(data_dir, "ranking.csv")
                           if args.mode == "all" else None))

    run_rows = {}
    for run_key in run_keys:
        run_rows[run_key] = read_trials(os.path.join(
            output_root, "vision_eval_%s_trials.csv" % run_key))
    configs = []
    for run_key in run_keys:
        labels = (read_label_map(os.path.join(labels_dir, "%s.csv" % run_key))
                  if labels_dir else None)
        config = read_config(output_root, run_key, rows=run_rows[run_key],
                             labels=labels)
        annotate_rows(run_rows[run_key], config)
        configs.append(config)
    all_rows = [row for rows in run_rows.values() for row in rows]
    pairwise = build_pairwise_tests(run_rows, configs)
    ranking = build_pairwise_ranking(pairwise, configs)

    context_fields = ("run_key", "config", "pipeline", "detector", "depth",
                      "model")
    object_metrics = group_records(
        all_rows, ("object", "config"), context_fields)
    scene_metrics = group_records(
        all_rows, ("scene", "config"), context_fields)
    scene_object_metrics = group_records(
        all_rows, ("scene", "object", "object_instance", "config"),
        context_fields)
    object_summary = group_records(all_rows, ("object",))
    scene_summary = group_records(all_rows, ("scene",))
    drilldown = {
        "object_metrics": object_metrics,
        "scene_metrics": scene_metrics,
        "scene_object_metrics": scene_object_metrics,
        "object_summary": object_summary,
        "scene_summary": scene_summary,
    }

    subtitle = "captures: %s · seed %s · %d shots · %d rows/config · created %s" % (
        os.path.basename(captures_dir.rstrip(os.sep)),
        combined.get("shuffle_seed", "?"),
        combined.get("shots", 0),
        configs[0]["rows"],
        combined.get("created_at", "?"))

    images = [
        ("Mean overall score (manual + resource)", "mean_score.png"),
        ("Detection performance", "detection_score.png"),
        ("Resource efficiency", "resource_efficiency.png"),
        ("Mean resource usage by pipeline", "resource_usage_by_pipeline.png"),
        ("Resource usage by pipeline configuration",
         "resource_usage_by_config.png"),
        ("Target-visibility accuracy", "visible_accuracy.png"),
        ("Distance MAE", "distance_mae.png"),
        ("Distance RMSE", "distance_rmse.png"),
        ("Bearing MAE", "bearing_mae.png"),
        ("Bearing RMSE", "bearing_rmse.png"),
        ("Mean latency", "latency.png"),
        ("Within-tolerance rates", "tolerance_rates.png"),
        ("Accuracy versus latency", "accuracy_vs_latency.png"),
        ("Stereo-net detector × depth matrix", "stereo_net_heatmaps.png"),
        ("Most difficult objects to detect", "object_difficulty.png"),
        ("Per-object statistics by configuration", "per_object_heatmaps.png"),
        ("Per-scene score heatmap", "per_scene_score_heatmap.png"),
        ("Scene difficulty across configurations", "scene_difficulty.png"),
    ]
    has_manual = any(config["manual_accuracy"]["n"] for config in configs)
    if has_manual:
        images.insert(3, ("Manual localisation accuracy", "manual_accuracy.png"))
        images.insert(4, ("Automated vs manual accuracy", "accuracy_stacked.png"))
    if pairwise:
        images.append(("Pairwise ranking", "pairwise_ranking.png"))
        images.append(("Significant-only pairwise ranking",
                       "pairwise_significant_ranking.png"))
        images.append(("Pairwise ranking by metric",
                       "pairwise_ranking_by_metric.png"))
        images.append(("Significant-only pairwise ranking by metric",
                       "pairwise_significant_ranking_by_metric.png"))
        images.append(("Pairwise paired-test effect panels",
                       "pairwise_effects.png"))
        images.append(("Pairwise significance summary",
                       "pairwise_significance_summary.png"))
    if weighted_ranking:
        images.append(("Weighted significant-only pairwise ranking",
                       "weighted_ranking.png"))
    for metric in PAIRWISE_METRICS:
        if any(record["metric"] == metric["key"] for record in pairwise):
            images.append(("Pairwise significance: %s" % metric["label"],
                           "significance_%s.png" % metric["key"]))
    plot_hbar(os.path.join(output_dir, "mean_score.png"), configs, "score",
              "Mean overall score by configuration",
              "0.65 × manual localisation accuracy + 0.35 × resource efficiency",
              subtitle, fmt=lambda value: value_text(value, 3), higher_better=True)
    plot_hbar(os.path.join(output_dir, "detection_score.png"), configs,
              "detection_score", "Detection performance by configuration",
              "mean score before resource weighting", subtitle,
              fmt=lambda value: value_text(value, 3), higher_better=True)
    plot_hbar(os.path.join(output_dir, "resource_efficiency.png"), configs,
              "resource_efficiency", "Resource efficiency by configuration",
              "1.0 = lowest CPU/RAM/GPU usage in the matrix", subtitle,
              fmt=lambda value: value_text(value, 3), higher_better=True)
    if has_manual:
        plot_hbar(
            os.path.join(output_dir, "manual_accuracy.png"), configs,
            "manual_accuracy", "Manual localisation accuracy by configuration",
            "share of labelled shots where the detector picked the right object",
            subtitle, fmt=lambda value: value_text(value, 3, percent=True),
            higher_better=True)
        plot_stacked_accuracy(
            os.path.join(output_dir, "accuracy_stacked.png"), configs, subtitle)
    plot_resource_usage_by_pipeline(
        os.path.join(output_dir, "resource_usage_by_pipeline.png"),
        configs, subtitle)
    plot_resource_usage_by_config(
        os.path.join(output_dir, "resource_usage_by_config.png"),
        configs, subtitle)
    plot_hbar(os.path.join(output_dir, "visible_accuracy.png"), configs,
              "visible", "Target-visibility accuracy by configuration",
              "share of rows with correct visibility", subtitle,
              fmt=lambda value: value_text(value, 3, percent=True),
              higher_better=True)
    plot_hbar(os.path.join(output_dir, "distance_mae.png"), configs,
              "distance_error", "Distance MAE by configuration",
              "mean absolute distance error (m); lower is better", subtitle,
              fmt=lambda value: value_text(value, 3), higher_better=False)
    plot_hbar(os.path.join(output_dir, "distance_rmse.png"), configs,
              "distance_rmse", "Distance RMSE by configuration",
              "root mean squared distance error (m, 95% CI); lower is better",
              subtitle, fmt=lambda value: value_text(value, 3),
              higher_better=False, show_error=True)
    plot_hbar(os.path.join(output_dir, "bearing_mae.png"), configs,
              "bearing_error", "Bearing MAE by configuration",
              "mean absolute bearing error (degrees); lower is better",
              subtitle, fmt=lambda value: value_text(value, 2),
              higher_better=False)
    plot_hbar(os.path.join(output_dir, "bearing_rmse.png"), configs,
              "bearing_rmse", "Bearing RMSE by configuration",
              "root mean squared bearing error (degrees, 95% CI); "
              "lower is better",
              subtitle, fmt=lambda value: value_text(value, 2),
              higher_better=False, show_error=True)
    plot_hbar(os.path.join(output_dir, "latency.png"), configs, "latency",
              "Mean latency by configuration", "seconds per scored object",
              subtitle, fmt=lambda value: value_text(value, 3),
              higher_better=False)
    plot_grouped_bars(os.path.join(output_dir, "tolerance_rates.png"),
                      configs, subtitle)
    plot_scatter(os.path.join(output_dir, "accuracy_vs_latency.png"),
                 configs, subtitle)
    plot_stereo_heatmaps(os.path.join(output_dir, "stereo_net_heatmaps.png"),
                         configs, subtitle)
    plot_object_difficulty(
        os.path.join(output_dir, "object_difficulty.png"),
        object_summary, subtitle)
    plot_object_heatmaps(os.path.join(output_dir, "per_object_heatmaps.png"),
                         object_metrics, object_summary, configs, subtitle)
    plot_scene_heatmap(os.path.join(output_dir, "per_scene_score_heatmap.png"),
                       scene_metrics, scene_summary, configs, subtitle)
    plot_scene_difficulty(os.path.join(output_dir, "scene_difficulty.png"),
                          scene_summary, subtitle)

    if pairwise:
        plot_pairwise_effects(
            os.path.join(output_dir, "pairwise_effects.png"),
            pairwise, subtitle)
        plot_pairwise_summary(
            os.path.join(output_dir, "pairwise_significance_summary.png"),
            pairwise, subtitle)
    if ranking:
        plot_pairwise_ranking(
            os.path.join(output_dir, "pairwise_ranking.png"),
            ranking, subtitle)
        plot_pairwise_ranking(
            os.path.join(output_dir, "pairwise_significant_ranking.png"),
            ranking, subtitle, significant=True)
        plot_pairwise_metric_ranking(
            os.path.join(output_dir, "pairwise_ranking_by_metric.png"),
            ranking, subtitle)
        plot_pairwise_metric_ranking(
            os.path.join(output_dir,
                         "pairwise_significant_ranking_by_metric.png"),
            ranking, subtitle, significant=True)
    if weighted_ranking:
        plot_weighted_ranking(
            os.path.join(output_dir, "weighted_ranking.png"),
            weighted_ranking, subtitle)
    for metric in PAIRWISE_METRICS:
        if any(record["metric"] == metric["key"] for record in pairwise):
            plot_significance_heatmap(
                os.path.join(output_dir, "significance_%s.png" % metric["key"]),
                configs, pairwise, metric["key"], subtitle)

    metrics_csv = "config_metrics.csv"
    write_metrics_table(os.path.join(output_dir, metrics_csv), configs)
    with open(os.path.join(output_dir, "config_metrics.json"), "w") as handle:
        json.dump({"generated_at": datetime.now().isoformat(timespec="seconds"),
                   "combined_summary": combined_path,
                   "subtitle": subtitle,
                   "configs": configs}, handle, indent=2)
    write_pairwise_table(os.path.join(output_dir, "pairwise_significance.csv"),
                         pairwise)
    write_records_json(
        os.path.join(output_dir, "pairwise_significance.json"), pairwise)
    write_pairwise_ranking_table(
        os.path.join(output_dir, "pairwise_ranking.csv"), ranking)
    write_records_json(
        os.path.join(output_dir, "pairwise_ranking.json"), ranking)
    drilldown_outputs = (
        ("per_object_metrics", object_metrics,
         ("object", "config", "run_key", "pipeline", "detector", "depth")),
        ("per_scene_metrics", scene_metrics,
         ("scene", "config", "run_key", "pipeline", "detector", "depth")),
        ("per_scene_object_metrics", scene_object_metrics,
         ("scene", "object", "object_instance", "config", "run_key",
          "pipeline", "detector", "depth")),
        ("per_object_summary", object_summary, ("object",)),
        ("per_scene_summary", scene_summary, ("scene",)),
    )
    for name, records, leading in drilldown_outputs:
        write_records_csv(os.path.join(output_dir, "%s.csv" % name),
                          records, leading)
        write_records_json(os.path.join(output_dir, "%s.json" % name), records)

    write_report(os.path.join(output_dir, "README.md"), configs, combined,
                 images, subtitle, drilldown=drilldown,
                 object_summary=object_summary, pairwise=pairwise,
                 ranking=ranking, weighted_ranking=weighted_ranking)

    print("Wrote %d matplotlib plots and metrics for %d configurations to %s"
          % (len(images), len(configs), output_dir))
    for _, filename in images:
        print("  %s" % filename)

    if args.mode == "all" and labels_dir:
        plot_manual_accuracy_chart(
            labels_dir,
            (os.path.abspath(os.path.expanduser(args.accuracy_output))
             if args.accuracy_output else os.path.join(data_dir, "accuracy.png")),
            args.accuracy_title, args.accuracy_xlabel, ci=args.ci,
            confidence=args.confidence, n_boot=args.n_boot,
            seed=args.accuracy_seed, dpi=args.dpi)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
