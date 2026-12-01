#!/usr/bin/env python3
"""Plot and tabulate every vision_eval pipeline configuration with matplotlib.

The evaluator writes one trial CSV and one summary manifest per matrix run plus
a combined manifest. This script reads those generated files and produces
comparison plots without contacting a host vision service.

Dependencies: see ``scripts/requirements-vision-plots.txt``.

Example::

    python3 scripts/plot_vision_eval.py \
        --captures-dir data/vision/captures

``vision_eval`` creates a fresh ``data/vision/vision_eval_<timestamp>_seed_<seed>``
directory for every invocation. This script uses the newest matching directory,
or an explicit ``--eval-dir``, and writes its plots inside that same directory.
Older outputs kept directly in the data or captures directory are still found.
"""

from __future__ import annotations

import argparse
import csv
import glob
import json
import math
import os
import re
from datetime import datetime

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
                "min": None, "max": None}
    mean = sum(finite) / len(finite)
    rmse = math.sqrt(sum(value * value for value in finite) / len(finite))
    if len(finite) > 1:
        variance = sum((value - mean) ** 2 for value in finite) / (
            len(finite) - 1)
        sem = math.sqrt(variance / len(finite))
        ci95 = 1.96 * sem
    else:
        ci95 = 0.0
    return {
        "n": len(finite),
        "mean": mean,
        "ci95": ci95,
        "rmse": rmse,
        "min": min(finite),
        "max": max(finite),
    }


def read_trials(path):
    with open(path, newline="") as handle:
        return list(csv.DictReader(handle))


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


def read_config(captures_dir, run_key, rows=None):
    summary_path = os.path.join(
        captures_dir, "vision_eval_%s_summary.json" % run_key)
    trials_path = os.path.join(
        captures_dir, "vision_eval_%s_trials.csv" % run_key)
    with open(summary_path) as handle:
        summary = json.load(handle)
    if rows is None:
        rows = read_trials(trials_path)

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

    columns = {
        "score": [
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
    }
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
    out["detector_ram_percent"] = _summary_ram_percent(summary, "detector")
    out["depth_ram_percent"] = _summary_ram_percent(summary, "depth")
    for source, target in (("distance_error", "distance_rmse"),
                           ("bearing_error", "bearing_rmse")):
        out[target] = {
            "n": out[source]["n"],
            "mean": out[source]["rmse"],
            "ci95": 0.0,
            "rmse": out[source]["rmse"],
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
    "distance_rmse_m", "distance_n",
    "bearing_ok_mean", "bearing_mae_deg", "bearing_mae_ci95",
    "bearing_rmse_deg", "bearing_n",
    "latency_s", "latency_ci95", "obstacle_mean",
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
    columns = {
        "score": [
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
    }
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
    result["distance_n"] = computed["distance_error"]["n"]
    result["bearing_mae_deg"] = computed["bearing_error"]["mean"]
    result["bearing_mae_ci95"] = computed["bearing_error"]["ci95"]
    result["bearing_rmse_deg"] = computed["bearing_error"]["rmse"]
    result["bearing_n"] = computed["bearing_error"]["n"]
    result["latency_s"] = computed["latency"]["mean"]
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
              higher_better=True):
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
        ax.text(min(mean + errors[index] + upper * 0.015, ax.get_xlim()[1]),
                index, fmt(mean), va="center", ha="left", fontsize=9)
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
        ("mean score", "score", True, lambda v: value_text(v, 3)),
        ("visible accuracy", "visible", True,
         lambda v: value_text(v, 3, percent=True)),
        ("distance MAE (m; lower is better)", "distance_error", False,
         lambda v: value_text(v, 3)),
        ("distance RMSE (m; lower is better)", "distance_rmse", False,
         lambda v: value_text(v, 3)),
        ("bearing MAE (deg; lower is better)", "bearing_error", False,
         lambda v: value_text(v, 2)),
        ("bearing RMSE (deg; lower is better)", "bearing_rmse", False,
         lambda v: value_text(v, 2)),
    )
    fig, axes = plt.subplots(
        len(panels), 1, figsize=(12, max(14, 2.8 * len(panels) + 1.2)))
    fig.subplots_adjust(left=0.16, right=0.95, top=0.90, bottom=0.07,
                        hspace=0.55)
    fig.suptitle("Stereo-net detector × depth matrix", fontsize=17,
                 fontweight="bold", y=0.985)
    fig.text(0.055, 0.950, subtitle, fontsize=9, color="#777777",
             ha="left", va="top")

    for ax, (title, key, higher_better, fmt) in zip(axes, panels):
        grid = []
        for detector in DETECTORS:
            row = []
            for depth in DEPTHS:
                config = lookup.get((detector, depth))
                value = config[key]["mean"] if config else None
                row.append(value if value is not None else float("nan"))
            grid.append(row)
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
                ax.text(col_index, row_index, text, ha="center", va="center",
                        fontsize=11, color="#111111")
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
        "detection_performance_mean", "detection_performance_ci95",
        "resource_efficiency_mean", "resource_efficiency_ci95",
        *RESOURCE_CSV_FIELDS,
        "visible_mean", "visible_ci95",
        "distance_ok_mean", "distance_mae_m", "distance_mae_ci95",
        "distance_rmse_m", "distance_n", "bearing_ok_mean", "bearing_mae_deg",
        "bearing_mae_ci95", "bearing_rmse_deg", "bearing_n",
        "latency_s", "latency_ci95",
        "obstacle_mean", "trials_csv", "summary_json",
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
                "distance_n": config["distance_error"]["n"],
                "bearing_ok_mean": "%.6f" % mean_of(config, "bearing_ok"),
                "bearing_mae_deg": "%.6f" % mean_of(config, "bearing_error"),
                "bearing_mae_ci95": "%.6f" % config["bearing_error"]["ci95"],
                "bearing_rmse_deg": "%.6f" % mean_of(config, "bearing_rmse"),
                "bearing_n": config["bearing_error"]["n"],
                "latency_s": "%.6f" % mean_of(config, "latency"),
                "latency_ci95": "%.6f" % config["latency"]["ci95"],
                "obstacle_mean": "%.6f" % mean_of(config, "obstacle"),
                "trials_csv": config["trials_csv"],
                "summary_json": config["summary_json"],
            })


def write_report(path, configs, combined, images, subtitle, drilldown=None,
                 object_summary=None):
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
        "- Best mean overall score (65%% accuracy + 35%% efficiency): **%s** (%.3f)" % (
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
            "| Object | Shots | Score | Visibility | Distance MAE | Distance RMSE | Bearing MAE | Bearing RMSE |",
            "| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |",
        ])
        for record in sorted(drilldown["object_summary"],
                             key=lambda rec: rec.get("score_mean") or 0.0,
                             reverse=True):
            lines.append("| %s | %d | %.3f | %.1f%% | %.3f m | %.3f m | %.2f° | %.2f° |" % (
                record["object"], record["shots"],
                record.get("score_mean") or 0.0,
                100 * (record.get("visible_mean") or 0.0),
                record.get("distance_mae_m") or 0.0,
                record.get("distance_rmse_m") or 0.0,
                record.get("bearing_mae_deg") or 0.0,
                record.get("bearing_rmse_deg") or 0.0))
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
    lines.extend([
        "",
        "## All configurations",
        "",
        "| Configuration | Overall | Detection performance | Efficiency | Visibility | Distance MAE | Distance RMSE | Within distance | Bearing MAE | Bearing RMSE | Within bearing | Latency | Rows |",
        "| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |",
    ])
    for config in sorted(configs, key=lambda cfg: mean_of(cfg, "score"),
                         reverse=True):
        efficiency = config["resource_efficiency"]["mean"]
        lines.append("| %s (`%s`) | %.3f ± %.3f | %.3f | %s | %.1f%% | %.3f m | %.3f m | %.1f%% | %.2f° | %.2f° | %.1f%% | %.3f s | %d |" % (
            config["short"], config["run_key"],
            mean_of(config, "score"), config["score"]["ci95"],
            mean_of(config, "detection_score"),
            "n/a" if efficiency is None else "%.3f" % efficiency,
            100 * mean_of(config, "visible"),
            config["distance_error"]["mean"] or 0.0,
            mean_of(config, "distance_rmse"),
            100 * mean_of(config, "distance_ok"),
            config["bearing_error"]["mean"] or 0.0,
            mean_of(config, "bearing_rmse"),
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
        "`overall_score = 0.65 × detection score + 0.35 × resource efficiency`. "
        "When efficiency is blank, `overall_score` falls back to the detection "
        "score. The CSV `score` column stays detection-only; `overall_score` is "
        "the resource-aware value. This report's `Overall` column comes from "
        "`overall_score` and its `Detection` column from `score`.",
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
        "`score` metric is detection-only, not resource-aware `overall_score`.",
        "",
        "The plot confidence intervals use a normal approximation "
        "(1.96 × SEM) over rows.",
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


def main(argv=None):
    repo_root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    parser = argparse.ArgumentParser(description=__doc__)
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
    args = parser.parse_args(argv)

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

    run_rows = {}
    for run_key in run_keys:
        run_rows[run_key] = read_trials(os.path.join(
            output_root, "vision_eval_%s_trials.csv" % run_key))
    configs = []
    for run_key in run_keys:
        config = read_config(output_root, run_key, rows=run_rows[run_key])
        annotate_rows(run_rows[run_key], config)
        configs.append(config)
    all_rows = [row for rows in run_rows.values() for row in rows]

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
        ("Mean overall score", "mean_score.png"),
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
    plot_hbar(os.path.join(output_dir, "mean_score.png"), configs, "score",
              "Mean overall score by configuration", "score (0–1)", subtitle,
              fmt=lambda value: value_text(value, 3), higher_better=True)
    plot_hbar(os.path.join(output_dir, "detection_score.png"), configs,
              "detection_score", "Detection performance by configuration",
              "mean score before resource weighting", subtitle,
              fmt=lambda value: value_text(value, 3), higher_better=True)
    plot_hbar(os.path.join(output_dir, "resource_efficiency.png"), configs,
              "resource_efficiency", "Resource efficiency by configuration",
              "1.0 = lowest CPU/RAM/GPU usage in the matrix", subtitle,
              fmt=lambda value: value_text(value, 3), higher_better=True)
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
              "root mean squared distance error (m); lower is better", subtitle,
              fmt=lambda value: value_text(value, 3), higher_better=False)
    plot_hbar(os.path.join(output_dir, "bearing_mae.png"), configs,
              "bearing_error", "Bearing MAE by configuration",
              "mean absolute bearing error (degrees); lower is better",
              subtitle, fmt=lambda value: value_text(value, 2),
              higher_better=False)
    plot_hbar(os.path.join(output_dir, "bearing_rmse.png"), configs,
              "bearing_rmse", "Bearing RMSE by configuration",
              "root mean squared bearing error (degrees); lower is better",
              subtitle, fmt=lambda value: value_text(value, 2),
              higher_better=False)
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

    metrics_csv = "config_metrics.csv"
    write_metrics_table(os.path.join(output_dir, metrics_csv), configs)
    with open(os.path.join(output_dir, "config_metrics.json"), "w") as handle:
        json.dump({"generated_at": datetime.now().isoformat(timespec="seconds"),
                   "combined_summary": combined_path,
                   "subtitle": subtitle,
                   "configs": configs}, handle, indent=2)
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
                 object_summary=object_summary)

    print("Wrote %d matplotlib plots and metrics for %d configurations to %s"
          % (len(images), len(configs), output_dir))
    for _, filename in images:
        print("  %s" % filename)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
