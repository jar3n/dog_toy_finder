"""Per-process CPU, RAM, and GPU sampler for host vision services.

Each HTTP service owns one torch/model process. This module samples that process
in the background so ``vision_eval`` can reset the counters before a matrix run
and read a summary afterward. CPU usage is normalized to 0–100% of total logical
CPU capacity, so one fully busy core on a 16-core host reads 6.25%. GPU process
memory comes from ``nvidia-smi``; GPU utilization is device-wide because NVIDIA
does not expose per-process percent utilization through the standard query API.
"""

import os
import subprocess
import threading
import time

try:
    import psutil
except ImportError:  # psutil is declared in requirements.txt; keep service up.
    psutil = None


def _mean(values):
    finite = [float(value) for value in values if value is not None]
    return sum(finite) / len(finite) if finite else None


def _peak(values):
    finite = [float(value) for value in values if value is not None]
    return max(finite) if finite else None


def _latest(values):
    for value in reversed(values):
        if value is not None:
            return float(value)
    return None


def _nvidia_smi(args):
    """Run nvidia-smi quietly and return stdout lines or None."""
    try:
        completed = subprocess.run(
            ["nvidia-smi"] + list(args), check=False, timeout=2.0,
            stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True)
    except (OSError, subprocess.SubprocessError):
        return None
    if completed.returncode != 0:
        return None
    return [line.strip() for line in completed.stdout.splitlines() if line.strip()]


class ProcessMetrics:
    """Rolling sampler for the current host service process."""

    def __init__(self, interval_s=1.0, gpu_interval_s=5.0):
        self.interval_s = float(interval_s)
        self.gpu_interval_s = float(gpu_interval_s)
        self.pid = os.getpid()
        self.cpu_count = (psutil.cpu_count(logical=True) if psutil else None) \
            or os.cpu_count() or 1
        self._process = psutil.Process(self.pid) if psutil else None
        self._lock = threading.RLock()
        self._stop = threading.Event()
        self._thread = None
        self._gpu = {"available": False}
        self._samples = []
        self._started_at = None
        self.reset()

    @property
    def available(self):
        return self._process is not None

    def start(self):
        """Start the background sampler once."""
        if self._process is None or (self._thread and self._thread.is_alive()):
            return
        self._thread = threading.Thread(
            target=self._run, name="host-vision-metrics", daemon=True)
        self._thread.start()

    def reset(self):
        """Discard old samples and start a new measurement window."""
        with self._lock:
            if self._process:
                # Prime psutil's delta-based CPU percentage.
                self._process.cpu_percent(None)
            self._samples = []
            self._started_at = time.monotonic()
            self._gpu = {"available": False}
            self._last_gpu_query = 0.0

    def summary(self):
        """Return aggregated CPU/RAM/GPU values for the current window."""
        with self._lock:
            samples = list(self._samples)
            started_at = self._started_at or time.monotonic()
            gpu = dict(self._gpu)
        cpu = [sample.get("cpu_percent") for sample in samples]
        rss = [sample.get("ram_rss_mb") for sample in samples]
        vms = [sample.get("ram_vms_mb") for sample in samples]
        ram_percent = [sample.get("ram_percent") for sample in samples]
        gpu_mb = [sample.get("gpu_process_memory_mb") for sample in samples]
        gpu_util = [sample.get("gpu_device_utilization_percent")
                    for sample in samples]
        return {
            "available": self._process is not None,
            "pid": self.pid,
            "samples": len(samples),
            "duration_s": round(time.monotonic() - started_at, 3),
            "cpu": {
                "logical_cpus": self.cpu_count,
                "percent_avg": _mean(cpu),
                "percent_peak": _peak(cpu),
                "percent_current": _latest(cpu),
            },
            "ram": {
                "rss_mb_avg": _mean(rss),
                "rss_mb_peak": _peak(rss),
                "rss_mb_current": _latest(rss),
                "vms_mb_peak": _peak(vms),
                "percent_avg": _mean(ram_percent),
                "percent_current": _latest(ram_percent),
            },
            "gpu": {
                "available": bool(gpu.get("available")),
                "name": gpu.get("name"),
                "memory_total_mb": gpu.get("memory_total_mb"),
                "process_memory_mb_avg": _mean(gpu_mb),
                "process_memory_mb_peak": _peak(gpu_mb),
                "process_memory_mb_current": _latest(gpu_mb),
                "device_utilization_percent_avg": _mean(gpu_util),
                "device_utilization_percent_peak": _peak(gpu_util),
                "device_utilization_percent_current": _latest(gpu_util),
                "note": ("process_memory_mb is per process; "
                         "device_utilization_percent is GPU-wide"),
            },
        }

    def _run(self):
        while not self._stop.wait(self.interval_s):
            try:
                self._sample()
            except Exception:
                # Metrics must never take the inference service down.
                continue

    def _sample(self):
        process = self._process
        if process is None:
            return
        now = time.monotonic()
        memory = process.memory_info()
        sample = {
            "time_s": round(now - (self._started_at or now), 3),
            # psutil reports percent of one logical CPU and can exceed 100;
            # divide by core count so 100 means all logical CPUs are busy.
            "cpu_percent": process.cpu_percent(None) / self.cpu_count,
            "ram_rss_mb": memory.rss / (1024.0 * 1024.0),
            "ram_vms_mb": memory.vms / (1024.0 * 1024.0),
            "ram_percent": process.memory_percent(),
        }
        with self._lock:
            if now - self._last_gpu_query >= self.gpu_interval_s:
                self._gpu = self._query_gpu()
                self._last_gpu_query = now
            gpu = dict(self._gpu)
        sample["gpu_process_memory_mb"] = gpu.get("process_memory_mb")
        sample["gpu_device_utilization_percent"] = gpu.get(
            "device_utilization_percent")
        with self._lock:
            self._samples.append(sample)

    def _query_gpu(self):
        result = {"available": False}
        devices = []
        device_lines = _nvidia_smi([
            "--query-gpu=index,uuid,name,memory.total,utilization.gpu",
            "--format=csv,noheader,nounits"])
        for line in device_lines or []:
            parts = [part.strip() for part in line.split(",")]
            if len(parts) < 5:
                continue
            try:
                devices.append({
                    "index": int(parts[0]),
                    "uuid": parts[1],
                    "name": parts[2],
                    "memory_total_mb": float(parts[3]),
                    "device_utilization_percent": float(parts[4]),
                })
            except ValueError:
                continue
        if devices:
            result.update(devices[0])
            result["available"] = True
        app_lines = _nvidia_smi([
            "--query-compute-apps=gpu_uuid,pid,used_gpu_memory",
            "--format=csv,noheader,nounits"])
        for line in app_lines or []:
            parts = [part.strip() for part in line.split(",")]
            if len(parts) < 3:
                continue
            try:
                if int(parts[1]) != self.pid:
                    continue
                result.update({
                    "available": True,
                    "process_memory_mb": float(parts[2]),
                })
                for device in devices:
                    if device["uuid"] == parts[0]:
                        result.update(device)
                        break
            except ValueError:
                continue
            break
        return result
