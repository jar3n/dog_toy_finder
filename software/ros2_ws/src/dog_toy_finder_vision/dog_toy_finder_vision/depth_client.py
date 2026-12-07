"""HTTP client for the host-side dense-stereo depth service.

The ROS container has no torch or dense-stereo checkpoints. For the ``stereo-net``
pipeline it sends the two rectified JPEGs plus the pixels to sample (all mask
pixels, or a small window around a box centre) to the service on the computer
and receives the median disparity and derived depth. ``unload`` releases the
host depth model between pipeline configurations. ``metrics`` and
``reset_metrics`` read the service process's CPU/RAM/GPU usage per run.

``STEREO_SERVICE_URL`` overrides the ``stereo-net.service_url`` config key when set
in the container environment.
"""

import base64
import json
import os
import urllib.error
import urllib.request

from . import vision_config

DEFAULT_SERVICE_URL = "http://localhost:5007"


def service_url(config):
    """Return the depth service base URL from env, config, or default."""
    return (os.environ.get("STEREO_SERVICE_URL")
            or vision_config.get(config, "stereo-net", "service_url",
                                 default=DEFAULT_SERVICE_URL)
            or DEFAULT_SERVICE_URL)


def configure(config):
    """Tell the already-running host service which depth backend to load.

    The service process starts without a model selection; ``stereo-net.name``
    (or ``stereo-net.model``) in the ROS config decides which model to load.
    """
    url = service_url(config).rstrip("/") + "/configure"
    timeout = float(vision_config.get(
        config, "stereo-net", "timeout_s", default=180))
    backend = vision_config.depth_backend(config)
    payload = {
        "model": backend,
        "name": str(vision_config.get(config, "stereo-net", "name")
                    or backend),
        "max_disp": int(vision_config.get(
            config, "stereo-net", "max_disparity", default=192)),
    }
    device = vision_config.get(config, "stereo-net", "device", default="")
    if device:
        payload["device"] = device
    iterations = vision_config.get(config, "stereo-net", "iterations",
                                   default=None)
    if iterations is not None:
        payload["iters"] = int(iterations)
    request = urllib.request.Request(
        url, data=json.dumps(payload).encode("utf-8"),
        headers={"Content-Type": "application/json"}, method="POST")
    try:
        with urllib.request.urlopen(request, timeout=timeout) as response:
            body = json.loads(response.read().decode("utf-8"))
    except urllib.error.HTTPError as error:
        detail = error.read().decode("utf-8", "replace")[:500]
        raise RuntimeError(
            "Stereo depth service at %s returned HTTP %s on /configure: %s"
            % (url, error.code, detail)) from error
    except (urllib.error.URLError, TimeoutError, OSError) as error:
        raise RuntimeError(
            "Cannot reach the stereo depth service at %s to configure it. "
            "Start the host vision services with "
            "./scripts/start_host_vision_services.sh (%s)"
            % (url, error)) from error
    if not isinstance(body, dict) or not body.get("ok"):
        raise RuntimeError("Stereo depth service at %s returned %r on /configure"
                           % (url, body))
    return body


def _depth_payload(left_jpeg, right_jpeg, sample_spec, config):
    """Build the shared request body for both depth endpoints."""
    camera = config.get("camera", {}) if isinstance(config, dict) else {}
    payload = {
        "images": [base64.b64encode(jpeg).decode("ascii")
                   for jpeg in (left_jpeg, right_jpeg)],
        "fx": vision_config.eye_intrinsics(config, "left")["fx"],
        "baseline_m": float(camera.get("baseline_m", 0.08)),
        "disparity_offset_px": vision_config.stereo_disparity_offset_px(config),
        "depth_min_m": float(camera.get("depth_min_m", 0.0)),
        "depth_max_m": float(camera.get("depth_max_m", 0.0)),
        "max_disp": int(vision_config.get(
            config, "stereo-net", "max_disparity", default=192)),
        "points": sample_spec.get("points"),
        "window": sample_spec.get("window"),
    }
    return payload


def _post(endpoint, payload, config):
    """POST one JSON payload to the host service and validate its reply."""
    url = service_url(config).rstrip("/") + endpoint
    timeout = float(vision_config.get(
        config, "stereo-net", "timeout_s", default=180))
    request = urllib.request.Request(
        url, data=json.dumps(payload).encode("utf-8"),
        headers={"Content-Type": "application/json"}, method="POST")
    try:
        with urllib.request.urlopen(request, timeout=timeout) as response:
            body = json.loads(response.read().decode("utf-8"))
    except urllib.error.HTTPError as error:
        detail = error.read().decode("utf-8", "replace")[:500]
        raise RuntimeError(
            "Stereo depth service at %s returned HTTP %s: %s"
            % (url, error.code, detail)) from error
    except (urllib.error.URLError, TimeoutError, OSError) as error:
        raise RuntimeError(
            "Cannot reach the stereo depth service at %s. Start the host "
            "vision services on the computer with "
            "./scripts/start_host_vision_services.sh (%s)"
            % (url, error)) from error

    if not isinstance(body, dict) or "error" in body:
        raise RuntimeError("Stereo depth service at %s returned %r"
                           % (url, body))
    return body


def sample(left_jpeg, right_jpeg, sample_spec, config):
    """Return the host's median depth sampling result for one rectified pair."""
    return _post("/depth",
                 _depth_payload(left_jpeg, right_jpeg, sample_spec, config),
                 config)


def sample_grid(left_jpeg, right_jpeg, points, config):
    """Return one corrected disparity per grid point, with no toy detection."""
    body = _post("/depth_grid",
                 _depth_payload(left_jpeg, right_jpeg,
                                {"points": points}, config),
                 config)
    disparities = body.get("disparities")
    if not isinstance(disparities, list):
        raise RuntimeError("Stereo depth grid reply has no 'disparities' list")
    return body


def unload(config):
    """Ask the host service to release its loaded dense-stereo model."""
    url = service_url(config).rstrip("/") + "/unload"
    timeout = float(vision_config.get(
        config, "stereo-net", "timeout_s", default=180))
    request = urllib.request.Request(
        url, data=b"{}", headers={"Content-Type": "application/json"},
        method="POST")
    try:
        with urllib.request.urlopen(request, timeout=timeout) as response:
            body = json.loads(response.read().decode("utf-8"))
    except urllib.error.HTTPError as error:
        detail = error.read().decode("utf-8", "replace")[:500]
        raise RuntimeError(
            "Stereo depth service at %s returned HTTP %s on /unload: %s"
            % (url, error.code, detail)) from error
    except (urllib.error.URLError, TimeoutError, OSError) as error:
        raise RuntimeError(
            "Cannot reach the stereo depth service at %s to unload it (%s)"
            % (url, error)) from error
    if not isinstance(body, dict) or not body.get("ok"):
        raise RuntimeError("Stereo depth service at %s returned %r on /unload"
                           % (url, body))
    return body


def _metrics_timeout(config):
    return min(float(vision_config.get(
        config, "stereo-net", "timeout_s", default=180)), 5.0)


def metrics(config):
    """Return the depth service's per-process CPU/RAM/GPU usage."""
    url = service_url(config).rstrip("/") + "/metrics"
    try:
        with urllib.request.urlopen(url, timeout=_metrics_timeout(config)) as response:
            body = json.loads(response.read().decode("utf-8"))
    except urllib.error.HTTPError as error:
        detail = error.read().decode("utf-8", "replace")[:500]
        raise RuntimeError(
            "Stereo depth service at %s returned HTTP %s on /metrics: %s"
            % (url, error.code, detail)) from error
    except (urllib.error.URLError, TimeoutError, OSError) as error:
        raise RuntimeError(
            "Cannot read depth service metrics at %s (%s)" % (url, error)) from error
    if not isinstance(body, dict) or not body.get("ok"):
        raise RuntimeError("Stereo depth service at %s returned %r on /metrics"
                           % (url, body))
    return body


def reset_metrics(config):
    """Start a fresh metrics window for the depth service process."""
    url = service_url(config).rstrip("/") + "/metrics/reset"
    request = urllib.request.Request(
        url, data=b"{}", headers={"Content-Type": "application/json"},
        method="POST")
    try:
        with urllib.request.urlopen(
                request, timeout=_metrics_timeout(config)) as response:
            body = json.loads(response.read().decode("utf-8"))
    except urllib.error.HTTPError as error:
        detail = error.read().decode("utf-8", "replace")[:500]
        raise RuntimeError(
            "Stereo depth service at %s returned HTTP %s on /metrics/reset: %s"
            % (url, error.code, detail)) from error
    except (urllib.error.URLError, TimeoutError, OSError) as error:
        raise RuntimeError(
            "Cannot reset depth service metrics at %s (%s)" % (url, error)) from error
    if not isinstance(body, dict) or not body.get("ok"):
        raise RuntimeError(
            "Stereo depth service at %s returned %r on /metrics/reset"
            % (url, body))
    return body
