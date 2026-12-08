#!/usr/bin/env bash
# Start both host-side vision services in the background with one command:
#   - the open-vocabulary detector (POST /detect) on port 5006
#   - the dense-stereo depth service (POST /depth, /depth_grid) on port 5007
#
# No detector or depth model variable is needed. Both services start
# unconfigured, and the ROS client (vision_node or vision_eval) selects the
# backend with POST /configure. This script prepares the shared venv and every
# supported detector/depth weight on first run:
#   yolo_world             yolov8s-world.pt       (Ultralytics YOLO-World)
#   yoloe_26               yoloe-26s-seg.pt       (Ultralytics YOLOE-26)
#   grounding_dino         IDEA-Research/grounding-dino-tiny (transformers)
#   lite_any_stereo        LAS2_S.pth
#   fast_foundation_stereo model_best_bp2_serialize.pth + cfg.yaml
#   rt_igevpp              sceneflow.pth
#
# fast_foundation_stereo uses @torch.compile; TorchInductor needs Python.h from
# the host's python3-devel/python3-dev package for its first inference compile.
#
# The ROS container only sends JPEGs and sample coordinates over HTTP. Torch,
# the upstream GitHub repositories, and the weights stay on the computer.
#
# Usage:
#   ./scripts/start_host_vision_services.sh [options]
#
# Options:
#   --device DEVICE        pass --device DEVICE to both services (e.g. cpu, cuda:0)
#   --detector-arg ARG     extra argument for yolo_service.py (repeatable)
#   --depth-arg ARG        extra argument for stereo_service.py (repeatable)
#   -h, --help             show this help
#
# Per-service devices can also be set with YOLO_DEVICE and STEREO_DEVICE.
# Stop both services with ./scripts/stop_host_vision_services.sh.
set -euo pipefail

usage() {
    sed -n '2,33p' "$0" | sed 's/^# \{0,1\}//'
}

device=""
detector_args=()
depth_args=()
while [ $# -gt 0 ]; do
    case "$1" in
        --device)
            if [ $# -lt 2 ]; then
                echo "--device needs a value" >&2
                exit 2
            fi
            device="$2"
            shift 2
            ;;
        --device=*)
            device="${1#*=}"
            shift
            ;;
        --detector-arg)
            if [ $# -lt 2 ]; then
                echo "--detector-arg needs a value" >&2
                exit 2
            fi
            detector_args+=("$2")
            shift 2
            ;;
        --depth-arg)
            if [ $# -lt 2 ]; then
                echo "--depth-arg needs a value" >&2
                exit 2
            fi
            depth_args+=("$2")
            shift 2
            ;;
        -h|--help)
            usage
            exit 0
            ;;
        *)
            echo "unknown argument: $1" >&2
            usage >&2
            exit 2
            ;;
    esac
done

if [ -n "$device" ]; then
    detector_args=(--device "$device" "${detector_args[@]}")
    depth_args=(--device "$device" "${depth_args[@]}")
fi

REPO_ROOT="$(cd "$(dirname "$0")/.." && pwd)"
HOST_VISION="$REPO_ROOT/software/host_vision"
VENV="$HOST_VISION/.venv"
MODELS="$HOST_VISION/models"
REPOS="$MODELS/repos"
YOLO_PID_FILE="${DTF_YOLO_PID_FILE:-/tmp/dtf_yolo_service.pid}"
STEREO_PID_FILE="${DTF_STEREO_PID_FILE:-/tmp/dtf_stereo_service.pid}"
YOLO_LOG_FILE="/tmp/dtf_yolo_service.log"
STEREO_LOG_FILE="/tmp/dtf_stereo_service.log"
YOLO_PORT=5006
STEREO_PORT=5007

service_port() {
    local default_port="$1"
    shift
    local previous=""
    local argument
    for argument in "$@"; do
        if [ "$previous" = "--port" ]; then
            echo "$argument"
            return
        fi
        case "$argument" in
            --port=*)
                echo "${argument#*=}"
                return
                ;;
        esac
        previous="$argument"
    done
    echo "$default_port"
}

YOLO_PORT="$(service_port "$YOLO_PORT" "${detector_args[@]}")"
STEREO_PORT="$(service_port "$STEREO_PORT" "${depth_args[@]}")"

mkdir -p "$MODELS" "$REPOS"
# YOLOE downloads its CLIP text encoder into the current directory on first
# set_classes(); keep it beside the weights. Grounding DINO uses HF_HOME.
cd "$MODELS"
export HF_HOME="${HF_HOME:-$MODELS/hf}"
mkdir -p "$HF_HOME"

if [ ! -x "$VENV/bin/python" ]; then
    echo "Creating host vision venv at $VENV"
    python3 -m venv "$VENV"
fi

if ! "$VENV/bin/python" -c 'import torch, torchvision' >/dev/null 2>&1; then
    echo "Installing host vision dependencies (CPU torch + ultralytics + transformers)"
    # torchvision from PyPI and torch from the CPU index are not ABI-compatible;
    # install the matching pair from the same index or ultralytics' NMS fails.
    "$VENV/bin/pip" install --no-cache-dir \
        'torch==2.15.0+cpu' 'torchvision==0.29.2+cpu' \
        --index-url https://download.pytorch.org/whl/cpu
fi

if ! "$VENV/bin/python" -c \
    'import ultralytics, transformers, PIL, yaml, huggingface_hub, omegaconf, einops, cv2' \
    >/dev/null 2>&1; then
    echo "Installing host vision Python requirements"
    "$VENV/bin/pip" install --no-cache-dir -r "$HOST_VISION/requirements.txt"
fi

echo "Preparing detector weights (one-time download if missing)"
YOLO_MODEL_PATH="$MODELS/yolov8s-world.pt" \
    "$HOST_VISION/download_model.sh" "$MODELS/yolov8s-world.pt" \
    "https://github.com/ultralytics/assets/releases/download/v8.3.0/yolov8s-world.pt" >/dev/null
YOLOE_MODEL_PATH="$MODELS/yoloe-26s-seg.pt" \
    "$HOST_VISION/download_model.sh" "$MODELS/yoloe-26s-seg.pt" \
    "https://github.com/ultralytics/assets/releases/download/v8.4.0/yoloe-26s-seg.pt" >/dev/null
GROUNDING_DINO_MODEL="IDEA-Research/grounding-dino-tiny" \
    "$VENV/bin/python" - <<'PY' >/dev/null
import os
from huggingface_hub import snapshot_download
snapshot_download(os.environ["GROUNDING_DINO_MODEL"])
PY

echo "Preparing dense-stereo sources and checkpoints (one-time download if missing)"

clone_once() {
    local url="$1" dir="$2"
    if [ ! -d "$dir/.git" ]; then
        echo "Cloning $url into $dir"
        git clone --depth 1 "$url" "$dir"
    fi
}

clone_once https://github.com/TomTomTommi/LiteAnyStereo.git "$REPOS/LiteAnyStereo"
clone_once https://github.com/NVlabs/Fast-FoundationStereo.git "$REPOS/Fast-FoundationStereo"
clone_once https://github.com/gangweiX/IGEV-plusplus.git "$REPOS/IGEV-plusplus"

fetch_hf() {
    "$VENV/bin/python" - "$@" <<'PY'
import os
import shutil
import sys

from huggingface_hub import hf_hub_download

repo, filename, target = sys.argv[1:4]
os.makedirs(os.path.dirname(target), exist_ok=True)
shutil.copyfile(hf_hub_download(repo_id=repo, filename=filename), target)
for index in range(4, len(sys.argv), 2):
    extra_file, extra_target = sys.argv[index:index + 2]
    os.makedirs(os.path.dirname(extra_target), exist_ok=True)
    shutil.copyfile(hf_hub_download(repo_id=repo, filename=extra_file),
                    extra_target)
PY
}

if [ ! -s "$MODELS/LAS2_S.pth" ]; then
    echo "Downloading lite_any_stereo weights"
    fetch_hf tomtomtommi/LiteAnyStereoV2 LAS2_S.pth "$MODELS/LAS2_S.pth"
fi
if [ ! -s "$MODELS/fast_foundation_stereo/model_best_bp2_serialize.pth" ] \
        || [ ! -s "$MODELS/fast_foundation_stereo/cfg.yaml" ]; then
    echo "Downloading fast_foundation_stereo weights and config"
    fetch_hf Miayan/stereo-matching-weights \
        foundationstereo/23-36-37/model_best_bp2_serialize.pth \
        "$MODELS/fast_foundation_stereo/model_best_bp2_serialize.pth" \
        foundationstereo/23-36-37/cfg.yaml \
        "$MODELS/fast_foundation_stereo/cfg.yaml"
fi
if [ ! -s "$MODELS/rt_igevpp/sceneflow.pth" ]; then
    echo "Downloading rt_igevpp weights"
    fetch_hf wdy413/igevplusplus sceneflow.pth "$MODELS/rt_igevpp/sceneflow.pth"
fi

# The services resolve default weights and source paths from these variables,
# so no model needs to be chosen when the processes start.
export YOLO_MODEL_PATH="$MODELS/yolov8s-world.pt"
export YOLOE_MODEL_PATH="$MODELS/yoloe-26s-seg.pt"
export GROUNDING_DINO_MODEL="IDEA-Research/grounding-dino-tiny"
export LITE_ANY_STEREO_REPO="$REPOS/LiteAnyStereo"
export FAST_FOUNDATION_STEREO_REPO="$REPOS/Fast-FoundationStereo"
export IGEV_PLUSPLUS_REPO="$REPOS/IGEV-plusplus"
export LITE_ANY_STEREO_MODEL_PATH="$MODELS/LAS2_S.pth"
export FAST_FOUNDATION_STEREO_MODEL_PATH="$MODELS/fast_foundation_stereo/model_best_bp2_serialize.pth"
export RT_IGEVPP_MODEL_PATH="$MODELS/rt_igevpp/sceneflow.pth"

service_running() {
    local pid_file="$1" marker="$2"
    [ -s "$pid_file" ] || return 1
    local pid
    pid="$(cat "$pid_file")"
    [ -n "$pid" ] && kill -0 "$pid" 2>/dev/null \
        && tr '\0' ' ' < "/proc/$pid/cmdline" 2>/dev/null \
            | grep -q "$marker"
}

if service_running "$YOLO_PID_FILE" yolo_service.py; then
    echo "Detector service is already running (pid $(cat "$YOLO_PID_FILE"))" >&2
    echo "Use ./scripts/stop_host_vision_services.sh to stop it first." >&2
    exit 1
fi
if service_running "$STEREO_PID_FILE" stereo_service.py; then
    echo "Stereo depth service is already running (pid $(cat "$STEREO_PID_FILE"))" >&2
    echo "Use ./scripts/stop_host_vision_services.sh to stop it first." >&2
    exit 1
fi
rm -f "$YOLO_PID_FILE" "$STEREO_PID_FILE"

start_service() {
    local name="$1" pid_file="$2" log_file="$3" port="$4" script="$5"
    shift 5
    nohup "$VENV/bin/python" "$HOST_VISION/$script" "$@" \
        > "$log_file" 2>&1 &
    local pid=$!
    echo "$pid" > "$pid_file"
    local ready=0
    for _ in $(seq 1 50); do
        if curl -fsS --max-time 1 "http://127.0.0.1:$port/health" \
                >/dev/null 2>&1; then
            ready=1
            break
        fi
        if ! kill -0 "$pid" 2>/dev/null; then
            break
        fi
        sleep 0.2
    done
    if [ "$ready" -ne 1 ]; then
        echo "$name service failed to start; last log lines:" >&2
        tail -n 20 "$log_file" >&2 || true
        kill "$pid" 2>/dev/null || true
        rm -f "$pid_file"
        return 1
    fi
    echo "$name service started (pid $pid): http://127.0.0.1:$port"
    echo "Log: $log_file"
    return 0
}

start_service "Detector" "$YOLO_PID_FILE" "$YOLO_LOG_FILE" "$YOLO_PORT" \
    yolo_service.py "${detector_args[@]}"

if ! start_service "Stereo depth" "$STEREO_PID_FILE" "$STEREO_LOG_FILE" \
        "$STEREO_PORT" stereo_service.py "${depth_args[@]}"; then
    if [ -s "$YOLO_PID_FILE" ]; then
        pid="$(cat "$YOLO_PID_FILE")"
        kill "$pid" 2>/dev/null || true
        rm -f "$YOLO_PID_FILE"
        echo "Stopped the detector service after the depth service failed." >&2
    fi
    exit 1
fi

echo
echo "Both host vision services are running and unconfigured:"
echo "  detector: http://127.0.0.1:$YOLO_PORT/health"
echo "  depth:    http://127.0.0.1:$STEREO_PORT/health"
echo "Clients send POST /configure to select a backend."
