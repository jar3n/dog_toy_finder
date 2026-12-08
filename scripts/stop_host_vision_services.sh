#!/usr/bin/env bash
# Stop both background host-side vision services: the open-vocabulary detector
# (started by ./scripts/start_host_vision_services.sh) and the dense-stereo
# depth service.
#
# Each service is only killed if the process recorded in its PID file is still
# running and its command line matches the expected service. A stale PID file is
# removed without touching any process; a reused PID that belongs to something
# else is left alone and reported.
set -uo pipefail

stop_service() {
    local name="$1" pid_file="$2" marker="$3"
    if [ ! -s "$pid_file" ]; then
        echo "$name service is not running (no PID file at $pid_file)"
        return 0
    fi

    local pid
    pid="$(cat "$pid_file")"
    if [ -z "$pid" ] || ! kill -0 "$pid" 2>/dev/null; then
        echo "$name service is not running (stale PID file at $pid_file)"
        rm -f "$pid_file"
        return 0
    fi
    if ! tr '\0' ' ' < "/proc/$pid/cmdline" 2>/dev/null \
            | grep -q "$marker"; then
        echo "PID $pid is not a $name service; refusing to stop it" >&2
        return 1
    fi

    kill "$pid"
    for _ in $(seq 1 50); do
        if ! kill -0 "$pid" 2>/dev/null; then
            break
        fi
        sleep 0.1
    done
    if kill -0 "$pid" 2>/dev/null; then
        echo "$name service (pid $pid) did not stop; sending SIGKILL" >&2
        kill -9 "$pid"
    fi
    rm -f "$pid_file"
    echo "$name service stopped (pid $pid)"
    return 0
}

status=0
stop_service detector \
    "${DTF_YOLO_PID_FILE:-/tmp/dtf_yolo_service.pid}" yolo_service.py \
    || status=1
stop_service "stereo depth" \
    "${DTF_STEREO_PID_FILE:-/tmp/dtf_stereo_service.pid}" stereo_service.py \
    || status=1
exit "$status"
