#!/usr/bin/env bash
# Capture left/right checkerboard calibration pairs from the two cameras.
#
# Two modes share the same capture, preview, and pose logic:
#   - batch mode (default): prompt for each pose in the 15-pose table
#   - single mode (--pair N): recapture one numbered pose in place
set -Eeuo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"

DTF_CAPTURE_POSE_SETS=(
  Distance Distance Distance Distance
  Angle Angle Angle Angle Angle Angle Angle Angle
  Offset Offset Offset
)
DTF_CAPTURE_POSE_DISTANCES=(
  0.6 0.8 1.0 1.5
  1.0 1.0 1.0 1.0 1.0 1.0 1.0 1.0
  1.0 1.0 1.0
)
DTF_CAPTURE_POSE_OFFSETS=(
  centered centered centered centered
  centered centered centered centered centered centered centered centered
  "0.20 m left" "0.20 m right" "0.20 m up"
)
DTF_CAPTURE_POSE_YAWS=(
  0 0 0 0
  +20 -20 0 0 +20 -20 +20 -20
  0 0 0
)
DTF_CAPTURE_POSE_PITCHES=(
  0 0 0 0
  0 0 +15 -15 -15 +15 +15 -15
  0 0 0
)

: "${DTF_VIEWER_PID:=}"
: "${DTF_PREVIEW_TMP:=}"

usage() {
  cat <<EOF
Usage: $0 [pair_count] [output_dir] [options]
       $0 --pair PAIR_NUMBER [output_dir] [options]

Batch mode prompts before each pose, captures both cameras, and shows a
temporary side-by-side preview for confirmation. Single mode does the same for
one numbered pose and overwrites that pair's JPEGs.

Defaults: 15 pairs, /tmp/dtf_calib
Camera URLs:
  DTF_LEFT_CAPTURE_URL   (default http://esp32cam-left.local/capture)
  DTF_RIGHT_CAPTURE_URL  (default http://esp32cam-right.local/capture)
Set DTF_CALIB_PREVIEW=0 to disable the preview.

Options:
  --pair N          capture only pose N (1-99) in single mode
  --pairs N         batch mode pair count (same as the first positional)
  --distance METERS override the displayed distance for --pair
  --yaw DEG         override the displayed yaw for --pair
  --pitch DEG       override the displayed pitch for --pair
  -h, --help        show this help

At the capture prompt, press Enter to capture or q to quit.
At the preview prompt, press Enter to accept, r to recapture, or q to quit.

Examples:
  $0
  $0 15 /path/to/dir
  $0 --pair 4
  $0 --pair 9 /path/to/dir --yaw 15 --pitch -10
EOF
}

dtf_pose_values() {
  local pair="$1"
  if (( pair >= 1 && pair <= ${#DTF_CAPTURE_POSE_SETS[@]} )); then
    local i=$((pair - 1))
    printf '%s\t%s\t%s\t%s\t%s\n' \
      "${DTF_CAPTURE_POSE_SETS[i]}" \
      "${DTF_CAPTURE_POSE_DISTANCES[i]}" \
      "${DTF_CAPTURE_POSE_OFFSETS[i]}" \
      "${DTF_CAPTURE_POSE_YAWS[i]}" \
      "${DTF_CAPTURE_POSE_PITCHES[i]}"
  else
    printf 'Additional\t1.0\tcentered\t0\t0\n'
  fi
}

dtf_format_pose() {
  local set="$1"
  local distance="$2"
  local offset="$3"
  local yaw="$4"
  local pitch="$5"
  printf '%s %s m, %s, yaw %s°, pitch %s°' \
    "$set" "$distance" "$offset" "$yaw" "$pitch"
}

dtf_pose_label() {
  local set distance offset yaw pitch
  IFS=$'\t' read -r set distance offset yaw pitch \
    < <(dtf_pose_values "$1")
  dtf_format_pose "$set" "$distance" "$offset" "$yaw" "$pitch"
}

dtf_capture_one() {
  local url="$1"
  local dest="$2"
  local tmp="${dest}.tmp"

  if curl -fsS --connect-timeout 5 --max-time 15 "$url" -o "$tmp" &&
     [[ -s "$tmp" ]]; then
    mv -f "$tmp" "$dest"
    return 0
  fi
  rm -f "$tmp"
  return 1
}

dtf_make_preview() {
  local preview_python="$1"
  local left="$2"
  local right="$3"
  local dest="$4"

  "$preview_python" - "$left" "$right" "$dest" <<'PY'
import sys

import cv2
import numpy as np

left = cv2.imread(sys.argv[1])
right = cv2.imread(sys.argv[2])
if left is None or right is None:
    sys.exit("could not read one or both captures")


def fit(image):
    height, width = image.shape[:2]
    scale = min(1.0, 640.0 / width, 480.0 / height)
    if scale < 1.0:
        image = cv2.resize(image, None, fx=scale, fy=scale,
                           interpolation=cv2.INTER_AREA)
    return image


left = fit(left)
right = fit(right)
height = max(left.shape[0], right.shape[0])
separator = 8
header = 32
canvas = np.full(
    (height + header, left.shape[1] + separator + right.shape[1], 3),
    35, dtype=np.uint8)
canvas[header:header + left.shape[0], :left.shape[1]] = left
right_x = left.shape[1] + separator
canvas[header:header + right.shape[0], right_x:right_x + right.shape[1]] = right
cv2.putText(canvas, "LEFT", (10, 23), cv2.FONT_HERSHEY_SIMPLEX, 0.7,
            (255, 255, 255), 2, cv2.LINE_AA)
cv2.putText(canvas, "RIGHT", (right_x + 10, 23), cv2.FONT_HERSHEY_SIMPLEX, 0.7,
            (255, 255, 255), 2, cv2.LINE_AA)
if not cv2.imwrite(sys.argv[3], canvas):
    sys.exit("could not write preview image")
PY
}

dtf_preview_available() {
  local preview_python="$1"
  [[ "${DTF_CALIB_PREVIEW:-1}" != "0" &&
     ( -n "${DISPLAY:-}" || -n "${WAYLAND_DISPLAY:-}" ) ]] &&
    "$preview_python" -c 'import cv2' >/dev/null 2>&1
}

dtf_start_viewer() {
  local image="$1"
  if command -v feh >/dev/null 2>&1; then
    (
      trap - EXIT
      exec feh --hide-pointer --title "DTF calibration pair" "$image"
    ) >/dev/null 2>&1 &
  elif command -v display >/dev/null 2>&1; then
    (
      trap - EXIT
      exec display "$image"
    ) >/dev/null 2>&1 &
  elif command -v xdg-open >/dev/null 2>&1; then
    (
      trap - EXIT
      exec xdg-open "$image"
    ) >/dev/null 2>&1 &
  else
    return 1
  fi
  DTF_VIEWER_PID=$!
}

dtf_stop_viewer() {
  if [[ -n "$DTF_VIEWER_PID" ]]; then
    kill "$DTF_VIEWER_PID" 2>/dev/null || true
    wait "$DTF_VIEWER_PID" 2>/dev/null || true
    DTF_VIEWER_PID=""
  fi
}

dtf_cleanup_preview() {
  dtf_stop_viewer
  if [[ -n "$DTF_PREVIEW_TMP" && -d "$DTF_PREVIEW_TMP" ]]; then
    rm -rf -- "$DTF_PREVIEW_TMP"
  fi
}

# Prompt, capture, and preview one pair. Reprompts on capture failure and
# recaptures in place on 'r'. Returns 0 when accepted, 2 when the user quits,
# and 130 when stdin closes.
dtf_run_pair() {
  local stem="$1" label="$2" total="$3"
  local reply confirm preview_file

  while true; do
    if [[ -n "$total" ]]; then
      printf '\nPair %s/%s: %s\n' "$stem" "$total" "$label"
    else
      printf '\nPair %s: %s\n' "$stem" "$label"
    fi
    printf 'Set up this pose, then press Enter to capture (q to quit): '
    if ! IFS= read -r reply; then
      printf '\nNo input; stopping before pair %s.\n' "$stem" >&2
      return 130
    fi
    case "$reply" in
      q|Q)
        printf '\nStopped before pair %s.\n' "$stem"
        return 2
        ;;
      "")
        ;;
      *)
        printf 'Please press Enter to capture or q to quit.\n' >&2
        continue
        ;;
    esac

    if ! dtf_capture_one "$LEFT_URL" "$OUTDIR/left/$stem.jpg" ||
       ! dtf_capture_one "$RIGHT_URL" "$OUTDIR/right/$stem.jpg"; then
      printf 'capture failed; retrying pair %s.\n' "$stem" >&2
      continue
    fi
    printf 'saved %s/left/%s.jpg and %s/right/%s.jpg\n' \
      "$OUTDIR" "$stem" "$OUTDIR" "$stem"

    if dtf_preview_available "$PREVIEW_PYTHON"; then
      preview_file="$DTF_PREVIEW_TMP/pair_${stem}.jpg"
      if dtf_make_preview "$PREVIEW_PYTHON" \
          "$OUTDIR/left/$stem.jpg" "$OUTDIR/right/$stem.jpg" "$preview_file" &&
         dtf_start_viewer "$preview_file"; then
        printf '\nPreview opened. Check both eyes: full board, correct square size, no blur or glare.\n'
        printf 'Press Enter to accept, r to recapture, q to quit: '
        if ! IFS= read -r confirm; then
          printf '\nNo input; stopping after pair %s.\n' "$stem" >&2
          dtf_stop_viewer
          return 130
        fi
        dtf_stop_viewer
        case "$confirm" in
          q|Q)
            printf '\nStopped after pair %s.\n' "$stem"
            return 2
            ;;
          r|R)
            printf '\nRecapturing pair %s.\n' "$stem"
            continue
            ;;
          "")
            return 0
            ;;
          *)
            printf 'Treating response as accept.\n' >&2
            return 0
            ;;
        esac
      else
        printf 'Preview unavailable; continuing without it.\n' >&2
      fi
    fi

    return 0
  done
}

pair_number=""
pair_count=15
pair_count_set=0
outdir=""
distance_override=""
yaw_override=""
pitch_override=""
positionals=()

while (( $# > 0 )); do
  case "$1" in
    -h|--help)
      usage
      exit 0
      ;;
    --pair)
      if (( $# < 2 )); then
        printf 'error: --pair needs a pair number\n' >&2
        exit 2
      fi
      pair_number="$2"
      shift 2
      ;;
    --pairs)
      if (( $# < 2 )); then
        printf 'error: --pairs needs a pair count\n' >&2
        exit 2
      fi
      pair_count="$2"
      pair_count_set=1
      shift 2
      ;;
    --distance|--dist)
      if (( $# < 2 )); then
        printf 'error: %s needs a distance in metres\n' "$1" >&2
        exit 2
      fi
      distance_override="$2"
      shift 2
      ;;
    --yaw)
      if (( $# < 2 )); then
        printf 'error: --yaw needs an angle in degrees\n' >&2
        exit 2
      fi
      yaw_override="$2"
      shift 2
      ;;
    --pitch)
      if (( $# < 2 )); then
        printf 'error: --pitch needs an angle in degrees\n' "$1" >&2
        exit 2
      fi
      pitch_override="$2"
      shift 2
      ;;
    -*)
      printf 'error: unknown option %s\n' "$1" >&2
      exit 2
      ;;
    *)
      positionals+=("$1")
      shift
      ;;
  esac
done

if [[ -n "$pair_number" ]]; then
  if (( pair_count_set )); then
    printf 'error: use either --pair or --pairs, not both\n' >&2
    exit 2
  fi
  if (( ${#positionals[@]} > 1 )); then
    printf 'error: single-pair mode takes at most one positional output directory\n' >&2
    exit 2
  fi
  outdir="${positionals[0]:-/tmp/dtf_calib}"
else
  if (( pair_count_set )); then
    if (( ${#positionals[@]} > 1 )); then
      printf 'error: too many arguments\n' >&2
      exit 2
    fi
    if (( ${#positionals[@]} == 1 )); then
      outdir="${positionals[0]}"
    fi
  else
    if (( ${#positionals[@]} > 2 )); then
      printf 'error: too many arguments\n' >&2
      exit 2
    fi
    if (( ${#positionals[@]} >= 1 )); then
      pair_count="${positionals[0]}"
    fi
    if (( ${#positionals[@]} == 2 )); then
      outdir="${positionals[1]}"
    fi
  fi
  outdir="${outdir:-/tmp/dtf_calib}"
  if [[ -n "$distance_override$yaw_override$pitch_override" ]]; then
    printf 'error: --distance/--yaw/--pitch require --pair\n' >&2
    exit 2
  fi
fi

distance_re='^[0-9]+([.][0-9]+)?$'
angle_re='^[+-]?[0-9]+([.][0-9]+)?$'

if [[ -n "$pair_number" ]]; then
  if [[ ! "$pair_number" =~ ^[0-9]+$ ]]; then
    printf 'error: pair number must be a positive integer\n' >&2
    exit 2
  fi
  pair_number=$((10#$pair_number))
  if (( pair_number < 1 || pair_number > 99 )); then
    printf 'error: pair number must be between 1 and 99\n' >&2
    exit 2
  fi
  if [[ -n "$distance_override" && ! "$distance_override" =~ $distance_re ]]; then
    printf 'error: --distance must be a positive number in metres\n' >&2
    exit 2
  fi
  if [[ -n "$yaw_override" && ! "$yaw_override" =~ $angle_re ]]; then
    printf 'error: --yaw must be an angle in degrees\n' >&2
    exit 2
  fi
  if [[ -n "$pitch_override" && ! "$pitch_override" =~ $angle_re ]]; then
    printf 'error: --pitch must be an angle in degrees\n' >&2
    exit 2
  fi
else
  if [[ ! "$pair_count" =~ ^[1-9][0-9]*$ ]]; then
    printf 'error: pair_count must be a positive integer\n' >&2
    exit 2
  fi
fi

OUTDIR="$outdir"
LEFT_URL="${DTF_LEFT_CAPTURE_URL:-http://esp32cam-left.local/capture}"
RIGHT_URL="${DTF_RIGHT_CAPTURE_URL:-http://esp32cam-right.local/capture}"
PREVIEW_PYTHON="$REPO_ROOT/software/host_vision/.venv/bin/python"
[[ -x "$PREVIEW_PYTHON" ]] || PREVIEW_PYTHON="python3"
DTF_PREVIEW_TMP="$(mktemp -d)"
DTF_VIEWER_PID=""
trap dtf_cleanup_preview EXIT

mkdir -p "$outdir/left" "$outdir/right"

if [[ -n "$pair_number" ]]; then
  stem="$(printf '%02d' "$pair_number")"
  IFS=$'\t' read -r set distance offset yaw pitch \
    < <(dtf_pose_values "$pair_number")
  [[ -n "$distance_override" ]] && distance="$distance_override"
  [[ -n "$yaw_override" ]] && yaw="$yaw_override"
  [[ -n "$pitch_override" ]] && pitch="$pitch_override"
  label="$(dtf_format_pose "$set" "$distance" "$offset" "$yaw" "$pitch")"

  status=0
  dtf_run_pair "$stem" "$label" "" || status=$?
  case "$status" in
    0)
      printf '\nCaptured pair %s in %s.\n' "$stem" "$outdir"
      ;;
    2)
      exit 0
      ;;
    130)
      exit "$status"
      ;;
    *)
      exit "$status"
      ;;
  esac
  exit 0
fi

pair=1
while (( pair <= pair_count )); do
  stem="$(printf '%02d' "$pair")"
  label="$(dtf_pose_label "$pair")"

  status=0
  dtf_run_pair "$stem" "$label" "$pair_count" || status=$?
  case "$status" in
    0)
      pair=$((pair + 1))
      ;;
    2)
      exit 0
      ;;
    130)
      exit "$status"
      ;;
    *)
      exit "$status"
      ;;
  esac
done

printf '\nCaptured %s pairs in %s.\n' "$pair_count" "$outdir"
