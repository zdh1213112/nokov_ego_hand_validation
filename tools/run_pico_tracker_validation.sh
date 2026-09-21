#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_DIR="$(cd -- "${SCRIPT_DIR}/.." && pwd)"

calibration_session=""
evaluation_session=""
head_rigid=""
left_serial=""
left_rigid=""
right_serial=""
right_rigid=""
python_run="python3"
nokov_time_scale="0.001"

usage() {
  cat <<'EOF'
Usage:
  run_pico_tracker_validation.sh \
    --calibration-session SESSION_CAL \
    --evaluation-session SESSION_EVAL \
    --head-rigid PICO_HMD \
    --left-serial SERIAL --left-rigid PICO_TRACKER_LEFT \
    --right-serial SERIAL --right-rigid PICO_TRACKER_RIGHT [options]

Options:
  --python COMMAND           default: python3 (use a SciPy environment)
  --nokov-time-scale VALUE  seconds per device_timestamp_raw unit; default: 0.001

The calibration and evaluation recordings must be different sessions.
Both sessions use host-clock a + Tracker-only rotation b synchronization,
with masked jumps and disjoint 8-second fit/validation blocks.
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --calibration-session) calibration_session="${2:-}"; shift 2 ;;
    --evaluation-session) evaluation_session="${2:-}"; shift 2 ;;
    --head-rigid) head_rigid="${2:-}"; shift 2 ;;
    --left-serial) left_serial="${2:-}"; shift 2 ;;
    --left-rigid) left_rigid="${2:-}"; shift 2 ;;
    --right-serial) right_serial="${2:-}"; shift 2 ;;
    --right-rigid) right_rigid="${2:-}"; shift 2 ;;
    --python) python_run="${2:-}"; shift 2 ;;
    --nokov-time-scale) nokov_time_scale="${2:-}"; shift 2 ;;
    -h|--help) usage; exit 0 ;;
    *) echo "error: unknown option: $1" >&2; usage >&2; exit 2 ;;
  esac
done

for value in \
  "${calibration_session}" "${evaluation_session}" "${head_rigid}" \
  "${left_serial}" "${left_rigid}" "${right_serial}" "${right_rigid}"; do
  if [[ -z "${value}" ]]; then
    echo "error: all session/body/serial arguments are required" >&2
    usage >&2
    exit 2
  fi
done
if [[ "${calibration_session}" == "${evaluation_session}" ]]; then
  echo "error: calibration and evaluation sessions must be different" >&2
  exit 2
fi

calibration_dir="${PROJECT_DIR}/sessions/${calibration_session}"
evaluation_dir="${PROJECT_DIR}/sessions/${evaluation_session}"
calibration_json="${calibration_dir}/calibration/pico_nokov_mount_extrinsics.json"

for session_dir in "${calibration_dir}" "${evaluation_dir}"; do
  "${python_run}" "${SCRIPT_DIR}/clean_nokov_rigid_body_poses.py" \
    --session-dir "${session_dir}"
  "${python_run}" "${SCRIPT_DIR}/synchronize_pico_nokov_tracker_rotation.py" \
    --session-dir "${session_dir}" \
    --nokov-rigid-body-csv "${session_dir}/nokov_cleaned/nokov_rigid_bodies_cleaned.csv" \
    --pair "left,${left_serial},${left_rigid}" \
    --pair "right,${right_serial},${right_rigid}" \
    --output-dir "${session_dir}/synchronization" \
    --smooth-ms 200 \
    --block-s 8 \
    --nokov-time-scale "${nokov_time_scale}"
done

"${python_run}" "${SCRIPT_DIR}/calibrate_pico_tracker_nokov.py" \
  --session-dir "${calibration_dir}" \
  --nokov-rigid-body-csv "${calibration_dir}/nokov_cleaned/nokov_rigid_bodies_cleaned.csv" \
  --nokov-head-rigid-body "${head_rigid}" \
  --pair "left,${left_serial},${left_rigid}" \
  --pair "right,${right_serial},${right_rigid}"

"${python_run}" "${SCRIPT_DIR}/evaluate_pico_tracker_nokov.py" \
  --session-dir "${evaluation_dir}" \
  --nokov-rigid-body-csv "${evaluation_dir}/nokov_cleaned/nokov_rigid_bodies_cleaned.csv" \
  --calibration-json "${calibration_json}"

echo "PICO Tracker validation complete: ${evaluation_dir}/evaluation/pico_tracker/summary.json"
