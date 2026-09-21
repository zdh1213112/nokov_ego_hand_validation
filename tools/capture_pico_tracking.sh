#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_DIR="$(cd -- "${SCRIPT_DIR}/.." && pwd)"

session_name=""
xense_project="/home/zdh/xense-taccap-lerobot"
conda_env="xense-taccap"
duration="0"
start_delay="5"
poll_hz="180"
trackers=()
overwrite="false"
list_only="false"

usage() {
  cat <<'EOF'
Usage:
  capture_pico_tracking.sh --session NAME [options]

Options:
  --tracker SERIAL          repeat for left/right; default records all
  --duration SECONDS       0 means until Ctrl+C; default: 0
  --start-delay SECONDS    default: 5
  --poll-hz HZ             default: 180
  --xense-project PATH     default: /home/zdh/xense-taccap-lerobot
  --conda-env NAME         default: xense-taccap
  --overwrite
  --list-only              discover serials without recording
  -h, --help

Run this in parallel with capture_nokov_linux.sh --mode multi-rigid.
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --session) session_name="${2:-}"; shift 2 ;;
    --tracker) trackers+=("${2:-}"); shift 2 ;;
    --duration) duration="${2:-}"; shift 2 ;;
    --start-delay) start_delay="${2:-}"; shift 2 ;;
    --poll-hz) poll_hz="${2:-}"; shift 2 ;;
    --xense-project) xense_project="${2:-}"; shift 2 ;;
    --conda-env) conda_env="${2:-}"; shift 2 ;;
    --overwrite) overwrite="true"; shift ;;
    --list-only) list_only="true"; shift ;;
    -h|--help) usage; exit 0 ;;
    *) echo "error: unknown option: $1" >&2; usage >&2; exit 2 ;;
  esac
done

if [[ -z "${session_name}" ]]; then
  echo "error: --session is required" >&2
  exit 2
fi
if [[ ! "${session_name}" =~ ^[A-Za-z0-9._-]+$ ]]; then
  echo "error: invalid session name" >&2
  exit 2
fi

output_dir="${PROJECT_DIR}/sessions/${session_name}/pico"
mkdir -p "${output_dir}"
command=(
  conda run --no-capture-output -n "${conda_env}"
  python "${SCRIPT_DIR}/capture_pico_tracking.py"
  --output-dir "${output_dir}"
  --xense-project "${xense_project}"
  --duration "${duration}"
  --start-delay "${start_delay}"
  --poll-hz "${poll_hz}"
)
for tracker in "${trackers[@]}"; do
  command+=(--tracker "${tracker}")
done
if [[ "${overwrite}" == "true" ]]; then
  command+=(--overwrite)
fi
if [[ "${list_only}" == "true" ]]; then
  command+=(--list-only)
fi

echo "Session: ${PROJECT_DIR}/sessions/${session_name}"
printf 'Command:'
printf ' %q' "${command[@]}"
printf '\n'
"${command[@]}"
