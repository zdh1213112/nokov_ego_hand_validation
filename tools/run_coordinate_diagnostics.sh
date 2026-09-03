#!/usr/bin/env bash
set -euo pipefail

# One stable command for the current coordinate-chain investigation. The
# underlying Python entry points remain available for debugging and backwards
# compatibility; this wrapper only supplies the canonical paths and order.

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
PYTHON_RUN="${PYTHON_RUN:-}"

SESSION_DIR=""
DATASET_DIR=""
FUSION_DIR=""
HAND_EYE_JSON=""
DIAGNOSTIC_OUTPUT=""
REFINEMENT_OUTPUT=""
CAMERA="camera2"
PREVIEW_COUNT="8"
CALIBRATION_FRAME_INDEX="-1"
RENDER_VIDEOS=0

usage() {
  cat <<'EOF'
Usage:
  run_coordinate_diagnostics.sh --session-dir SESSION [options]

Required:
  --session-dir PATH             session directory

Optional:
  --dataset PATH                 normalized multiview dataset
  --fusion PATH                  WiLoR fusion output
  --hand-eye-json PATH           provisional NOKOV/Ego calibration JSON
  --diagnostic-output PATH       coordinate-chain output directory
  --refinement-output PATH       marker-ball refinement output directory
  --python PATH                  Python interpreter or runner to use
  --camera ID                    default: camera2
  --preview-count N              default: 8
  --calibration-frame-index N    default: middle frame; -1 means automatic
  --render-videos                also render full comparison videos
  -h, --help

Defaults are designed for the current session layout:
  SESSION/visualization/normalized_multiview_300
  SESSION/visualization/fusion_multiview_300_ignore_handedness
  SESSION/visualization/coordinate_chain_diagnostic
  SESSION/visualization/marker_ball_refinement

The wrapper runs, in order:
  diagnose_nokov_coordinate_chain.py
  refine_nokov_marker_camera_alignment.py
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --session-dir) SESSION_DIR="${2:-}"; shift 2 ;;
    --dataset) DATASET_DIR="${2:-}"; shift 2 ;;
    --fusion) FUSION_DIR="${2:-}"; shift 2 ;;
    --hand-eye-json) HAND_EYE_JSON="${2:-}"; shift 2 ;;
    --diagnostic-output) DIAGNOSTIC_OUTPUT="${2:-}"; shift 2 ;;
    --refinement-output) REFINEMENT_OUTPUT="${2:-}"; shift 2 ;;
    --python) PYTHON_RUN="${2:-}"; shift 2 ;;
    --camera) CAMERA="${2:-}"; shift 2 ;;
    --preview-count) PREVIEW_COUNT="${2:-}"; shift 2 ;;
    --calibration-frame-index) CALIBRATION_FRAME_INDEX="${2:-}"; shift 2 ;;
    --render-videos) RENDER_VIDEOS=1; shift ;;
    -h|--help) usage; exit 0 ;;
    *) echo "error: unknown option: $1" >&2; usage >&2; exit 2 ;;
  esac
done

if [[ -z "${SESSION_DIR}" ]]; then
  echo "error: --session-dir is required" >&2
  usage >&2
  exit 2
fi
if [[ ! -d "${SESSION_DIR}" ]]; then
  echo "error: session directory does not exist: ${SESSION_DIR}" >&2
  exit 2
fi
SESSION_DIR="$(cd -- "${SESSION_DIR}" && pwd)"
mkdir -p "${SESSION_DIR}/evaluation/matplotlib"
export MPLCONFIGDIR="${MPLCONFIGDIR:-${SESSION_DIR}/evaluation/matplotlib}"

DATASET_DIR="${DATASET_DIR:-${SESSION_DIR}/visualization/normalized_multiview_300}"
FUSION_DIR="${FUSION_DIR:-${SESSION_DIR}/visualization/fusion_multiview_300_ignore_handedness}"
HAND_EYE_JSON="${HAND_EYE_JSON:-${SESSION_DIR}/calibration/T_nokov_ego_vio_provisional.json}"
DIAGNOSTIC_OUTPUT="${DIAGNOSTIC_OUTPUT:-${SESSION_DIR}/visualization/coordinate_chain_diagnostic}"
REFINEMENT_OUTPUT="${REFINEMENT_OUTPUT:-${SESSION_DIR}/visualization/marker_ball_refinement}"

for required_path in "${DATASET_DIR}" "${FUSION_DIR}" "${HAND_EYE_JSON}"; do
  if [[ ! -e "${required_path}" ]]; then
    echo "error: required input does not exist: ${required_path}" >&2
    exit 2
  fi
done
if [[ -z "${PYTHON_RUN}" ]]; then
  if python3 -c 'import cv2, matplotlib, numpy, scipy' >/dev/null 2>&1; then
    PYTHON_RUN="$(command -v python3)"
  else
    PYTHON_RUN="${SCRIPT_DIR}/run_nokov_python.sh"
  fi
fi
if [[ "${PYTHON_RUN}" != */* ]]; then
  if ! PYTHON_RUN="$(command -v "${PYTHON_RUN}")"; then
    echo "error: Python command was not found: ${PYTHON_RUN}" >&2
    exit 2
  fi
fi
if [[ ! -x "${PYTHON_RUN}" ]]; then
  echo "error: Python runner is missing or not executable: ${PYTHON_RUN}" >&2
  exit 2
fi

export PYTHONPATH="${SCRIPT_DIR}${PYTHONPATH:+:${PYTHONPATH}}"

diagnostic_command=(
  "${PYTHON_RUN}" "${SCRIPT_DIR}/diagnose_nokov_coordinate_chain.py"
  --session-dir "${SESSION_DIR}"
  --dataset "${DATASET_DIR}"
  --fusion "${FUSION_DIR}"
  --hand-eye-json "${HAND_EYE_JSON}"
  --camera "${CAMERA}"
  --output-dir "${DIAGNOSTIC_OUTPUT}"
  --preview-count "${PREVIEW_COUNT}"
)
if (( RENDER_VIDEOS )); then
  diagnostic_command+=(--render-videos)
fi

echo "[1/2] coordinate-chain diagnosis"
printf '      '
printf '%q ' "${diagnostic_command[@]}"
printf '\n'
"${diagnostic_command[@]}"

refinement_command=(
  "${PYTHON_RUN}" "${SCRIPT_DIR}/refine_nokov_marker_camera_alignment.py"
  --session-dir "${SESSION_DIR}"
  --dataset "${DATASET_DIR}"
  --fusion "${FUSION_DIR}"
  --diagnostic-summary "${DIAGNOSTIC_OUTPUT}/summary.json"
  --camera "${CAMERA}"
  --output-dir "${REFINEMENT_OUTPUT}"
  --preview-count "${PREVIEW_COUNT}"
)
if [[ "${CALIBRATION_FRAME_INDEX}" != "-1" ]]; then
  refinement_command+=(--calibration-frame-index "${CALIBRATION_FRAME_INDEX}")
fi
if (( RENDER_VIDEOS )); then
  refinement_command+=(--render-videos)
fi

echo "[2/2] marker-ball SE(3) refinement"
printf '      '
printf '%q ' "${refinement_command[@]}"
printf '\n'
"${refinement_command[@]}"

echo
echo "Coordinate outputs: ${DIAGNOSTIC_OUTPUT}"
echo "Marker-ball outputs: ${REFINEMENT_OUTPUT}"
