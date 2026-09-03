#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_DIR="$(cd -- "${SCRIPT_DIR}/.." && pwd)"
cd -- "${PROJECT_DIR}"

echo "[1/7] Python compilation"
python3 -m compileall -q tools ego_wilor/scripts

echo "[2/7] capture core"
python3 tools/test_capture_core.py

echo "[3/7] synchronization core"
python3 tools/test_sync_core.py

echo "[4/7] spatial calibration core"
python3 tools/test_spatial_calibration_core.py

echo "[5/7] camera alignment core"
python3 tools/test_camera_alignment_core.py

echo "[6/7] Double-Sphere model"
python3 ego_wilor/tests/test_double_sphere.py

echo "[7/7] whitespace check"
git diff --check

echo "All repository regression checks passed."
