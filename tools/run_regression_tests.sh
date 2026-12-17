#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_DIR="$(cd -- "${SCRIPT_DIR}/.." && pwd)"
cd -- "${PROJECT_DIR}"

echo "[1/9] Python compilation"
python3 -m compileall -q tools ego_wilor/scripts

echo "[2/9] capture core"
python3 tools/test_capture_core.py

echo "[3/9] synchronization core"
python3 tools/test_sync_core.py
python3 tools/test_tracker_rotation_sync.py
python3 tools/test_motion_event_sync_validation.py
python3 tools/test_nokov_pose_cleaning.py
python3 tools/test_umi2_nokov.py

echo "[4/9] spatial calibration core"
python3 tools/test_spatial_calibration_core.py

echo "[5/9] PICO Tracker validation core"
python3 tools/test_pico_tracker_validation_core.py

echo "[6/9] PICO Tracker synthetic pipeline"
python3 tools/test_pico_tracker_pipeline.py
python3 -m unittest discover -s tools -p 'test_tcp_*.py'
python3 -m unittest discover -s tools -p 'test_pico_clean_trajectory.py'
python3 -m unittest discover -s tools -p 'test_pico_fresh_raw_calibration.py'
python3 -m unittest discover -s tools -p 'test_pico_multisession_mount.py'

echo "[7/9] camera alignment core"
python3 tools/test_camera_alignment_core.py

echo "[8/9] Double-Sphere model"
python3 ego_wilor/tests/test_double_sphere.py

echo "[9/9] whitespace check"
git diff --check

echo "All repository regression checks passed."
