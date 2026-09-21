#!/usr/bin/env python3
"""Synthetic regression tests for the independent PICO Tracker validation path."""

from __future__ import annotations

import numpy as np
from scipy.spatial.transform import Rotation

from calibrate_ego_vio_nokov import solve_x
from calibrate_pico_tracker_nokov import motion_pairs_by_time
from capture_pico_tracking import (
    numeric_pose_valid,
    stable_head_snapshot,
    stable_motion_snapshot,
)
from pico_tracker_validation_core import (
    PoseSeries,
    interpolate_pose_series,
    inverse_transform,
    pose_errors,
    pose_matrices,
    remap_pico_raw_to_flu,
)


def transform(translation, rotvec) -> np.ndarray:
    result = np.eye(4)
    result[:3, :3] = Rotation.from_rotvec(rotvec).as_matrix()
    result[:3, 3] = translation
    return result


class FakeXrt:
    def get_motion_timestamp_ns(self):
        return 123

    def num_motion_data_available(self):
        return 2

    def get_motion_tracker_pose(self):
        return [[0, 0, 0, 0, 0, 0, 1], [1, 2, 3, 0, 0, 0, 1]]

    def get_motion_tracker_velocity(self):
        return [[0] * 6, [1] * 6]

    def get_motion_tracker_acceleration(self):
        return [[0] * 6, [2] * 6]

    def get_motion_tracker_serial_numbers(self):
        return [b"left\0ignored", "right"]

    def get_time_stamp_ns(self):
        return 456

    def get_headset_pose(self):
        return [0, 0, 0, 0, 0, 0, 1]


class AtomicFakeXrt:
    def get_motion_tracker_snapshot(self):
        return {
            "timestamp_ns": 789,
            "count": 1,
            "poses": [[4, 5, 6, 0, 0, 0, 1]],
            "velocities": [[1] * 6],
            "accelerations": [[2] * 6],
            "serials": [b"atomic-left\0ignored"],
        }


def main() -> int:
    snapshot = stable_motion_snapshot(FakeXrt())
    assert snapshot is not None
    assert snapshot["timestamp_ns"] == 123
    assert snapshot["serials"] == ["left", "right"]
    atomic_snapshot = stable_motion_snapshot(AtomicFakeXrt())
    assert atomic_snapshot is not None
    assert atomic_snapshot["timestamp_ns"] == 789
    assert atomic_snapshot["serials"] == ["atomic-left"]
    assert stable_head_snapshot(FakeXrt()) == (456, [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0])
    assert numeric_pose_valid([0, 0, 0, 0, 0, 0, 1])
    assert not numeric_pose_valid([0, 0, 0, 0, 0, 0, 0])

    raw = PoseSeries(
        np.asarray([1, 2], dtype=np.int64),
        np.asarray([[1.0, 2.0, 3.0], [2.0, 4.0, 6.0]]),
        np.asarray([[0.0, 0.0, 0.0, 1.0], [0.0, 0.0, 0.0, 1.0]]),
    )
    flu = remap_pico_raw_to_flu(raw)
    assert np.allclose(flu.positions_m[0], [-3.0, -1.0, 2.0])

    interpolated, valid, bracket = interpolate_pose_series(
        np.asarray([0.0, 1.0]), raw,
        np.asarray([0.25, 0.75]), 1.1,
    )
    assert valid.tolist() == [True, True]
    assert np.allclose(bracket, 1.0)
    assert np.allclose(interpolated.positions_m[0], [1.25, 2.5, 3.75])

    time_s = np.arange(0.0, 8.0, 0.02)
    q = []
    for value in time_s:
        q.append(transform(
            [0.12 * np.sin(0.7 * value), 0.08 * np.cos(0.5 * value), 0.03 * value],
            [0.5 * np.sin(0.8 * value), 0.4 * np.cos(0.6 * value), 0.35 * np.sin(1.1 * value)],
        ))
    q = np.asarray(q)
    x_h = transform([0.08, -0.025, 0.04], [0.2, -0.1, 0.15])
    x_s_truth = transform([-0.03, 0.015, 0.055], [-0.12, 0.18, 0.08])
    c = x_h[None] @ q @ inverse_transform(x_s_truth)[None]
    motions_c, motions_q = motion_pairs_by_time(
        c, q, time_s, np.ones(len(time_s), dtype=bool), 5, np.deg2rad(2.0)
    )
    x_s_estimate, diagnostics = solve_x(motions_c, motions_q)
    position_error, rotation_error = pose_errors(
        x_s_truth[None], x_s_estimate[None]
    )
    assert diagnostics["motion_pair_count"] >= 20
    assert position_error[0] < 1e-6
    assert np.degrees(rotation_error[0]) < 1e-5

    matrices = pose_matrices(raw)
    identity = inverse_transform(matrices) @ matrices
    assert np.allclose(identity, np.eye(4)[None], atol=1e-12)
    print("PICO Tracker validation core tests: OK")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
