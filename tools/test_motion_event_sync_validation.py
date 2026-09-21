"""Regression checks for held-out motion start/stop alignment validation."""

from __future__ import annotations

import unittest

import numpy as np

from validate_pico_nokov_motion_events import (
    detect_events,
    match_events,
    residual_summary,
    state_metrics,
)


class MotionEventValidationTests(unittest.TestCase):
    def test_known_boundary_residual(self) -> None:
        time_s = np.arange(0.0, 12.0, 0.01)
        pico = np.zeros(len(time_s))
        nokov = np.zeros(len(time_s))
        for start, stop in ((2.0, 3.0), (5.0, 6.2), (8.0, 9.5)):
            pico[(time_s >= start) & (time_s < stop)] = 1.0
            nokov[(time_s >= start + 0.03) & (time_s < stop + 0.03)] = 1.0
        valid = np.ones(len(time_s), dtype=bool)
        p_events, p_state = detect_events(time_s, pico, valid, .7, .3, .1, .2)
        n_events, n_state = detect_events(time_s, nokov, valid, .7, .3, .1, .2)
        matched, un_p, un_n = match_events(p_events, n_events, [(1.0, 11.0)], .2)
        self.assertEqual(len(matched), 6)
        self.assertFalse(un_p)
        self.assertFalse(un_n)
        summary = residual_summary(matched)
        self.assertAlmostEqual(summary["median_absolute_ms"], 30.0, places=6)
        states = state_metrics(p_state, n_state, valid, 100.0)
        self.assertGreater(states["state_agreement"], .97)
        self.assertLess(states["motion_iou"], 1.0)

    def test_no_events_is_insufficient(self) -> None:
        time_s = np.arange(0.0, 4.0, .01)
        speed = np.zeros(len(time_s))
        valid = np.ones(len(time_s), dtype=bool)
        events, _state = detect_events(time_s, speed, valid, .7, .3, .1, .2)
        self.assertEqual(events, [])
        self.assertEqual(residual_summary([])["count"], 0)


if __name__ == "__main__":
    unittest.main()
