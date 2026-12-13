import numpy as np

from exoskeleton.m1_replay import benchmark_targets, replay, summarize


def test_nominal_replay_reports_the_failed_swing():
    model, trace, config, abort = replay(benchmark_targets(), 0.002)
    summary = summarize(model, trace, config, abort)
    assert summary["completed"]
    assert summary["gates"]["G01"] == "PASS"
    assert summary["gates"]["G05"] == "FAIL"
    assert summary["gates"]["G08"] == "NOT RUN"
    assert summary["metrics"]["mid_swing_clearance_m"][5] < 0.020
    assert np.allclose([row["external_generalized"] for row in trace], 0)
    assert np.allclose([row["external_body"] for row in trace], 0)
