import numpy as np

from exoskeleton.check_replant import main, reset_landings, swing_targets


def test_swing_arc_stays_in_plane():
    normal = np.array([1.0, 0.0, 0.2])
    start = np.array([0.0, 0.0, 0.04])
    end = np.array([0.0, 0.02, 0.04])
    arc = swing_targets(start, end, normal)
    np.testing.assert_allclose(arc[[0, -1]], [start, end], atol=1e-12)
    np.testing.assert_allclose((arc - start) @ normal, 0, atol=1e-12)
    assert np.isclose(arc[:, 2].max(), 0.07)


def test_landing_intersects_both_planes():
    tilted = [(np.zeros(3), np.array([1, 0, 1]))]
    level = [(np.array([0, 2, 0]), np.array([0, 1, 0]))]
    np.testing.assert_allclose(reset_landings(tilted, level, 0.04), [[-0.04, 2, 0.04]])
    assert reset_landings(tilted, tilted, 0.04) is None


def test_replant_screen(capsys):
    main()
    report = capsys.readouterr().out
    assert report.count("True") == 8
    assert "Level reset candidates: 40; endpoint matches at both poses: 0" in report
