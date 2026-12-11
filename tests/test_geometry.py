import numpy as np
import pytest

from exoskeleton.geometry import capture_point, contact_hull, static_margin


def test_regular_hexagon():
    theta = np.arange(6) * np.pi / 3
    radius = 0.6
    feet = radius * np.column_stack((np.cos(theta), np.sin(theta)))
    assert static_margin(feet[[3, 5, 1, 0, 4, 2]], (0, 0)) == pytest.approx(
        radius * np.cos(np.pi / 6))
    assert static_margin(feet[1:], (0, 0)) == pytest.approx(radius / 2)


def test_quadruped_lifted_corner_and_displaced_com():
    feet = [(-1, -1), (-1, 1), (1, -1)]
    assert static_margin(feet, (0, 0)) == 0
    assert static_margin(feet, (-0.5, -0.5)) == pytest.approx(0.5)
    assert static_margin(feet, (0.5, 0.5)) == pytest.approx(-np.sqrt(0.5))
    assert static_margin(feet, (2, -2)) == pytest.approx(-np.sqrt(2))


@pytest.mark.parametrize("a", [0.08, 0.15, 0.45])
def test_rectangular_six_contacts(a):
    b = 0.45
    feet = [(x, y) for x in (b, 0, -b) for y in (a, -a)]
    assert len(contact_hull(feet + [feet[0]])) == 4
    assert static_margin(feet, (0, 0)) == pytest.approx(min(a, b))
    assert static_margin(feet[1:], (0, 0)) == pytest.approx(
        a * b / np.sqrt(b**2 + 4 * a**2))


@pytest.mark.parametrize("feet", [[], [(0, 0)], [(0, 0), (0, 1)],
                                  [(0, 0), (0, 1), (0, 2), (0, 2)]])
def test_degenerate_support(feet):
    assert static_margin(feet, (0, 0)) is None


def test_capture_point():
    np.testing.assert_allclose(capture_point((1, 2), (2, -4), 9.81 / 4), [2, 0])
    with pytest.raises(ValueError):
        capture_point((1, 2), (2, -4), 0)
    with pytest.raises(ValueError):
        contact_hull([(np.nan, 0)])
