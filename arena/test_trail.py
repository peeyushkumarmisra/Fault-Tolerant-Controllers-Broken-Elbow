"""
test_trail.py
What:  Checks the shapes drawn into Gazebo: they stand in the right place and match the score.
Core:  none
Shell: the tests
"""

import numpy as np
import pytest

from arena.places import arm_places
from arena.trail import line_marker, marker_list, old_line, to_world, tube_marker, turn_z_to
from controllers.shared.arm import load_params
from evaluation.scores import retrace_error

PARAMS = load_params()


def rotate(quaternion, vector) -> np.ndarray:
    """Purpose: turns a vector by a (w, x, y, z) quaternion."""
    w, *axis = quaternion
    axis = np.array(axis)
    return vector + 2 * np.cross(axis, np.cross(axis, vector) + w * vector)


@pytest.mark.parametrize("live", range(10))
def test_block_lands_on_its_place(live):
    """Purpose: the block's own origin and its x axis go where the decagon puts the arm."""
    place = arm_places(PARAMS, live)[live]
    origin, ahead = to_world(np.array([[0.0, 0.0, 0.0], [1.0, 0.0, 0.0]]), place)
    assert origin == pytest.approx([place["place_x"], place["place_y"], 0.0])
    facing = [np.cos(place["facing"]), np.sin(place["facing"]), 0.0]
    assert ahead - origin == pytest.approx(facing)


@pytest.mark.parametrize("direction", [[0, 0, 1], [0, 0, -1], [1, 0, 0], [0.3, -0.5, 0.8]])
def test_tube_points_the_right_way(direction):
    """Purpose: Gazebo's tube stands on z; after the turn it must lie along the direction."""
    direction = np.array(direction, dtype=float)
    turned = rotate(turn_z_to(direction), np.array([0.0, 0.0, 1.0]))
    assert turned == pytest.approx(direction / np.linalg.norm(direction))


def test_old_line_ends_at_the_safe_ball():
    """Purpose: the tube stops exactly where the score stops counting."""
    shoulder, radius = np.array([0.0, 0.0, 1.0]), 1.0
    elbow0, hand0 = np.array([1.2, 0.0, 1.0]), np.array([2.0, 0.0, 1.0])
    start, end = old_line(elbow0, hand0, shoulder, radius)
    assert start == pytest.approx(hand0)
    assert end == pytest.approx([1.0, 0.0, 1.0])


def test_link_lying_on_the_tube_scores_zero():
    """Purpose: a dead link anywhere along the drawn tube is a perfect retrace."""
    shoulder, radius = np.array([0.0, 0.0, 1.0]), 0.5
    elbow0, hand0 = np.array([0.9, 0.3, 0.6]), np.array([1.6, 0.6, 0.2])
    start, end = old_line(elbow0, hand0, shoulder, radius)
    step = (end - start) * 0.4
    error = retrace_error(elbow0, hand0, elbow0 + step, hand0 + step, shoulder, radius, 20)
    assert error == pytest.approx(0.0, abs=1e-9)


def test_safe_hand_draws_no_tube():
    """Purpose: if the hand is already inside the safe ball, there is nothing to retrace."""
    assert old_line([0.2, 0, 1], [0.5, 0, 1], [0, 0, 1], 1.0) is None


def test_marker_text_has_every_point():
    """Purpose: the text Gazebo reads holds all points, and the list wraps each marker."""
    count = 7
    points = np.random.default_rng(0).random((count, 3))
    line = line_marker("wanted", 1, points, (0, 0, 1, 1))
    tube = tube_marker("old", 1, [0, 0, 0], [1, 1, 1], 0.05, (1, 1, 0, 0.5))
    assert line.count("point {") == count
    assert "type: CYLINDER" in tube
    assert marker_list([line, tube]).count("marker {") == len([line, tube])


def test_bad_shapes_are_refused():
    """Purpose: shapes that make no sense stop with a clear message."""
    with pytest.raises(ValueError):
        line_marker("wanted", 1, [[0, 0, 0]], (0, 0, 1, 1))
    with pytest.raises(ValueError):
        turn_z_to([0, 0, 0])
    with pytest.raises(ValueError):
        old_line([1, 0, 0], [1, 0, 0], [0, 0, 0], 0.5)
