import numpy as np
from judge import distance, legs, length, middle, not_less, not_more


def test_distance_is_to_the_cell_edge():
    xy = np.array([[0.0, 0.0], [0.1, 0.0]])
    assert np.allclose(distance(xy, np.array([[0.1, 0.05]]), 0.005), [np.hypot(0.095, 0.045), 0.045])


def test_length_and_middle():
    xy = np.array([[x, 0.0] for x in np.arange(0, 0.401, 0.05)])
    assert abs(length(xy) - 0.4) < 1e-9
    assert len(middle(xy)) == 5  # 0.10 ~ 0.30


def test_legs_split_by_goal_and_gap():
    r = [dict(t=t, goal_x=g, goal_y=0) for t, g in ((0, 1), (1, 1), (2, 2), (9, 2))]
    assert legs(r) == [0, 0, 1, 2]


def test_tolerances():
    assert not_less([-0.001, 0.001, -0.002])[0] and not not_less([-0.01, -0.011, -0.009])[0]
    assert not_more(6, 0) is False and not_more(4, 0) and not_more(70, 65)
