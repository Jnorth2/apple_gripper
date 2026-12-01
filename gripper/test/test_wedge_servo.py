"""Wedge servo controller: choose_wedge_twist() and GraspController.wedge_servo_twist()."""
import os
import sys
from types import SimpleNamespace

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'gripper'))
from air_functions import (center_of_rotation, choose_wedge_twist,  # noqa: E402, I100
                           net_air_pressure, wedge_of_axes)

GRIPPER_HEIGHT = 0.19
ONE_CUP = [223.0, 1000.0, 1000.0]
TWO_CUPS = [223.0, 223.0, 1000.0]
WEDGE = wedge_of_axes(ONE_CUP, d_theta=5, gripper_height=GRIPPER_HEIGHT)
N = len(WEDGE)
MID = N // 2


# ---------------- choose_wedge_twist (pure) ----------------

def test_empty_wedge_returns_none():
    twist, idx, score = choose_wedge_twist(np.empty((0, 6)), {})
    assert twist is None and idx is None and score.shape == (0,)


def test_picks_highest_product_and_scales_by_speed():
    w = np.linspace(0.1, 1.0, N)
    twist, idx, score = choose_wedge_twist(WEDGE, {'a': w, 'b': np.ones(N)}, speed=0.3)
    assert idx == N - 1
    assert np.allclose(twist, 0.3 * WEDGE[N - 1])
    assert np.allclose(score, w)


def test_zero_weight_vetoes_axis():
    pressure = np.zeros(N)
    pressure[MID] = 1.0
    pressure[MID + 1] = 0.9
    collision = np.ones(N)
    collision[MID] = 0.0                          # best pressure axis is blocked
    _, idx, _ = choose_wedge_twist(WEDGE, {'pressure': pressure, 'collision': collision})
    assert idx == MID + 1


def test_gain_zero_switches_term_off_and_gain_sharpens():
    pressure = np.full(N, 0.5)
    pressure[MID] = 1.0
    manip = np.full(N, 0.5)
    manip[0] = 1.0
    _, idx, _ = choose_wedge_twist(WEDGE, {'pressure': pressure, 'manipulability': manip},
                                   gains={'manipulability': 0.0})
    assert idx == MID
    _, idx, _ = choose_wedge_twist(WEDGE, {'pressure': pressure, 'manipulability': manip},
                                   gains={'pressure': 1.0, 'manipulability': 3.0})
    assert idx == 0


def test_below_min_score_returns_none():
    twist, idx, score = choose_wedge_twist(WEDGE, {'collision': np.full(N, 0.01)},
                                           min_score=0.05)
    assert twist is None and idx is None and np.allclose(score, 0.01)


def test_weights_clipped_and_shape_checked():
    _, _, score = choose_wedge_twist(WEDGE, {'a': np.full(N, 2.0)})
    assert np.allclose(score, 1.0)
    with pytest.raises(ValueError):
        choose_wedge_twist(WEDGE, {'a': np.ones(N - 1)})


# ---------------- GraspController.wedge_servo_twist (fake node, needs ROS env) -------------

PARAMS = {'servo_d_theta': 5.0, 'servo_wedge_angle': 60.0, 'servo_weight_type': 'gaussian',
          'servo_gain_pressure': 1.0, 'servo_gain_collision': 1.0,
          'servo_gain_manipulability': 0.5, 'servo_min_score': 0.05}
KP = 2.0 / 800


class _Log:

    def __init__(self):
        self.msgs = []

    def info(self, m, **_):
        self.msgs.append(m)

    warn = info


def _node(pressures, collision=None, manip=None):
    log = _Log()
    node = SimpleNamespace(
        air_averages=pressures, GRIPPER_HEIGHT=GRIPPER_HEIGHT, KP=KP, ENGAGEMENT_THRESHOLD=600,
        get_logger=lambda: log,
        get_parameter=lambda n: SimpleNamespace(value=PARAMS[n]),
        avf_collision_weights=collision or (lambda w: np.ones(len(w))),
        manipulability_weights=manip or (lambda w: np.ones(len(w))),
        _log_weights=lambda *a: None)
    return node, log


def _servo(node):
    gc = pytest.importorskip('grasp_controller')
    return gc.GraspController.wedge_servo_twist(node)


def test_servo_one_cup_picks_best_axis_at_current_speed():
    twist, reason = _servo(_node(ONE_CUP)[0])
    speed = KP * np.linalg.norm(net_air_pressure(ONE_CUP))
    assert reason == 'ok'
    assert np.allclose(twist, speed * WEDGE[MID])        # best pressure axis, same speed as before


def test_servo_steers_away_from_blocked_axis():
    def collision(w):
        c = np.ones(len(w))
        c[len(w) // 2] = 0.0
        return c
    twist, reason = _servo(_node(ONE_CUP, collision=collision)[0])
    speed = KP * np.linalg.norm(net_air_pressure(ONE_CUP))
    assert reason == 'ok'
    assert not np.allclose(twist, speed * WEDGE[MID])
    assert any(np.allclose(twist, speed * WEDGE[i]) for i in (MID - 1, MID + 1))


def test_servo_all_blocked_is_low_score():
    twist, reason = _servo(_node(ONE_CUP, collision=lambda w: np.zeros(len(w)))[0])
    assert twist is None and reason == 'low_score'


def test_servo_no_wedge_reasons():
    assert _servo(_node([1000.0, 1000.0, 1000.0])[0]) == (None, 'no_cups')
    assert _servo(_node([700.0, 1000.0, 1000.0])[0]) == (None, 'no_cups')   # above 600
    assert _servo(_node([223.0, 223.0, 223.0])[0]) == (None, 'all_cups')
    assert _servo(_node([500.0, 500.0, 500.0])[0]) == (None, 'all_cups')    # all below 600


def test_servo_uses_controller_threshold():
    # 500 hPa is engaged for the controller (600): the wedge must agree (no 'no_cups' gap) and
    # pivot about that cup, not the ring center
    pressures = [500.0, 1000.0, 1000.0]
    twist, reason = _servo(_node(pressures)[0])
    assert reason == 'ok'
    wedge = wedge_of_axes(pressures, d_theta=5, gripper_height=GRIPPER_HEIGHT,
                          engage_threshold=600)
    speed = KP * np.linalg.norm(net_air_pressure(pressures))
    assert np.allclose(twist, speed * wedge[len(wedge) // 2])
    cup_a = 0.032 * np.array([np.cos(np.pi / 3), np.sin(np.pi / 3), 0.0])
    tool0 = np.array([0.0, 0.0, -GRIPPER_HEIGHT])
    v, w = twist[:3], twist[3:]
    assert np.allclose(v + np.cross(w, cup_a - tool0), 0, atol=1e-3)   # cup A stays put


def test_threshold_is_passed_through():
    pressures = [500.0, 1000.0, 1000.0]
    assert len(wedge_of_axes(pressures, d_theta=5)) == 0                        # default 400
    assert len(wedge_of_axes(pressures, d_theta=5, engage_threshold=600)) == N
    assert center_of_rotation(pressures) == (0, 0)
    assert center_of_rotation(pressures, engage_threshold=600) == (0.016, 0.0277)


def test_servo_two_cups_uses_narrow_wedge():
    seen = {}

    def collision(w):
        seen['n'] = len(w)
        return np.ones(len(w))
    twist, reason = _servo(_node(TWO_CUPS, collision=collision)[0])
    assert reason == 'ok' and seen['n'] == 13           # +-30 deg at 5 deg spacing
