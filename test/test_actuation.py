import math

import numpy as np
import pytest

from snu_taxi_actuation.actuation import ActuationConfig, Actuator, curvature_limit, symmetric_4ws
from snu_taxi_actuation.tracking import track


def test_symmetric_4ws_reaches_the_steering_limit_at_max_curvature():
    k = curvature_limit(2.5, math.radians(30.0))
    assert k == pytest.approx(0.4619, abs=1e-3)
    df, dr = symmetric_4ws(k, 2.5, math.radians(30.0))
    assert df == pytest.approx(math.radians(30.0))
    assert dr == pytest.approx(-df)
    df, _ = symmetric_4ws(5.0, 2.5, math.radians(30.0))
    assert df == pytest.approx(math.radians(30.0))
    df, dr = symmetric_4ws(-0.1, 2.5, math.radians(30.0))
    assert df < 0.0 < dr                                    # right turn: front wheels right


def test_no_command_or_stop_request_stops_and_resets():
    act = Actuator()
    act.step(1.0, 0.0, False, 3.0, 0.05)
    assert act.v_ref is not None
    for args in ((None, 0.0, False), (1.0, 0.1, True)):
        out = act.step(*args, 3.0, 0.05)
        assert out.stop_request and out.delta_f == 0.0
        assert act.v_ref is None and act.i_err == 0.0


def test_speed_reference_integrates_accel_and_stays_near_the_measured_speed():
    act = Actuator(ActuationConfig(speed_kp=1.0, speed_ki=0.0))
    v = 5.0
    for _ in range(20):                                     # 1 s of +2 m/s^2 while the car does not speed up
        out = act.step(2.0, 0.0, False, v, 0.05)
    assert out.v_target == pytest.approx(v + 1.0 + 2.0 * 0.05)   # window + one tick, not 7 m/s
    assert out.accel == pytest.approx(2.0 + 1.0 * 1.1)


def test_integral_pushes_against_a_grade_and_is_capped():
    cfg = ActuationConfig(speed_kp=0.0, speed_ki=0.5, i_limit=2.0)
    act = Actuator(cfg)
    for _ in range(400):                                    # grade: car held 0.3 m/s below the reference
        out = act.step(0.0, 0.0, False, 4.7, 0.05)
        act.v_ref = 5.0
    assert out.accel == pytest.approx(2.0)


def test_no_integral_windup_while_the_car_lags_a_hard_acceleration():
    act = Actuator(ActuationConfig(speed_kp=0.0, speed_ki=0.5))
    v = 0.0
    for _ in range(40):                                     # 2 s at +6 commanded, car only does +4
        act.step(6.0, 0.0, False, v, 0.05)
        v += 4.0 * 0.05
    assert act.i_err < 0.05                                 # ~2.2 without the band


def test_overspeed_keeps_integrating_towards_more_braking():
    act = Actuator(ActuationConfig(speed_kp=1.0, speed_ki=0.5))
    for _ in range(100):                                    # downhill: car stuck 1 m/s above the reference
        act.v_ref = 10.0
        out = act.step(0.0, 0.0, False, 11.0, 0.05)
    assert out.accel == pytest.approx(-1.0 - 2.0)            # P + the integral at its cap


def test_grade_feedforward_brakes_downhill_and_pushes_uphill():
    cfg = ActuationConfig(speed_kp=0.0, speed_ki=0.0)
    g = 9.81 * cfg.grade_gain                               # the measured share of g sin(pitch)
    pitch = math.atan(0.248)                                # 24.8 % downhill (nose down = + in ROS)
    down = Actuator(cfg).step(0.0, 0.0, False, 5.0, 0.05, pitch=pitch)
    assert down.accel == pytest.approx(-g * math.sin(pitch))
    up = Actuator(cfg).step(0.0, 0.0, False, 5.0, 0.05, pitch=-pitch)
    assert up.accel == pytest.approx(g * math.sin(pitch))
    # standstill on a downhill: no brake from the feedforward (it would only hold the car), half at 1 m/s
    assert Actuator(cfg).step(0.0, 0.0, False, 0.0, 0.05, pitch=pitch).accel == pytest.approx(0.0)
    assert Actuator(cfg).step(0.0, 0.0, False, 1.0, 0.05, pitch=pitch).accel == pytest.approx(
        -0.5 * g * math.sin(pitch))
    assert Actuator(cfg).step(0.0, 0.0, False, 0.0, 0.05, pitch=-pitch).accel == pytest.approx(
        g * math.sin(pitch))                                # uphill start: full push
    off = Actuator(ActuationConfig(speed_kp=0.0, speed_ki=0.0, grade_compensation=False))
    assert off.step(0.0, 0.0, False, 5.0, 0.05, pitch=pitch).accel == pytest.approx(0.0)


def test_grade_gain_scales_the_feedforward():
    pitch = math.atan(0.19)
    full = Actuator(ActuationConfig(speed_kp=0.0, speed_ki=0.0, grade_gain=1.0))
    measured = Actuator(ActuationConfig(speed_kp=0.0, speed_ki=0.0, grade_gain=0.78))
    a_full = full.step(0.0, 0.0, False, 5.0, 0.05, pitch=-pitch).accel
    assert measured.step(0.0, 0.0, False, 5.0, 0.05, pitch=-pitch).accel == pytest.approx(0.78 * a_full)


def test_no_push_past_the_speed_ceiling():
    act = Actuator(ActuationConfig(v_max=10.0, speed_kp=1.0, speed_ki=0.5))
    act.v_ref, act.i_err = 10.0, 4.0                        # worst case: integral at its cap
    out = act.step(1.0, 0.0, False, 11.0, 0.05)
    assert out.v_target == pytest.approx(10.0)
    assert out.accel == pytest.approx(0.0 - 1.0 + 0.5 * (4.0 - 1.0 * 0.05))   # no feedforward; P brakes, I unwinds
    act.i_err = 0.0
    assert act.step(1.0, 0.0, False, 11.0, 0.05).accel < 0.0


def test_hard_brake_and_standstill_request_a_stop():
    act = Actuator()
    assert act.step(-6.0, 0.0, False, 5.0, 0.05).stop_request
    act.reset()
    assert act.step(-1.0, 0.0, False, 0.0, 0.05).stop_request
    act.reset()
    assert not act.step(1.0, 0.0, False, 0.0, 0.05).stop_request


def test_accel_is_clipped_to_a_max():
    act = Actuator(ActuationConfig(a_max=3.0, speed_kp=0.0, speed_ki=0.0))
    assert act.step(10.0, 0.0, False, 5.0, 0.05).accel == pytest.approx(3.0)


# --- tracking


def _circle(radius, n=200, left=True):
    th = np.linspace(0.0, 1.5, n)
    y = radius * (1.0 - np.cos(th))
    return np.stack([radius * np.sin(th), y if left else -y], axis=1)


@pytest.mark.parametrize("left", [True, False])
def test_pure_pursuit_on_a_circle_gives_its_curvature(left):
    r = 20.0
    xy = _circle(r, left=left)
    n = len(xy)
    a, k, i, lat = track(xy, np.full(n, 5.0), np.zeros(n), np.zeros(n), (0.0, 0.0, 0.0), 5.0)
    assert k == pytest.approx((1.0 if left else -1.0) / r, rel=0.02)
    assert i == 0 and abs(lat) < 1e-6 and a == pytest.approx(0.0)


def test_offset_vehicle_steers_back_and_reports_lateral_error():
    xy = np.stack([np.linspace(0, 50, 101), np.zeros(101)], axis=1)
    n = len(xy)
    _, k, _, lat = track(xy, np.full(n, 5.0), np.zeros(n), np.zeros(n), (10.0, 1.0, 0.0), 5.0)
    assert lat == pytest.approx(1.0)                         # left of the path
    assert k < 0.0                                           # turn right, back onto it


def test_speed_feedback_towards_the_profile():
    xy = np.stack([np.linspace(0, 50, 101), np.zeros(101)], axis=1)
    n = len(xy)
    a, _, _, _ = track(xy, np.full(n, 6.0), np.full(n, 0.5), np.zeros(n), (0.0, 0.0, 0.0), 4.0)
    assert a == pytest.approx(0.5 + 2.0)


def test_lookahead_past_the_end_extends_the_last_segment():
    xy = np.array([[0.0, 0.0], [1.0, 0.0], [2.0, 0.0]])
    _, k, _, _ = track(xy, np.ones(3), np.zeros(3), np.zeros(3), (1.5, 0.0, 0.0), 5.0)
    assert k == pytest.approx(0.0, abs=1e-9)


def test_speed_pi_is_off_by_default_and_the_command_passes_through():
    cfg = ActuationConfig()
    assert (cfg.speed_kp, cfg.speed_ki) == (0.0, 0.0)
    act = Actuator(ActuationConfig(grade_compensation=False))
    for _ in range(40):                                     # the car lags the reference: no feedback
        out = act.step(1.0, 0.0, False, 5.0, 0.05)
    assert out.accel == pytest.approx(1.0)
    assert act.i_err == 0.0


def test_speed_cap_cuts_positive_accel_only():
    from snu_taxi_actuation.actuation import Actuator, ActuationConfig
    act = Actuator(ActuationConfig(speed_cap=8.33, grade_compensation=False))
    assert act.step(2.0, 0.0, False, 8.4, 0.05).accel <= 0.0          # at / above the cap: no throttle
    act.reset()
    assert act.step(-3.0, 0.0, False, 8.4, 0.05).accel < 0.0           # braking passes
    act.reset()
    assert act.step(2.0, 0.0, False, 8.0, 0.05).accel > 0.0            # below the cap: unchanged
    act.reset()
    off = Actuator(ActuationConfig(grade_compensation=False))
    assert off.step(2.0, 0.0, False, 8.4, 0.05).accel > 0.0            # default: off
