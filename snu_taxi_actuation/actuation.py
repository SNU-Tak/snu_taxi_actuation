"""(accel, curvature) -> lower-controller command. Pure logic, no ROS (unit-tested).

Every local planner publishes the same PlannerCommand (accel, curvature, stop_request).
This layer is the only place that knows the vehicle:

* curvature -> counter-phase 4WS wheel angles (turn centre on the mid-axle line),
* accel -> a speed reference integrated from the commanded accelerations, sent as
  v_target / accel. The speed PI towards that reference is off by default
  (speed_kp = speed_ki = 0): speed feedback lives in the planners (the RL policy
  observes speed every decision, the sampling planner has a speed feedback term), the
  mini simulator applies the commanded acceleration as is, and a second speed loop
  here over-braked on flat road. This layer passes the commanded acceleration on.
* grade feedforward: the lower controller's pedal map is for flat ground, so the
  along-track gravity g sin(pitch) is taken off the accel command. pitch is the
  body pitch from odometry, so braking nose-dive reads as downhill (known limit).
"""
import math
from dataclasses import dataclass

GRAVITY = 9.81


@dataclass
class ActuationConfig:
    wheelbase: float = 2.5             # [m]
    delta_max: float = math.radians(30.0)
    v_max: float = 10.0                # [m/s] speed reference ceiling
    a_max: float = 8.0                 # [m/s^2] |accel| accepted from the planner
    speed_kp: float = 0.0              # [1/s]   speed PI, off by default (see the module doc)
    speed_ki: float = 0.0              # [1/s^2]
    i_limit: float = 2.0               # [m/s^2] cap of the integral term (anti-windup)
    i_band: float = 0.5                # [m/s] no integration while the car lags the reference by more than
                                       # this (hard acceleration): the integral is for grades / pedal-map
                                       # bias. Overspeed (car above the reference) always integrates, so a
                                       # steep downhill gets the braking it needs.
    v_ref_window: float = 1.0          # [m/s] the reference stays this close to the measured speed
    hard_brake: float = -5.0           # [m/s^2] at or below this, request a full stop
    speed_cap: float = 0.0             # [m/s] common speed cap (all planners): at or above it the planner's
                                       # accel command is cut to <= 0. 0 = off
    grade_compensation: bool = True
    grade_gain: float = 0.78           # feedforward = gain * g * sin(pitch). Measured 2026-11-30: the zoox
                                       # feels 0.72-0.81 of g sin(odometry pitch) on +6.3 / -11.1 / +19 / -25 %
                                       # (eval/results/actuation_char/chain_bench_steep_20261130); 1.0 over-
                                       # braked downhill and over-pushed uphill by up to 0.5 m/s^2
    max_grade_pitch: float = math.radians(25.0)   # clip of the pitch used for the feedforward
    downhill_fade_speed: float = 2.0   # [m/s] downhill feedforward ramps in from 0 at standstill: there a
                                       # brake command just holds the car instead of balancing gravity


@dataclass
class ActuationOutput:
    delta_f: float = 0.0               # [rad] wheel left +
    delta_r: float = 0.0
    v_target: float = 0.0              # [m/s]
    accel: float = 0.0                 # [m/s^2] feedforward + speed feedback
    stop_request: bool = True


def symmetric_4ws(kappa, wheelbase, delta_max):
    """Curvature [1/m, left +] -> (delta_f, delta_r) [rad, wheel left +] for counter-phase 4WS:
    kappa = 2 tan(delta_f) / L, delta_r = -delta_f."""
    d = math.atan(kappa * wheelbase / 2.0)
    d = max(-delta_max, min(delta_max, d))
    return d, -d


def curvature_limit(wheelbase, delta_max):
    """Largest curvature the steering can reach [1/m]."""
    return 2.0 * math.tan(delta_max) / wheelbase


class Actuator:
    def __init__(self, cfg=None):
        self.cfg = cfg or ActuationConfig()
        self.reset()

    def reset(self):
        self.v_ref = None
        self.i_err = 0.0

    def step(self, accel, curvature, stop_request, v, dt, pitch=0.0):
        """One control tick. ``accel``/``curvature`` = the planner's latest command (None = no
        valid command), ``v`` = measured speed [m/s], ``dt`` = time since the previous tick [s],
        ``pitch`` = body pitch [rad], ROS convention (> 0 = nose down = downhill when driving forward)."""
        c = self.cfg
        if accel is None or stop_request:
            self.reset()
            return ActuationOutput()
        a = max(-c.a_max, min(c.a_max, accel))
        if c.speed_cap > 0.0 and v >= c.speed_cap:
            a = min(a, 0.0)
        dt = max(0.0, min(dt, 0.2))
        # The reference continues from the previous tick (restarting at the measured speed let a downhill
        # grade push the car past the limit one decision at a time) but is kept within v_ref_window of the
        # measured speed so it cannot wind up.
        v_ref = v if self.v_ref is None else max(v - c.v_ref_window, min(v + c.v_ref_window, self.v_ref))
        v_ref = max(0.0, min(c.v_max, v_ref + a * dt))
        self.v_ref = v_ref
        # At the speed ceiling (or at standstill) the reference no longer follows the command, so neither
        # does the feedforward: otherwise a positive accel keeps pushing past v_max (downhill overshoot).
        a_ff = 0.0 if (a > 0.0 and v_ref >= c.v_max) or (a < 0.0 and v_ref <= 0.0) else a
        err = v_ref - v
        if c.speed_ki > 0.0:
            lim = c.i_limit / c.speed_ki
            if err < c.i_band:
                self.i_err = max(-lim, min(lim, self.i_err + err * dt))
        stop = a <= c.hard_brake or (v_ref < 0.05 and v < 0.2 and a <= 0.0)
        if stop:
            self.i_err = 0.0
        grade = 0.0
        if c.grade_compensation:
            grade = c.grade_gain * GRAVITY * math.sin(
                max(-c.max_grade_pitch, min(c.max_grade_pitch, pitch)))
            if grade > 0.0 and c.downhill_fade_speed > 0.0:
                grade *= min(1.0, max(v, 0.0) / c.downhill_fade_speed)
        df, dr = symmetric_4ws(curvature, c.wheelbase, c.delta_max)
        return ActuationOutput(delta_f=df, delta_r=dr, v_target=v_ref,
                               accel=a_ff + c.speed_kp * err + c.speed_ki * self.i_err - grade,
                               stop_request=stop)
