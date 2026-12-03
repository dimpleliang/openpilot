# dimpleliang/ars510: pre-unload for curve exits (12/02).
#
# Problem (driver: 'exiting a curve, the wheel returns to centre slowly'): when the LTA angle command starts to unwind,
# the wheel stays put for ~0.4 s (p90 0.67 s) and only then returns. Logs (25 routes, 18.8 h) show why: in a curve the
# EPS holds the wheel with torque against the tyres' self-aligning torque, and before the wheel can come back that
# torque has to fall by roughly 450 units. The EPS changes its torque at only ~1100 units/s, and a larger angle error
# does not make it faster (corr 0.18), so pushing the command further does not help.
#
# What does help is starting that torque ramp earlier. Natural experiment in the same logs (35 unwinds): with no
# inward error before the fast unwind the wheel waited 0.35 s; where the command had already sat 1-3 deg inside the
# wheel angle for 0.25-0.5 s the wheel answered at once (corr -0.85). And when the command sits 1-3 deg inside a still
# wheel, the torque starts falling within 0.05 s at ~1075/s while the wheel moves only 0.4 deg in 0.25 s (71 cases).
# Held longer than ~0.5 s the wheel does start to return on its own, so the pre-unload is short and bounded.
#
# Method: the model's plan predicts the command 0.4-0.6 s ahead (corr 0.91). When the plan says the command will unwind
# by >= MIN_UNWIND_DEG within PLAN_HORIZON s while the wheel is holding in a curve, command a point INWARD_DEG inside
# the angle the wheel had at that moment (latched, so it cannot chase the wheel) for at most MAX_ON_FRAMES. Turn-in,
# straights and the size of the planner's command are untouched; the car controller's rate limits and the panda
# checks apply as before.
#
# 12/03: OFF BY DEFAULT. First drive with it (5feb82f, 5.6 h steering, 291 activations): the EPS torque did fall
# (median 427 in activations >= 0.25 s, wheel moving 0.3 deg), but the wait at the start of an unwind was not shorter
# (0.27 s with pre-unload, n 10, against 0.18 s without, n 12), and in 40 activations the plan did not unwind and the
# wheel came in ~1.3 deg (max 3.3). The natural experiment above most likely had cause and effect reversed (the
# command already sitting inside the wheel angle was the unwind beginning). Kept for analysis only: runs only when
# PRE_UNLOAD_ON_FILE exists and PRE_UNLOAD_OFF_FILE does not (both read at start).
import os
import numpy as np

PRE_UNLOAD_OFF_FILE = '/data/ars510_no_pre_unload'
PRE_UNLOAD_ON_FILE = '/data/ars510_pre_unload'

PLAN_NOW_T = 0.3         # s, plan time whose curvature matches the command being sent now (corr 0.996 in logs)
PLAN_HORIZON = 0.6       # s, look this much further for the coming unwind
MIN_UNWIND_DEG = 2.0     # predicted unwind that starts the pre-unload
KEEP_UNWIND_DEG = 1.0    # ... and below which a running one is dropped (hysteresis against prediction flicker)
MIN_PLAN_ANGLE_DEG = 4.0   # the plan itself must be in a curve now
INWARD_DEG = 2.0         # command this far inside the latched wheel angle (logs: 1-3 deg ramps the torque at full rate)
MAX_ON_FRAMES = 35       # 0.35 s at 100 Hz: about the time the torque needs to reach the point where the wheel moves
LOCKOUT_TIMEOUT_FRAMES = 100  # after a pre-unload that ran its full time without the unwind arriving: 1.0 s
LOCKOUT_SHORT_FRAMES = 20     # after any other end: 0.2 s
MIN_ANGLE_DEG = 8.0      # only in a curve
MAX_WHEEL_RATE = 5.0     # deg/s, only while the wheel is holding (not turning in, not already returning)
MAX_DRIVER_TORQUE = 150  # the override threshold in the car controller
CMD_AHEAD_MAX_DEG = 0.5  # the planner's command may not be asking for more angle than the wheel has (turn-in)
TURN_IN_END_DEG = 1.0    # a running pre-unload ends once the planner asks for this much more than the latched wheel angle,
                         # so the command is never held more than INWARD_DEG + TURN_IN_END_DEG = 3 deg from the planner's
V_MIN = 4.0              # m/s
V_MAX = 70 / 3.6         # m/s, no unwind events above ~60 km/h in the logs, so not applied there


def predicted_unwind_deg(plan_t, plan_yaw_rate, v_ego: float, deg_per_curv: float) -> float:
  # How many degrees of steering the plan takes off between PLAN_NOW_T and PLAN_NOW_T + PLAN_HORIZON (> 0: unwinding).
  # 0 when the plan is unusable or is not in a curve now.
  if len(plan_t) < 2 or len(plan_t) != len(plan_yaw_rate) or plan_t[-1] < PLAN_NOW_T + PLAN_HORIZON:
    return 0.0
  v = max(float(v_ego), 1.0)
  k_now = float(np.interp(PLAN_NOW_T, plan_t, plan_yaw_rate)) / v
  k_fut = float(np.interp(PLAN_NOW_T + PLAN_HORIZON, plan_t, plan_yaw_rate)) / v
  a_now, a_fut = abs(k_now) * deg_per_curv, abs(k_fut) * deg_per_curv
  if not np.isfinite(a_now + a_fut) or a_now < MIN_PLAN_ANGLE_DEG:
    return 0.0
  # through centre and out the other side counts as unwinding all the way
  return a_now - a_fut if k_now * k_fut >= 0 else a_now + a_fut


class PreUnload:
  def __init__(self):
    self.enabled = os.path.exists(PRE_UNLOAD_ON_FILE) and not os.path.exists(PRE_UNLOAD_OFF_FILE)
    self.reset()

  def reset(self):
    self.active = False
    self.on_frames = 0
    self.lockout = 0
    self.target = 0.0
    self.end_reason = ''  # why the last pre-unload ended (for replay statistics)

  def _end(self, reason: str, lockout: int):
    self.active = False
    self.end_reason = reason
    self.lockout = lockout

  def update(self, lat_active: bool, v_ego: float, measured_deg: float, wheel_rate: float, driver_torque: float,
             cmd_deg: float, unwind_deg: float) -> float:
    # Returns the steering angle command to send: cmd_deg, or the latched inward target while pre-unloading.
    if self.lockout > 0:
      self.lockout -= 1
    ok = self.enabled and lat_active and V_MIN < v_ego < V_MAX and abs(driver_torque) < MAX_DRIVER_TORQUE

    if not self.active:
      if ok and self.lockout == 0 and unwind_deg >= MIN_UNWIND_DEG and abs(measured_deg) > MIN_ANGLE_DEG and \
         measured_deg * cmd_deg > 0 and abs(wheel_rate) < MAX_WHEEL_RATE and \
         abs(measured_deg) - INWARD_DEG < abs(cmd_deg) <= abs(measured_deg) + CMD_AHEAD_MAX_DEG:
        self.active = True
        self.on_frames = 0
        self.target = float(np.sign(measured_deg) * (abs(measured_deg) - INWARD_DEG))
      else:
        return cmd_deg

    self.on_frames += 1
    if not ok:
      self._end('conditions', LOCKOUT_SHORT_FRAMES)
    elif cmd_deg * self.target <= 0 or abs(cmd_deg) <= abs(self.target):
      self._end('unwind arrived', LOCKOUT_SHORT_FRAMES)  # the planner's own command is now further in: hand back
    elif abs(cmd_deg) > abs(self.target) + INWARD_DEG + TURN_IN_END_DEG:
      self._end('turning in', LOCKOUT_SHORT_FRAMES)  # the planner now wants clearly more angle: never hold it back
    elif unwind_deg < KEEP_UNWIND_DEG:
      self._end('prediction gone', LOCKOUT_SHORT_FRAMES)
    elif self.on_frames > MAX_ON_FRAMES:
      self._end('timeout', LOCKOUT_TIMEOUT_FRAMES)
    return self.target if self.active else cmd_deg
