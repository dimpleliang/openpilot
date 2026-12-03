# dimpleliang/ars510: pre-unload for curve exits (lib/ars510_pre_unload.py)
import numpy as np

from openpilot.selfdrive.controls.lib import ars510_pre_unload as pu
from openpilot.selfdrive.controls.lib.ars510_pre_unload import PreUnload, predicted_unwind_deg

T = [0., 0.1, 0.3, 0.6, 0.9, 1.2]
DPK = 2700.  # steering degrees per unit curvature


def make():
  p = PreUnload()
  p.enabled = True
  return p


def hold(p, n, cmd=-30.2, meas=-30., unwind=3., v=10., rate=0., tq=0., active=True):
  return [p.update(active, v, meas, rate, tq, cmd, unwind) for _ in range(n)]


class TestPredictedUnwind:
  def test_unwinding_plan(self):
    v = 10.
    yaw = [0.11 * v / DPK * DPK / 10. * k for k in (1., 1., 1., 0.8, 0.5, 0.3)]  # curvature 0.011 falling to 0.0055 at 0.9 s
    deg = predicted_unwind_deg(T, yaw, v, DPK)
    assert np.isclose(deg, (0.011 - 0.0055) * DPK, rtol=1e-6)

  def test_steady_and_turn_in_are_not_unwinds(self):
    assert predicted_unwind_deg(T, [0.1] * 6, 10., DPK) == 0.
    assert predicted_unwind_deg(T, [0.1, 0.1, 0.1, 0.12, 0.15, 0.2], 10., DPK) < 0.

  def test_straight_plan_and_bad_plan(self):
    assert predicted_unwind_deg(T, [0.001] * 6, 10., DPK) == 0.  # plan not in a curve
    assert predicted_unwind_deg([], [], 10., DPK) == 0.
    assert predicted_unwind_deg([0., 0.5], [0.1, 0.], 10., DPK) == 0.  # plan too short
    assert predicted_unwind_deg(T, [float('nan')] * 6, 10., DPK) == 0.

  def test_through_centre(self):
    deg = predicted_unwind_deg(T, [0.05, 0.05, 0.05, 0., -0.02, -0.03], 10., DPK)
    assert np.isclose(deg, (0.005 + 0.002) * DPK)


class TestPreUnload:
  def test_latched_target_two_degrees_inside(self):
    p = make()
    out = hold(p, 5)
    assert out == [-28.] * 5 and p.active
    # the wheel starting to follow must not move the target
    assert p.update(True, 10., -29., 4., 0., -30.2, 3.) == -28.
    p = make()
    assert hold(p, 2, cmd=20.3, meas=20.) == [18., 18.]

  def test_time_limit_and_lockout(self):
    p = make()
    out = hold(p, pu.MAX_ON_FRAMES + pu.LOCKOUT_TIMEOUT_FRAMES + 5)
    assert out[:pu.MAX_ON_FRAMES] == [-28.] * pu.MAX_ON_FRAMES
    assert p.end_reason == 'timeout'
    # back to the planner's command for the whole lockout, then allowed again
    assert out[pu.MAX_ON_FRAMES:pu.MAX_ON_FRAMES + pu.LOCKOUT_TIMEOUT_FRAMES] == [-30.2] * pu.LOCKOUT_TIMEOUT_FRAMES
    assert out[-1] == -28.

  def test_hands_back_when_the_unwind_arrives(self):
    p = make()
    hold(p, 10)
    assert p.update(True, 10., -30., 0., 0., -27.5, 5.) == -27.5
    assert not p.active and p.end_reason == 'unwind arrived'

  def test_never_holds_back_a_turn_in(self):
    p = make()
    hold(p, 10)
    assert p.update(True, 10., -30., 0., 0., -31.5, 3.) == -31.5
    assert p.end_reason == 'turning in'
    # and does not start while the planner asks for more angle than the wheel has
    p = make()
    assert hold(p, 3, cmd=-31.) == [-31.] * 3

  def test_prediction_hysteresis(self):
    p = make()
    hold(p, 5)
    assert p.update(True, 10., -30., 0., 0., -30.2, 1.5) == -28.  # between keep and start thresholds: stays
    assert p.update(True, 10., -30., 0., 0., -30.2, 0.5) == -30.2
    assert p.end_reason == 'prediction gone'

  def test_start_conditions(self):
    for kw in (dict(unwind=1.9), dict(meas=-7., cmd=-7.2), dict(rate=6.), dict(rate=-6.), dict(tq=160.), dict(tq=-160.),
               dict(v=3.), dict(v=20.), dict(active=False), dict(cmd=5.), dict(cmd=-27.9)):
      p = make()
      args = dict(cmd=-30.2, meas=-30.)
      args.update(kw)
      assert hold(p, 3, **args) == [args['cmd']] * 3, kw

  def test_driver_torque_or_disengage_ends_it(self):
    p = make()
    hold(p, 5)
    assert p.update(True, 10., -30., 0., 170., -30.2, 3.) == -30.2 and p.end_reason == 'conditions'
    p = make()
    hold(p, 5)
    assert p.update(False, 10., -30., 0., 0., -30., 3.) == -30.

  def test_bounded_distance_from_the_planner(self):
    rng = np.random.default_rng(0)
    p = make()
    for _ in range(20000):
      meas = rng.uniform(-60, 60)
      cmd = meas + rng.uniform(-6, 6)
      out = p.update(True, rng.uniform(0, 25), meas, rng.uniform(-8, 8), rng.uniform(-200, 200), cmd, rng.uniform(-2, 8))
      assert abs(out - cmd) <= pu.INWARD_DEG + pu.TURN_IN_END_DEG + 1e-9

  def test_off_by_default_and_files(self, monkeypatch):
    # 12/03: opt-in. Nothing present -> off; on file -> on; off file wins
    for files, enabled in ((set(), False), ({pu.PRE_UNLOAD_ON_FILE}, True), ({pu.PRE_UNLOAD_ON_FILE, pu.PRE_UNLOAD_OFF_FILE}, False)):
      monkeypatch.setattr(pu.os.path, 'exists', lambda f, files=files: f in files)
      p = PreUnload()
      assert p.enabled == enabled
      assert hold(p, 3) == ([-28.] * 3 if enabled else [-30.2] * 3)
