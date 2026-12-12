"""Lead hold (dimpleliang/ars510, from ds-sebastian research doc 14): keep the radar track radard followed on the previous
frame while the camera is unsure, for at most 3 s."""
import sys
import types

# Params needs the compiled libparams_c (absent on a dev Mac); radard only needs the name at import time.
if 'openpilot.common.params' not in sys.modules:
  try:
    import openpilot.common.params  # noqa: F401
  except OSError:
    _m = types.ModuleType('openpilot.common.params')
    _m.Params = type('Params', (), {})
    sys.modules['openpilot.common.params'] = _m

# Same for the compiled msgq / cereal bindings: get_lead() never touches them.
from unittest.mock import MagicMock  # noqa: E402
for _name in ('msgq', 'msgq.visionipc', 'openpilot.cereal.messaging', 'openpilot.common.swaglog'):
  try:
    __import__(_name)
  except Exception:
    sys.modules[_name] = MagicMock()

from types import SimpleNamespace

from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.radard import (HOLD_FRAMES, HOLD_JUMP_D_M, HOLD_JUMP_Y_M, HOLD_MAX_PROB, HOLD_MAX_Y, KEEP_FARTHER_M,
                                                 KEEP_FARTHER_STOP_M, KEEP_FARTHER_STOP_V, KEEP_LAT_M, KEEP_LAT_SLOW_M, KEEP_LAT_SLOW_V,
                                                 MATCH_MIN_M, KalmanParams, Track, get_lead, match_vision_to_track)

CP = SimpleNamespace(brand='toyota')
CP_SP = SimpleNamespace(flags=0)


def _track(ident=5, d=40., y=0.3, v_rel=0.):
  t = Track(ident, 20., KalmanParams(DT_MDL))
  t.update(d, y, v_rel, 20. + v_rel)
  return t


def _lead_msg(x=40.):
  arr = lambda v: [v] * 5  # noqa: E731
  return SimpleNamespace(x=arr(x), xStd=arr(1.), y=arr(-0.3), yStd=arr(0.5), v=arr(20.), vStd=arr(1.), a=arr(0.), aStd=arr(0.5),
                         prob=0.3)


def _lead(track, prob, hold_frames=0, keep_id=5):
  box = [False]
  out = get_lead(20., True, {track.identifier: track} if track is not None else {}, _lead_msg(), 20., prob, CP, CP_SP,
                 low_speed_override=False, keep_id=keep_id, hold_frames=hold_frames, hold_out=box)
  return out, box[0]


def test_holds_radar_lead_while_camera_unsure():
  out, held = _lead(_track(), prob=0.2)
  assert held and out['present'] and out['radar'] and out['radarTrackId'] == 5


def test_confident_camera_lead_wins():
  # prob above the hold gate: normal matching, nothing held
  _, held = _lead(_track(), prob=HOLD_MAX_PROB + 0.05)
  assert not held


def test_hold_ends_after_three_seconds():
  assert _lead(_track(), prob=0.2, hold_frames=HOLD_FRAMES - 1)[1]
  out, held = _lead(_track(), prob=0.2, hold_frames=HOLD_FRAMES)
  assert not held and not out['present']


def test_track_gone_or_out_of_path_is_not_held():
  assert not _lead(None, prob=0.2)[1]
  assert not _lead(_track(y=HOLD_MAX_Y + 0.5), prob=0.2)[1]


def test_nothing_held_without_a_previous_track():
  out, held = _lead(_track(), prob=0.2, keep_id=None)
  assert not held and not out['present']


def _lead_prev(track, prev_lead, prob=0.2):
  box = [False]
  out = get_lead(20., True, {track.identifier: track}, _lead_msg(), 20., prob, CP, CP_SP, low_speed_override=False, keep_id=5, hold_frames=0,
                 hold_out=box, prev_lead=prev_lead)
  return out, box[0]


def test_hold_requires_the_track_to_continue_the_previous_lead():
  t = _track(d=40., y=0.3, v_rel=0.)
  assert _lead_prev(t, (40., 0.3, 0.))[1]  # same place: held
  assert _lead_prev(t, (40. + HOLD_JUMP_D_M - 0.5, 0.3, 0.))[1]  # small move: held
  assert not _lead_prev(t, (40. + HOLD_JUMP_D_M + 0.5, 0.3, 0.))[1]  # the radar jumped to another object in range
  assert not _lead_prev(t, (40., 0.3 - HOLD_JUMP_Y_M - 0.3, 0.))[1]  # ... or sideways
  assert _lead_prev(t, None)[1]  # no previous lead known: the old behaviour


def test_hold_continuity_uses_the_closing_speed():
  t = _track(d=40., y=0.3, v_rel=0.)
  # previous lead 4 m farther but closing at 80 m/s: predicted one cycle later = 40 m, so the track is continuous
  assert _lead_prev(t, (40. + 4., 0.3, -80.))[1]


def _farther_lead(v_ego, track_d, vision_d):
  # camera lead at vision_d, the radar track (the previous lead, keep_id) at track_d
  t = _track(d=track_d, y=0.3)
  msg = _lead_msg(x=vision_d + 1.52)
  msg.v = [v_ego] * 5  # the camera lead moves with ego, so the speed check passes and only the distance rule decides
  box = [False]
  return get_lead(v_ego, True, {t.identifier: t}, msg, v_ego, 0.9, CP, CP_SP, low_speed_override=False, keep_id=5, hold_frames=0, hold_out=box)


def test_radar_may_be_farther_than_camera_only_when_stopped():
  far = KEEP_FARTHER_M + 4.  # farther than the moving rule allows, within the stopped one
  assert far < KEEP_FARTHER_STOP_M
  assert _farther_lead(0.5, 20. + far, 20.)['radar']  # stopped: radar track kept
  assert not _farther_lead(KEEP_FARTHER_STOP_V + 0.5, 20. + far, 20.)['radar']  # moving: the camera lead takes over
  assert not _farther_lead(0.5, 20. + KEEP_FARTHER_STOP_M + 1., 20.)['radar']  # even stopped, not beyond the wider limit


def _match(track_d, vision_d, v_ego=20., track_y=0.3, keep=False):
  # camera lead at vision_d (moving with ego), one radar track at track_d; keep=True makes it the previous lead
  t = _track(d=track_d, y=track_y)
  msg = _lead_msg(x=vision_d + 1.52)
  msg.v = [v_ego] * 5
  return match_vision_to_track(v_ego, msg, {t.identifier: t}, keep_id=5 if keep else None)


def test_match_window_widens_with_range():
  # 40 m and nearer: 25 % as before
  assert _match(40. + 9.5, 40.) is not None and _match(40. + 10.5, 40.) is None
  # 80 m: 30 % (the camera reads far leads ~26 % short)
  assert _match(80. + 23.5, 80.) is not None and _match(80. + 24.5, 80.) is None


def test_match_floor_is_three_metres():
  assert _match(8. + MATCH_MIN_M - 0.5, 8.) is not None
  assert _match(8. + MATCH_MIN_M + 0.5, 8.) is None  # the stock 5 m floor accepted this one


def test_kept_lead_lateral_window_wider_only_below_highway_speed():
  # keep path only: the track is 9 m nearer than the camera range at 30 m (outside the match window, inside the keep window)
  off = KEEP_LAT_M + 0.3
  assert off < KEEP_LAT_SLOW_M
  y = 0.3 + off  # lead.y = -0.3 in _lead_msg, so |yRel + y| = off
  assert _match(30. - 9., 30., v_ego=KEEP_LAT_SLOW_V - 5., track_y=y, keep=True) is not None
  assert _match(30. - 9., 30., v_ego=KEEP_LAT_SLOW_V + 5., track_y=y, keep=True) is None
