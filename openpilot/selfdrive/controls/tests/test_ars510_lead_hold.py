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
from openpilot.selfdrive.controls.radard import (HOLD_FRAMES, HOLD_MAX_PROB, HOLD_MAX_Y, KalmanParams, Track, get_lead)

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
