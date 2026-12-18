"""ars510: cut-in prediction from the radar object list (display only).

For every car in a neighbouring lane that is close to my lane, a score says how likely it is to be on my path within about
3 s. The score comes from 300 small decision trees (ars510_cutin_model.npz) that were fitted on 163 h of this car's own
drives: 646,883 samples, each with the 46 fields below and whether the car really moved onto my path within 3 s. What the
trees lean on most: distance from my path, distance outside my lane line, position relative to my lead (the gap it would
enter), and the radar's lateral speed measured against the direction of the lane.

Measured by replaying this module over the routes kept out of the fitting (3,746 segments, about 62 h of driving, engaged
or not; score >= 0.95 held for 0.25 s, 60 km/h and above): 109 marks. 56 (51 %) were followed by a car that came onto my
path and stayed, 37 more (34 %) by a car that came within 1.3 m of my path but did not stay or was not taken as lead,
16 (15 %) by nothing. Of the 151 real cut-ins in those routes it marked 55 (36 %), at the median 1.1 s before the car
was within 1.3 m of my path and 1.7 s before openpilot took it as its lead. The fitting data came from the sunnypilot
branch's driving model; the path and lane lines of this branch's model have not been compared with it.

The feature code below must stay exactly as it was when the trees were fitted (tools: ars510_cutin_study, seg6.py); it is
checked against the fitting data in the tests. It only marks cars on the screen; nothing here reaches the controls.
"""
import json
import math
import os

import numpy as np

MODEL = os.path.join(os.path.dirname(os.path.abspath(__file__)), "ars510_cutin_model.npz")
THRESHOLD = 0.95             # score for a mark
SUSTAIN_S = 0.25             # the score must stay above the threshold this long (two radar samples of the fitting data)
SHOW_S = 1.0                 # a mark stays this long after its last confirmation
MIN_MARK_V = 60. / 3.6       # marks only at this speed and above (below it the score is right only about half as often)

# --- the fitting data's definitions: do not change without refitting -----------------------------------------
OFF_IN = 1.3                 # m from my path: nearer than this the car counts as crossing already
OFF_MAX = 3.5
D_RANGE = (8., 90.)
MIN_V = 20. / 3.6
NEAR_LINE = 0.7              # my own car this near a lane line = I am changing lanes
LC_HOLD = 3.0
FEATURES = ['d', 'off', 'side', 'v_ego', 'vrel', 'v_ground', 'toward', 'toward_mean05', 'toward_min05', 'toward_mean10', 'doff05', 'doff10',
            'lc_in', 'lc_out', 'lane_state', 'w_ego', 'w_side', 'w_other', 'lane_conf', 'cam_assoc', 'cam_weight', 'cls', 'length', 'width',
            'vlat_unc', 'lat_unc', 'orient_unc', 'vel_unc', 'exist', 'age', 'a_rel', 'lead', 'lead_gap', 'lead_vrel', 'line_gap', 'line_prob',
            'path_y50', 'yaw', 'accel_like', 'lat_acc_unc', 'move', 'n_adj', 'slope', 'toward_lane', 'toward_lane_mean05', 'toward_lane_min05']
NAN = float('nan')


def _nz(x, default=NAN):
  return default if x is None else float(x)


class Trees:
  """The fitted trees, evaluated with plain Python (no scikit-learn on the device)."""

  def __init__(self, path: str = MODEL):
    z = np.load(path)
    if [str(n) for n in z['names']] != FEATURES:
      raise ValueError("cut-in model and feature list do not match")
    self.feat = z['feat'].tolist(); self.thr = z['thr'].tolist(); self.left = z['left'].tolist(); self.right = z['right'].tolist()
    self.val = z['val'].tolist(); self.miss = z['miss'].tolist(); self.leaf = z['leaf'].tolist(); self.start = z['start'].tolist()
    self.base = float(z['base'])

  def score(self, x) -> float:
    raw = self.base
    feat, thr, left, right, val, miss, leaf = self.feat, self.thr, self.left, self.right, self.val, self.miss, self.leaf
    for s in self.start:
      i = s
      while not leaf[i]:
        v = x[feat[i]]
        i = s + (left[i] if (miss[i] if v != v else v <= thr[i]) else right[i])
      raw += val[i]
    return 1. / (1. + math.exp(-raw))


class CutinPredictor:
  def __init__(self, trees: Trees | None = None):
    self.trees = trees or Trees()
    self.v = 0.
    self.blink = False
    self.lead = None                  # (dRel, yRel, vRel) of the radar-backed lead
    self.px = self.py = None
    self.lines = None
    self.t_model = -1.
    self.lc_t = -99.
    self.hist: dict[int, list] = {}
    self.above: dict[int, float] = {}  # track id -> time its score first went above the threshold
    self.marks: dict[int, tuple] = {}  # track id -> (time of last confirmation, d, y, score)

  def on_car_state(self, v_ego: float, blinker: bool):
    self.v = float(v_ego); self.blink = bool(blinker)

  def on_lead(self, d_rel: float, y_rel: float, v_rel: float, radar: bool):
    self.lead = (float(d_rel), float(y_rel), float(v_rel)) if (d_rel > 0 and radar) else None

  def on_model(self, t: float, px, py, line_left, line_right, lane_change_state: int):
    """px, py: my planned path (model y is right positive). line_*: (x, y, probability) of my lane's own lines."""
    px = np.asarray(px, dtype=float)
    if len(px) < 2:
      return
    self.px, self.py, self.t_model = px, np.asarray(py, dtype=float), t
    self.lines = (line_left, line_right) if (line_left is not None and line_right is not None) else None
    active = self.blink or lane_change_state != 0
    if not active and self.lines:
      for (lx, ly, lp), sign in zip(self.lines, (-1., 1.)):
        if lp >= 0.5 and len(lx) > 1 and float(np.interp(0., lx, ly)) * sign < NEAR_LINE:
          active = True
    if active:
      self.lc_t = t

  def features(self, t: float, points: list, objs: dict, yaw: float) -> list:
    """One (point, feature list) per neighbouring-lane car in the zone. points: the decoder's radarData points (with
    metadata); objs: slot -> NativeObject of the same record; yaw: my yaw rate as the decoder holds it."""
    if self.px is None or t - self.t_model > 0.3:
      return []
    px, py, v, lead = self.px, self.py, self.v, self.lead
    ego_lc = t - self.lc_t < LC_HOLD
    cur = []
    for q in points:
      if not (q['measured'] and not q['oncoming_flag'] and q['existence_pct'] >= 90 and q['age'] >= 5):
        continue
      dd, y, vr = float(q['dRel']), float(q['yRel']), float(q['vRel'])
      if not (math.isfinite(dd) and math.isfinite(y) and math.isfinite(vr)) or not 5 < dd < 120:
        continue
      tid = int(q['trackId'])
      pth = float(np.interp(dd, px, py)); off = abs(-y - pth); side = 1. if (y + pth) > 0 else -1.
      yv = q.get('yvRel'); toward = (-side * float(yv)) if (yv is not None and math.isfinite(yv)) else NAN
      o = objs.get(q['slot'])
      slope_l = -float(np.interp(dd + 2., px, py) - np.interp(dd - 2., px, py)) / 4.
      # lateral speed against the direction of the lane there: what a car merely following the road shows is taken out
      tl = NAN
      if o is not None and o.v_lat_code not in (0, 1023):
        tl = -side * (float(o.v_lat_ground) - float(q['v_long_ground']) * slope_l)
      is_lead = bool(lead and abs(lead[0] - dd) < 3.0 and abs(lead[1] - y) < 1.2)
      cur.append((q, o, dd, y, vr, tid, off, side, toward, is_lead, slope_l, tl))
      h = self.hist.setdefault(tid, []); h.append((t, off, toward, tl))
      while h and t - h[0][0] > 1.25:
        h.pop(0)
    n_adj = sum(1 for c in cur if 1.3 < c[6] < 4.0)
    out = []
    for (q, o, dd, y, vr, tid, off, side, toward, is_lead, slope_l, tl) in cur:
      moving = v > MIN_V and v + vr > 2.0 and not ego_lc
      if not (moving and not is_lead and OFF_IN <= off < OFF_MAX and D_RANGE[0] < dd < D_RANGE[1]) or o is None:
        continue
      h = self.hist[tid]; h05 = [x for x in h if t - x[0] <= 0.55]
      tw05 = [x[2] for x in h05 if x[2] == x[2]]; tw10 = [x[2] for x in h if x[2] == x[2]]; tl05 = [x[3] for x in h05 if x[3] == x[3]]
      lcc = o.lane_crossing_code or 0
      lc_in = float((lcc == 2 and side > 0) or (lcc == 5 and side < 0)); lc_out = float(lcc in (3, 4))
      wr, wl, we = (o.raw_weights148 or (0, 0, 0)); w_side = wl if side > 0 else wr; w_other = wr if side > 0 else wl
      line_gap = NAN; line_prob = 0.
      if self.lines:
        lx, ly, lp = self.lines[0] if side > 0 else self.lines[1]
        if len(lx) > 1:
          line_prob = float(lp); ln = float(np.interp(dd, lx, ly))
          line_gap = (ln - (-y)) if side > 0 else ((-y) - ln)   # > 0: still outside my lane line
      # a_rel is left missing on purpose: it was missing in 96.4 % of the fitting data (the study reset the decoder's own
      # acceleration estimate on most records), and forcing it missing changed 3 decisions in 215,806 held-out samples.
      row = [dd, off, side, v, vr, float(q['v_long_ground']), toward, float(np.mean(tw05)) if tw05 else NAN, min(tw05) if tw05 else NAN,
             float(np.mean(tw10)) if tw10 else NAN, (h05[0][1] - off) if len(h05) >= 3 else NAN, (h[0][1] - off) if (len(h) >= 5 and t - h[0][0] > 0.8) else NAN,
             lc_in, lc_out, _nz(o.raw_weight_state128, -1), float(we), float(w_side), float(w_other), _nz(getattr(o, 'lane_confidence', None), -1),
             _nz(o.camera_assoc, -1), _nz(getattr(o, 'camera_weight', None), -1), _nz(o.object_class, 0), _nz(o.length_m, 0), _nz(o.width_m, 0),
             _nz(o.vlat_unc_code, -1), _nz(o.lateral_unc_code, -1), _nz(o.orientation_unc_code, -1), _nz(o.vel_unc_code, -1), _nz(o.existence_pct, -1), float(o.age),
             NAN, float(lead is not None), (lead[0] - dd) if lead else NAN, lead[2] if lead else NAN, line_gap, line_prob,
             float(np.interp(50., px, py)), float(yaw), float(o.accel_like_code), _nz(o.lateral_accel_unc_code, -1), float(o.move_state), float(n_adj), slope_l, tl,
             float(np.mean(tl05)) if tl05 else NAN, min(tl05, default=NAN)]
      out.append((tid, dd, y, row))
    if len(self.hist) > 400:
      for k in [k for k, h in self.hist.items() if not h or t - h[-1][0] > 5]:
        del self.hist[k]
    return out

  def write_classes(self, t: float, points: list, objs: dict, path: str = "/dev/shm/ars510_classes.json"):
    """For the turn-signal detection (system/ars510_lampcap.py): the radar's own class (2 car, 3 large vehicle, 4 pedestrian,
    6 two-wheeler, 1 and 5 undecided), width and speed over ground of every object in this record."""
    try:
      rows = []
      for q in points:
        o = objs.get(q.get('slot'))
        if o is None or not (math.isfinite(q['dRel']) and math.isfinite(q['yRel'])):
          continue
        speed = float(q.get('v_long_ground', NAN))
        rows.append([round(float(q['dRel']), 2), round(float(q['yRel']), 2), int(o.object_class or 0), round(float(o.width_m or 0.), 1),
                     round(speed, 2) if math.isfinite(speed) else 0.])
      with open(path + ".tmp", "w") as f:
        f.write(json.dumps([t, rows]))
      os.replace(path + ".tmp", path)
    except Exception:      # never in the way of the cut-in prediction
      pass

  def update(self, t: float, points: list, objs: dict, yaw: float) -> list:
    """Returns the cars to mark now: [[dRel, yRel, score], ...] (radar convention, left positive)."""
    self.write_classes(t, points, objs)
    seen = set()
    for tid, dd, y, row in self.features(t, points, objs, yaw):
      seen.add(tid)
      s = self.trees.score(row)
      if s >= THRESHOLD and self.v >= MIN_MARK_V:
        t0 = self.above.setdefault(tid, t)
        if t - t0 >= SUSTAIN_S:
          self.marks[tid] = (t, dd, y, s)
      else:
        self.above.pop(tid, None)
    for tid in [k for k in self.above if k not in seen]:
      del self.above[tid]
    for tid in [k for k, m in self.marks.items() if t - m[0] > SHOW_S]:
      del self.marks[tid]
    return [[round(m[1], 2), round(m[2], 2), round(m[3], 3)] for m in self.marks.values()]
