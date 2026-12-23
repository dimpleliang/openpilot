"""ars510: collects full-resolution pictures of cars in the neighbouring lanes, to build a turn-signal detector later.

Why: on the low-resolution preview video a turn signal is a few pixels and could only be found at night. The road
camera itself is 3.7 times finer. This keeps the last seconds of that picture around each neighbouring-lane car the radar
sees and writes them out when the car comes onto my path ("cross"), plus now and then a car that just stays in its lane
("control"), so that both can be compared. It only records. Nothing here reaches the controls or the screen.

Off unless the option lamp_capture is on (Developer settings). Runs as a thread of system/sentryd.py (that process is
always running; a process of its own would need a change to the stock process list), only while driving.

One file per episode: LAMP_DIR/<date>/<time>_<kind>.npz
  y     (n, 192, 384) uint8   brightness of the crop
  uv    (n, 96, 192, 2) uint8 colour of the crop (NV12 U and V)
  meta  (n, 10) float32       time to the event [s], distance [m], lateral position [m, left positive], distance from my
                              path [m], crop left, crop top [camera pixels], step (1 = full resolution, 2 = each stored
                              pixel is the mean of 2x2 camera pixels, used for near cars), my speed [m/s], signed
                              distance from my path [m, positive = the car is left of my path], camera frame number
  info  json                  kind, camera, calibration, version
The oldest files are deleted to stay under TOTAL_LIMIT_MB.
"""
import json
import math
import os
import random
import threading
import time
from collections import deque

import numpy as np

VERSION = 14   # 2: 2x2 mean instead of every second pixel, switch-over with hysteresis, signed path offset, frame number,
              #    controls picked at random, association by lowest cost with predicted distance
              # 3: no speed limit, a control every 60 s, 16 GB
              # 4: turn signals by ars510_turn.py (rhythm of the lamp, routed by the radar's class) instead of the picture classifier
              # 5: every signal the detection shows is saved as a "turn" episode and as a line in turn_log.jsonl, for review
              # 6: with the turn-signal display on, the lead in my own lane and vehicles up to 6 m from my path are watched too,
              #    up to 6 vehicles (was: neighbouring lanes only, 4); the log line of a shown signal ends with the vehicle's
              #    offset from my path [m, left positive]
              # 7: the number of watched vehicles adapts to the time the device needs, both ways; cheaper pictures (ars510_patch 2)
              # 8: the car pictures come from a compiled helper when the device could build it (ars510_patch 3; same bytes);
              #    the status line says which is in use (pic: c / numpy / building)
              # 9: detector revision 22 (a signal flashing while the brake lamps are lit); nothing else changed
              # 10: detector revision 23; nothing else changed
              # 11: detector revision 25; nothing else changed
              # 12: no lower distance limit for cars and scooters (TURN_RANGE, SCOOTER_RANGE, BUFFER_D); detector unchanged
              # 13: vehicles nearer than 5 m are taken from the radar's class list (the observer's list starts at 5 m)
LAMP_DIR = os.environ.get("LAMP_DIR", "/data/media/0/lampcap")
OBJECTS = "/dev/shm/ars510_objects.json"      # written by selfdrive/car/ars_observer.py: [time, [[d, y], ...]]
TOTAL_LIMIT_MB = 16000       # about 1,600 full episodes
MIN_FREE_MB = 3000
CROP_W, CROP_H = 384, 192
NEAR_M = 19.                 # nearer than this a car fills most of the crop: store twice the area at half resolution
FAR_M = 22.                  # ... and back to full resolution only beyond this, so the scale does not flip to and fro
RADAR_TO_CAMERA = 1.52
CAR_HEIGHT_M = 0.9           # crop centre above the road
MIN_V = 0.                   # no speed limit (version 3): town traffic and scooters are wanted as well
ZONE = (1.2, 3.4)            # distance from my path of a neighbouring-lane car [m]
D_RANGE = (8., 60.)          # where an event counts
BUFFER_D = (0., 95.)         # where pictures are kept. No lower limit since 2026-12-22 (see TURN_RANGE)
KEEP_S = 4.0                 # pictures kept per car
POST_S = 0.5                 # pictures after the event
CROSS_IN = 1.3               # the car is on my path
CROSS_FROM = 1.7             # ... and was at least this far out within KEEP_S
MIN_BEFORE_S = 1.0           # an episode needs at least this much before the event
CONTROL_PERIOD_S = 60.
COOLDOWN_S = 10.
BLINKER_HOLD_S = 3.0         # my own lane changes are not cut-ins
MAX_CARS = 4
LOST_S = 1.5                 # a car the radar list drops for a moment keeps its pictures this long
GATE_D, GATE_Y = 6.0, 1.3    # the same car from one radar list to the next [m]
FPS_LIMIT = 21

# --- turn-signal detection (display only, option turn_icon) ------------------------------------------------------
# ars510_turn.py: one detector per followed vehicle, fed every camera picture (the lamp's on/off rhythm is the signal).
# Which detector is chosen from the radar's own class of the object (CLASS_FILE, written by the cut-in prediction in
# selfdrive/car/ars510_cutin.py, so only while the option cutin_mark is on); without class data every object is
# treated as a car, and the car detector itself stays silent on things that do not show a car's rear.
# Large vehicles use the detector's 'large' geometry: on the 311 recorded lorry and bus tracks it differs from the car
# geometry on four, all buses with a real signal (looked at by eye), and adds nothing elsewhere.
NEAR_FROM_CLASSES = True               # see on_points
# Version 14: every vehicle the picture can show is to be judged, so two more sources join the observer's list (see on_points)
MODEL_LEAD = True                      # the driving model's lead car, when no radar object is at its place
MODEL_LEAD_PROB = 0.5
MODEL_LEAD_GATE = (4.0, 0.15, 1.5)     # m along (at least; and this share of the distance: the model's range is rough) / across:
                                       # a radar point this near the model's lead is the same car
MOVING_OBJECTS = True                  # radar objects of any class that keep moving along the road with me
MOVING_MIN_V = 2.0                     # m/s over ground, my direction (oncoming traffic shows its front, not its lamps)
MOVING_SUSTAIN_S = 1.0                 # ... for this long
MOVING_GATE = (6.0, 1.3)               # m along / across: nearer than this to a listed point it is that vehicle (the radar often
                                       # reports a second object on the same car or lorry; a second arrow on it would be wrong)
EXTRA_POINTS = 4                       # at most this many added per source
EXTRA_SLEW = (3.0, 0.5)                # m/s along / across: how fast a car's place may move towards such a point
TURN_FILE = "/dev/shm/ars510_turn.json"
CLASS_FILE = "/dev/shm/ars510_classes.json"   # [time, [[d, y, class, width, speed over ground], ...]]
TURN_RANGE = (0., 95.)             # cars. Upper: on the recordings 6 of the 8 known signals beyond 60 m are found with 95 m, 3 with 80 m.
                                   # Lower: none since 2026-12-22 (owner's decision). It was 6 m, and a car waiting in front at a light is
                                   # 4-6 m away by the radar, so it was never watched. What limits it now is only whether the 2.8 m box
                                   # fits in the picture (about 3.4 m); nearer than 6 m the detector has not been validated on recordings.
SCOOTER_RANGE = (0., 40.)          # no lower limit either (2026-12-22)
TURN_BUDGET_MS = 30.               # mean time per camera picture the detection may take (a picture comes every 50 ms); above it fewer
                                   # vehicles are watched, the nearest ones, and more again when there is room (measured on the device,
                                   # little cores: about 9 ms per near vehicle with ars510_patch version 2, 24 ms with version 1)
TURN_ADAPT_S = 5.                  # the number of watched vehicles changes at most this often
TURN_PAUSE_S = 10.                 # one vehicle alone over three budgets: no detection for this long, then one vehicle again
TURN_CARS = 6
TURN_FOLLOW = 6                    # vehicles whose pictures are kept while the turn-signal display is on
TURN_ZONE = 6.0                    # ... every vehicle this near my path [m], my own lane included
TURN_BEFORE_S, TURN_AFTER_S = 2.5, 2.0   # a "turn" episode: the pictures around the flash that first drew the arrow
TURN_CLIP_GAP_S = 8.               # at most one such episode in this time, and one per vehicle in COOLDOWN_S
TURN_HOLD_S = 1.5                  # the arrow stays this long after the last confirmed flash
FIRST_HOLD_S = 1.0                 # ... and this long after a first flash that is not confirmed yet


def rotation(rpy):
  r, p, y = rpy
  rx = np.array([[1, 0, 0], [0, math.cos(r), -math.sin(r)], [0, math.sin(r), math.cos(r)]])
  ry = np.array([[math.cos(p), 0, math.sin(p)], [0, 1, 0], [-math.sin(p), 0, math.cos(p)]])
  rz = np.array([[math.cos(y), -math.sin(y), 0], [math.sin(y), math.cos(y), 0], [0, 0, 1]])
  return rz @ ry @ rx


class Projector:
  """Car frame (x ahead of the camera, y left, z above the road) -> road camera pixel, as
  common/transformations/camera.py get_view_frame_from_calib_frame does."""

  def __init__(self, focal: float, width: int, height: int, rpy=(0., 0., 0.), cam_height: float = 1.22):
    self.focal, self.cx, self.cy = float(focal), width / 2., height / 2.
    self.set_calibration(rpy, cam_height)

  def set_calibration(self, rpy, cam_height: float):
    self.rpy, self.cam_height = [float(v) for v in rpy], float(cam_height)
    self.view_from_calib = np.array([[0., 1., 0.], [0., 0., 1.], [1., 0., 0.]]) @ rotation(self.rpy)

  def __call__(self, x: float, y_left: float, z_up: float):
    pt = self.view_from_calib @ np.array([x, -y_left, -z_up]) + np.array([0., self.cam_height, 0.])
    if pt[2] <= 1.:
      return None
    return self.cx + self.focal * pt[0] / pt[2], self.cy + self.focal * pt[1] / pt[2]


def crop(y_plane: np.ndarray, uv_plane: np.ndarray, u: float, v: float, step: int):
  """CROP_W x CROP_H picture centred on (u, v). step 2: twice the area, each stored pixel the mean of 2x2 camera pixels
  (plain skipping would alias fine detail into flicker). Returns (y, uv, left, top) or None when the centre is outside
  the picture. y_plane: (H, W); uv_plane: (H/2, W) NV12 interleaved."""
  h, w = y_plane.shape
  if not (0 <= u < w and 0 <= v < h):
    return None
  sw, sh = CROP_W * step, CROP_H * step
  if sw > w or sh > h:
    return None
  left = int(min(max(u - sw / 2, 0), w - sw)) & ~3
  top = int(min(max(v - sh / 2, 0), h - sh)) & ~3
  if step == 1:
    yc = y_plane[top:top + sh, left:left + sw].copy()
    uvc = uv_plane[top // 2:top // 2 + sh // 2, left:left + sw].reshape(sh // 2, sw // 2, 2).copy()
  else:
    a = y_plane[top:top + sh, left:left + sw].astype(np.uint16)
    yc = ((a[0::2, 0::2] + a[0::2, 1::2] + a[1::2, 0::2] + a[1::2, 1::2] + 2) >> 2).astype(np.uint8)
    b = uv_plane[top // 2:top // 2 + sh // 2, left:left + sw].reshape(sh // 2, sw // 2, 2).astype(np.uint16)
    uvc = ((b[0::2, 0::2] + b[0::2, 1::2] + b[1::2, 0::2] + b[1::2, 1::2] + 2) >> 2).astype(np.uint8)
  return yc, uvc, left, top


class Car:
  def __init__(self, uid: int, t: float, d: float, y: float):
    self.uid, self.t, self.d, self.y = uid, t, d, y
    self.born = t
    self.vd = 0.                        # rate of change of the distance [m/s], for the next association
    self.step = 1                       # crop resolution in use (see NEAR_M / FAR_M)
    self.frames: deque = deque()        # (t, d, y, off, left, top, step, v_ego, signed off, frame number, y picture, uv picture)
    self.zone_t = -1e9                  # last time it was a neighbouring-lane car
    self.saved_t = -1e9
    self.pending = None                 # (kind, event time)
    self.det = None                     # (route, detector) of ars510_turn.py
    self.kind = None                    # last route; a scooter stays one when the radar later calls it something else
    self.clip = None                    # (time, info) of a "turn" episode waiting for its pictures after the flash
    self.clip_t = -1e9
    self.turn = None                    # (side, time of the last detection, how long the arrow stays)


class Collector:
  """The logic, without cameras or files. on_frame() returns the episodes to write."""

  def __init__(self, projector: Projector):
    self.projector = projector
    self.cars: list[Car] = []
    self.next_uid = 0
    self.px = self.py = None
    self.t_model = -1e9
    self.v = 0.
    self.blinker_t = -1e9
    self.points: list = []
    self.t_points = -1e9
    self.last_control = None            # time of the last control episode; None until the first picture
    self.detect_turn = False            # run the turn-signal detection (display only)
    self.turn = None                    # (ars510_turn, ars510_patch), loaded on first use; False after a failure
    self.classes, self.t_classes = [], -1e9
    self.lead = None                    # the driving model's lead car: (time, d, y, probability), radar convention
    self.moving: list = []              # radar objects moving my way: [d, y, time, rate of d, first seen moving]
    self.look_ms = 0.                   # mean time per camera picture spent on the detection
    self.turn_cars = min(TURN_CARS, 2)   # starts low and grows while the time per picture allows
    self.adapt_t, self.pause_until = 0., 0.
    self.turn_events = []               # (t, uid, d, y, side, kind, route) since the last call of the thread, for the log
    self.last_clip = -1e9
    self.timer = time.perf_counter

  def on_car_state(self, t: float, v_ego: float, blinker: bool):
    self.v = float(v_ego)
    if blinker:
      self.blinker_t = t

  def on_lead(self, t: float, x: float, y_right: float, prob: float):
    """The driving model's lead car: x ahead of the camera, y to the right (the model's convention)."""
    self.lead = (t, float(x) - RADAR_TO_CAMERA, -float(y_right), float(prob))

  def extra_points(self, t: float) -> list:
    """Vehicles the observer's list does not hold: the model's lead without a radar point, and radar objects of any class
    that have been moving my way for MOVING_SUSTAIN_S. Returned behind the listed points, so those keep their priority."""
    out = []
    near = lambda d, y, gate, pts: any(abs(d - q[0]) < gate[0] and abs(y - q[1]) < gate[1] for q in pts)
    if MOVING_OBJECTS and abs(t - self.t_classes) < 0.5:
      seen = []
      for d, y, cls, width, speed in self.classes:
        if speed < MOVING_MIN_V or not (0.5 < d <= BUFFER_D[1]) or abs(y) > 9. or (cls == 4 and speed <= 5.6):
          continue
        old = next((m for m in self.moving if abs(m[0] + m[3] * (t - m[2]) - d) < GATE_D and abs(m[1] - y) < GATE_Y), None)
        seen.append([float(d), float(y), t, float(speed) - self.v, old[4] if old else t])
      self.moving = seen
      for d, y, _, _, since in sorted(seen):
        if t - since >= MOVING_SUSTAIN_S and not near(d, y, MOVING_GATE, self.points) and not near(d, y, MOVING_GATE, out) and len(out) < EXTRA_POINTS:
          out.append((d, y))
    lead = self.lead
    if MODEL_LEAD and lead and t - lead[0] < 0.3 and lead[3] >= MODEL_LEAD_PROB and 0.5 < lead[1] <= BUFFER_D[1]:
      gate = (max(MODEL_LEAD_GATE[0], MODEL_LEAD_GATE[1] * lead[1]), MODEL_LEAD_GATE[2])
      if not near(lead[1], lead[2], gate, self.points) and not near(lead[1], lead[2], gate, out):
        out.append((lead[1], lead[2]))
    return out

  def on_model(self, t: float, px, py):
    px = np.asarray(px, dtype=float)
    if len(px) >= 2:
      self.px, self.py, self.t_model = px, np.asarray(py, dtype=float), t

  def on_points(self, t: float, points):
    """points: [[d, y], ...] radar convention (y left positive), as the observer writes them for the screen."""
    self.points, self.t_points = [(float(p[0]), float(p[1])) for p in points], t
    # Version 13: the observer's list starts at 5 m (it is the list of the screen's markers), and a car waiting in front at a
    # light is often 4-5 m away. Vehicles nearer than that come from the radar's class list instead (cars, large vehicles
    # and two-wheelers only, within the picture's width), in front of the observer's points, nearest first.
    if NEAR_FROM_CLASSES and abs(t - self.t_classes) < 0.5:
      near = sorted((float(d), float(y)) for d, y, cls, width, speed in self.classes if 0.5 < d < 5. and abs(y) <= 3. and cls in (2, 3, 6))
      if near:
        self.points = near[:3] + self.points
    listed = len(self.points)
    self.points = self.points + self.extra_points(t)
    # the same car from one list to the next: all pairs inside the gates, cheapest first (not nearest object first),
    # against where each car should be by now
    pairs = []
    for i, (d, y) in enumerate(self.points):
      for c in self.cars:
        dd = abs(c.d + c.vd * (t - c.t) - d)
        if dd < GATE_D and abs(c.y - y) < GATE_Y:
          pairs.append((dd + 3. * abs(c.y - y), i, c))
    used_p, used_c = set(), set()
    for _, i, c in sorted(pairs, key=lambda q: q[0]):
      if i in used_p or id(c) in used_c:
        continue
      used_p.add(i); used_c.add(id(c))
      d, y = self.points[i]
      dt = t - c.t
      if i >= listed:
        # a point from the model or the moving-object list takes over a car the radar list has just dropped: the two do not
        # agree to the decimetre, and a jump of the crop would look like a flash. Move over slowly instead.
        d = c.d + float(np.clip(d - c.d, -EXTRA_SLEW[0] * dt, EXTRA_SLEW[0] * dt)) if 0 < dt < 0.5 else d
        y = c.y + float(np.clip(y - c.y, -EXTRA_SLEW[1] * dt, EXTRA_SLEW[1] * dt)) if 0 < dt < 0.5 else y
      if 0.02 < dt < 0.5:
        c.vd += 0.3 * ((d - c.d) / dt - c.vd)
      c.t, c.d, c.y = t, d, y
    for i, (d, y) in enumerate(self.points):
      if i not in used_p:
        self.cars.append(Car(self.next_uid, t, d, y))
        self.next_uid += 1
    self.cars = [c for c in self.cars if t - c.t < LOST_S or c.pending]

  def signed_off(self, d: float, y: float) -> float:
    """Where the car is relative to my planned path [m], positive = left of it (the model's y is right positive)."""
    return y + float(np.interp(d, self.px, self.py))

  def off_path(self, d: float, y: float) -> float:
    return abs(self.signed_off(d, y))

  def on_frame(self, t: float, y_plane: np.ndarray, uv_plane: np.ndarray, frame_id: int = 0) -> list:
    if self.last_control is None:
      self.last_control = t
    if self.px is None or t - self.t_model > 0.3 or t - self.t_points > 0.3:
      return []
    moving = self.v >= MIN_V
    quiet = t - self.blinker_t > BLINKER_HOLD_S
    out = []
    live = [c for c in self.cars if t - c.t < 0.3]
    for c in live:
      c.soff = self.signed_off(c.d, c.y)
      c.off = abs(c.soff)
      if ZONE[0] <= c.off < ZONE[1] and BUFFER_D[0] < c.d < BUFFER_D[1]:
        c.zone_t = t
      elif self.detect_turn and c.off < TURN_ZONE and BUFFER_D[0] < c.d < BUFFER_D[1]:
        c.zone_t = t                    # version 6: the lead in my own lane and the lane beyond the next one are watched as well
    # pictures for the nearest cars that are, or just were, in a neighbouring lane (with the turn-signal display: in any lane near me)
    followed = sorted((c for c in live if t - c.zone_t < KEEP_S or c.pending), key=lambda c: c.d)[:TURN_FOLLOW if self.detect_turn else MAX_CARS]
    for c in followed:
      if c.d < NEAR_M:
        c.step = 2
      elif c.d > FAR_M or not c.frames:
        c.step = 1
      uv = self.projector(c.d + RADAR_TO_CAMERA, c.y, CAR_HEIGHT_M)
      got = crop(y_plane, uv_plane, uv[0], uv[1], c.step) if uv else None
      if got is not None:
        c.frames.append((t, c.d, c.y, c.off, got[2], got[3], c.step, self.v, c.soff, frame_id % 16000000, got[0], got[1]))
      while c.frames and t - c.frames[0][0] > KEEP_S + POST_S:
        c.frames.popleft()
    for c in self.cars:
      if c not in followed and not c.pending:
        c.frames.clear()
    if self.detect_turn:
      self.watch(t, followed, y_plane, uv_plane)
    # events
    for c in followed:
      if c.pending or not c.frames or t - c.saved_t < COOLDOWN_S:
        continue
      if moving and quiet and c.off < CROSS_IN and D_RANGE[0] < c.d < D_RANGE[1] \
         and max(f[3] for f in c.frames) >= CROSS_FROM and t - c.frames[0][0] >= MIN_BEFORE_S:
        c.pending = ("cross", t)
    if moving and quiet and t - self.last_control >= CONTROL_PERIOD_S:
      steady = [c for c in followed if not c.pending and c.frames and t - c.frames[0][0] >= KEEP_S - 0.2
                and all(ZONE[0] <= f[3] < ZONE[1] for f in c.frames) and t - c.saved_t >= COOLDOWN_S]
      if steady:
        random.choice(steady).pending = ("control", t)   # any of them, not always the nearest
        self.last_control = t
    for c in self.cars:
      if c.clip and (t - c.clip[0] >= TURN_AFTER_S or t - c.t > 0.3):      # the frames stay: a cut-in may follow
        te, extra = c.clip
        frames = [f for f in c.frames if te - TURN_BEFORE_S <= f[0] <= te + TURN_AFTER_S]
        if len(frames) >= 20:
          out.append(self.episode("turn", te, frames, extra))
        c.clip = None
    for c in list(self.cars):
      if c.pending and (t - c.pending[1] >= POST_S or t - c.t > 0.3):
        kind, te = c.pending
        frames = [f for f in c.frames if te - KEEP_S <= f[0] <= te + POST_S]
        if len(frames) >= 30:
          out.append(self.episode(kind, te, frames))
        c.pending, c.saved_t = None, t
        c.frames.clear()
    return out

  def on_classes(self, t: float, rows):
    self.classes, self.t_classes = rows, t

  def route_of(self, c, turn) -> str | None:
    """'car', 'large' (buses and lorries: lamps higher and wider) or 'scooter', or None for a pedestrian, from the radar's
    class of the nearest listed object."""
    best = None
    if abs(c.t - self.t_classes) < 0.5:
      for d, y, cls, width, speed in self.classes:
        e = abs(d - c.d) + abs(y - c.y)
        if e < 0.6 and (best is None or e < best[0]):
          best = (e, cls, width, speed)
    if best is None or best[1] == 0:
      return c.kind or "car"            # no class data (option cutin_mark off, or the object is not in the list)
    route = turn.route(best[1], best[2], best[3])
    if route is None and c.kind == "scooter":
      route = "scooter"                 # a rider who stopped: the radar tends to call it a pedestrian
    elif route is None and best[1] in (1., 5.) and best[2] > 1.:
      route = "car"                     # not classified yet and as wide as a car
    return route

  def watch(self, t: float, followed: list, y_plane: np.ndarray, uv_plane: np.ndarray):
    """One step of the turn-signal detectors of the followed vehicles."""
    if self.turn is False:
      return
    if self.turn is None:
      from openpilot.system import ars510_turn, ars510_patch
      self.turn = (ars510_turn, ars510_patch)
    turn, patch = self.turn
    if t < self.pause_until:
      return
    start = self.timer(); watched = 0
    for n, c in enumerate(followed):
      route = self.route_of(c, turn) if n < self.turn_cars else None
      lo, hi = SCOOTER_RANGE if route == "scooter" else TURN_RANGE
      if route is None or not lo < c.d < hi:
        c.det = None
        continue
      c.kind = route; watched += 1
      d_cam = c.d + RADAR_TO_CAMERA
      uv = self.projector(d_cam, c.y, 0.8 if route == "scooter" else 0.9)
      if uv is None:
        continue
      if c.det is None or c.det[0] != route:
        c.det = (route, turn.ScooterDetector() if route == "scooter" else turn.CarDetector(route))
      event = None
      if route != "scooter":
        p = patch.car_patch(y_plane, uv_plane, uv[0], uv[1], d_cam)
        if p is not None:
          event = c.det[1].step(t, p, patch.lamp_patch(y_plane, uv_plane, uv[0], uv[1], d_cam), c.d)
      else:
        p = patch.scooter_patch(y_plane, uv_plane, uv[0], uv[1], d_cam)
        if p is not None:
          event = c.det[1].step(t, p)
      if event and event[1] in ("first", "confirmed"):
        # "first": one strong flash on one side. On the recordings 47 of 66 were confirmed 0.7 s later, and of the 12 others
        # looked at by eye at least 10 were real signals, none on the wrong side: shown at once, for a shorter time.
        c.turn = ("L" if event[0] == 0 else "R", t, TURN_HOLD_S if event[1] == "confirmed" else FIRST_HOLD_S)
        self.turn_events.append((round(t, 2), c.uid, round(c.d, 1), round(c.y, 2), c.turn[0], event[1], route, round(c.soff, 2)))
        if c.clip is None and c.frames and t - c.clip_t >= COOLDOWN_S and t - self.last_clip >= TURN_CLIP_GAP_S:
          c.clip = (t, dict(side=c.turn[0], event=event[1], route=route, uid=c.uid))
          c.clip_t = self.last_clip = t
    self.look_ms += 0.05 * ((self.timer() - start) * 1e3 - self.look_ms)
    # Version 7: the number of watched vehicles follows the time the device really needs, down and up again. (Until version 6
    # it only went down, and on the device one near vehicle alone took 24 ms: one vehicle was watched for the whole drive,
    # and above 36 ms the detection stopped until the next start.)
    if not self.adapt_t:
      self.adapt_t = t                  # the first seconds only fill the average
    if t - self.adapt_t >= TURN_ADAPT_S:
      if self.look_ms > 3 * TURN_BUDGET_MS and self.turn_cars <= 1:
        self.pause_until, self.adapt_t, self.look_ms = t + TURN_PAUSE_S, t + TURN_PAUSE_S, 0.
        for c in followed:
          c.det = None
      elif self.look_ms > TURN_BUDGET_MS and self.turn_cars > 1:
        self.turn_cars -= 1             # too slow: fewer vehicles (the nearest ones)
        self.adapt_t = t
      elif self.turn_cars < TURN_CARS and watched >= self.turn_cars and self.look_ms * (self.turn_cars + 1) < 0.8 * TURN_BUDGET_MS * self.turn_cars:
        self.turn_cars += 1             # room for one more
        self.adapt_t = t

  def turn_marks(self, t: float) -> list:
    """[[d, y, "L" | "R"], ...] for the screen: vehicles whose signal was detected within the last TURN_HOLD_S (FIRST_HOLD_S after a first flash)."""
    return [[round(c.d, 1), round(c.y, 2), c.turn[0]] for c in self.cars if c.turn and t - c.turn[1] < c.turn[2] and t - c.t < 0.3]

  def episode(self, kind: str, te: float, frames: list, extra: dict | None = None) -> dict:
    meta = np.array([[f[0] - te, f[1], f[2], f[3], f[4], f[5], f[6], f[7], f[8], f[9]] for f in frames], np.float32)
    p = self.projector
    info = dict(kind=kind, version=VERSION, focal=p.focal, centre=[p.cx, p.cy], rpy=p.rpy, cam_height=p.cam_height,
                wall_time=time.time(), frames=len(frames))
    info.update(extra or {})
    return dict(kind=kind, y=np.stack([f[10] for f in frames]), uv=np.stack([f[11] for f in frames]), meta=meta, info=info)


# --- files --------------------------------------------------------------------------------------------------
def free_mb(path: str) -> float:
  try:
    st = os.statvfs(path)
    return st.f_bavail * st.f_frsize / 1e6
  except OSError:
    return 0.


def prune(root: str, limit_mb: float = TOTAL_LIMIT_MB):
  files = []
  for folder, _, names in os.walk(root):
    for n in names:
      p = os.path.join(folder, n)
      try:
        files.append((os.path.getmtime(p), os.path.getsize(p), p))
      except OSError:
        pass
  total = sum(f[1] for f in files)
  for _, size, p in sorted(files):
    if total <= limit_mb * 1e6:
      break
    try:
      os.remove(p)
      total -= size
    except OSError:
      pass
  for folder in sorted((os.path.join(root, d) for d in os.listdir(root)) if os.path.isdir(root) else []):
    try:
      if os.path.isdir(folder) and not os.listdir(folder):
        os.rmdir(folder)
    except OSError:
      pass


def write_episode(ep: dict, root: str = LAMP_DIR, now: float | None = None) -> str | None:
  os.makedirs(root, exist_ok=True)
  if free_mb(root) < MIN_FREE_MB:
    return None
  lt = time.localtime(time.time() if now is None else now)
  folder = os.path.join(root, time.strftime("%Y%m%d", lt))
  os.makedirs(folder, exist_ok=True)
  base = os.path.join(folder, time.strftime("%H%M%S", lt) + "_" + ep["kind"])
  path, n = base + ".npz", 1
  while os.path.exists(path):
    n += 1
    path = f"{base}{n}.npz"
  tmp = path + ".tmp"
  with open(tmp, "wb") as f:
    np.savez(f, y=ep["y"], uv=ep["uv"], meta=ep["meta"], info=np.array(json.dumps(ep["info"])))
  os.replace(tmp, path)
  prune(root)
  return path


def append_log(root: str, rows: list, now: float | None = None):
  """One JSON line per shown signal (and a status line a minute) in <root>/<date>/turn_log.jsonl. Errors are ignored."""
  try:
    lt = time.localtime(time.time() if now is None else now)
    folder = os.path.join(root, time.strftime("%Y%m%d", lt))
    os.makedirs(folder, exist_ok=True)
    with open(os.path.join(folder, "turn_log.jsonl"), "a") as f:
      for r in rows:
        f.write(json.dumps([time.strftime("%H%M%S", lt), r]) + "\n")
  except OSError:
    pass


# --- the thread ---------------------------------------------------------------------------------------------
def read_points(path: str = OBJECTS):
  try:
    with open(path) as f:
      stamp, points = json.load(f)
    return float(stamp), points
  except (OSError, ValueError, TypeError):
    return None


def read_classes(path: str = CLASS_FILE):
  try:
    with open(path) as f:
      stamp, rows = json.load(f)
    return float(stamp), [[float(v) for v in r[:5]] for r in rows if len(r) >= 5]
  except (OSError, ValueError, TypeError):
    return None


def planes(buf):
  data = np.frombuffer(buf.data, dtype=np.uint8)
  y = data[:buf.uv_offset].reshape(-1, buf.stride)[:buf.height, :buf.width]
  uv = data[buf.uv_offset:buf.uv_offset + buf.stride * (buf.height // 2)].reshape(-1, buf.stride)[:buf.height // 2, :buf.width]
  return y, uv


def run(params, log, make_client, make_submaster, get_option, camera_config, clock=time.monotonic, sleep=time.sleep,
        root: str = LAMP_DIR, stop=lambda: False, turn_file: str = TURN_FILE, class_file: str = CLASS_FILE):
  """Loops for ever. Any error ends the collection until the next start of the device; sentryd is not affected."""
  sm = make_submaster(["deviceState", "carState", "modelV2", "extrinsicsCalibration", "narrowRoadCameraState"])
  client = None
  collector = None
  next_check, wanted, saved, capture, show, next_status = -1e9, False, 0, False, False, -1e9
  while not stop():
    now = clock()
    if now >= next_check:
      next_check = now + 2.
      sm.update(0)
      capture, show = bool(get_option(params, "lamp_capture")), bool(get_option(params, "turn_icon"))
      wanted = (capture or show) and sm.alive["deviceState"] and bool(sm["deviceState"].started)
      if not wanted and client is not None:
        client, collector = None, None
      if not (wanted and show):
        try:
          os.unlink(turn_file)
        except OSError:
          pass
    if not wanted:
      sleep(1.)
      continue
    if client is None:
      client = make_client()
    if not client.is_connected() and not client.connect(False):
      sleep(0.5)
      continue
    buf = client.recv()
    if buf is None:
      continue
    sm.update(0)
    t = client.timestamp_eof * 1e-9
    if collector is None:
      focal, width, height = camera_config(sm)
      if (width, height) != (buf.width, buf.height):
        focal *= buf.width / width
      collector = Collector(Projector(focal, buf.width, buf.height))
      log(f"ARS510 lamp capture started: {buf.width}x{buf.height}, focal {focal:.0f}")
    if sm.updated["extrinsicsCalibration"] or (sm.alive["extrinsicsCalibration"] and collector.projector.rpy == [0., 0., 0.]):
      cal = sm["extrinsicsCalibration"]
      if len(cal.rpyCalib) == 3:
        collector.projector.set_calibration(list(cal.rpyCalib), cal.height[0] if len(cal.height) else 1.22)
    if sm.alive["carState"]:
      cs = sm["carState"]
      collector.on_car_state(t, cs.vEgo, cs.leftBlinker or cs.rightBlinker)
    if sm.updated["modelV2"]:
      pos = sm["modelV2"].position
      collector.on_model(sm.logMonoTime["modelV2"] * 1e-9, list(pos.x), list(pos.y))
      try:
        lead = sm["modelV2"].leadsV3[0]
        collector.on_lead(sm.logMonoTime["modelV2"] * 1e-9, lead.x[0], lead.y[0], lead.prob)
      except (AttributeError, IndexError, TypeError):
        pass                           # no lead output in this model version: the radar sources remain
    got = read_points()
    if got is not None and got[0] != collector.t_points:
      collector.on_points(got[0], got[1])
    y, uv = planes(buf)
    collector.detect_turn = show and collector.turn is not False
    if collector.detect_turn:
      got = read_classes(class_file)
      if got is not None and got[0] != collector.t_classes:
        collector.on_classes(*got)
    try:
      episodes = collector.on_frame(t, y, uv, int(getattr(client, 'frame_id', 0) or 0))
    except Exception as err:
      if not collector.detect_turn:
        raise
      collector.turn = False           # the detection failed or is too slow: the collection goes on without it
      log(f"ARS510 turn-signal detection stopped: {err}")
      continue
    if show:
      with open(turn_file + ".tmp", "w") as f:
        json.dump([clock(), collector.turn_marks(t)], f)
      os.replace(turn_file + ".tmp", turn_file)
    events, collector.turn_events = collector.turn_events, []
    if capture and show and (events or now >= next_status):
      if now >= next_status:
        next_status = now + 60.
        events = events + [dict(status=round(t, 1), ms=round(collector.look_ms, 2), cars=collector.turn_cars, v=round(collector.v, 1),
                                pic=getattr(collector.turn[1], 'helper_state', lambda: '?')() if collector.turn else '-')]
      append_log(root, events)
    for ep in (episodes if capture else []):
      path = write_episode(ep, root)
      saved += 1 if path else 0
      if path and saved in (1, 10, 100):
        log(f"ARS510 lamp capture: {saved} episodes saved")


def start(params, cloudlog):
  """Called once by sentryd. Returns the thread."""
  import openpilot.cereal.messaging as messaging
  from msgq.visionipc import VisionIpcClient
  from openpilot.cereal.visionipc import VisionStreamType
  from openpilot.common.ars510_options import get_option
  from openpilot.common.transformations.camera import DEVICE_CAMERAS

  def camera_config(sm):
    try:
      cam = DEVICE_CAMERAS[(str(sm["deviceState"].deviceType), str(sm["narrowRoadCameraState"].sensor))].narrow_road
      return float(cam.focal_length), int(cam.width), int(cam.height)
    except Exception:
      return 2648., 1928, 1208

  def body():
    try:
      run(params, cloudlog.warning, lambda: VisionIpcClient("camerad", VisionStreamType.VISION_STREAM_NARROW_ROAD, True),
          messaging.SubMaster, get_option, camera_config)
    except Exception:
      cloudlog.exception("ARS510 lamp capture stopped")

  thread = threading.Thread(target=body, name="ars510_lampcap", daemon=True)
  thread.start()
  return thread
