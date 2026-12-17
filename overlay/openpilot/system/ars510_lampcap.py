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
  meta  (n, 8) float32        time to the event [s], distance [m], lateral position [m, left positive], distance from my
                              path [m], crop left, crop top [camera pixels], step (1 = full resolution, 2 = every second
                              pixel, used for cars nearer than NEAR_M), my speed [m/s]
  info  json                  kind, camera, calibration, version
The oldest files are deleted to stay under TOTAL_LIMIT_MB.
"""
import json
import math
import os
import threading
import time
from collections import deque

import numpy as np

VERSION = 1
LAMP_DIR = os.environ.get("LAMP_DIR", "/data/media/0/lampcap")
OBJECTS = "/dev/shm/ars510_objects.json"      # written by selfdrive/car/ars_observer.py: [time, [[d, y], ...]]
TOTAL_LIMIT_MB = 3000
MIN_FREE_MB = 3000
CROP_W, CROP_H = 384, 192
NEAR_M = 20.                 # nearer than this a car fills most of the crop: take every second pixel of twice the area
RADAR_TO_CAMERA = 1.52
CAR_HEIGHT_M = 0.9           # crop centre above the road
MIN_V = 50. / 3.6
ZONE = (1.2, 3.4)            # distance from my path of a neighbouring-lane car [m]
D_RANGE = (8., 60.)          # where an event counts
BUFFER_D = (5., 95.)         # where pictures are kept: a car that closes in was further away seconds before
KEEP_S = 4.0                 # pictures kept per car
POST_S = 0.5                 # pictures after the event
CROSS_IN = 1.3               # the car is on my path
CROSS_FROM = 1.7             # ... and was at least this far out within KEEP_S
MIN_BEFORE_S = 1.0           # an episode needs at least this much before the event
CONTROL_PERIOD_S = 150.
COOLDOWN_S = 10.
BLINKER_HOLD_S = 3.0         # my own lane changes are not cut-ins
MAX_CARS = 4
LOST_S = 1.5                 # a car the radar list drops for a moment keeps its pictures this long
GATE_D, GATE_Y = 6.0, 1.3    # the same car from one radar list to the next [m]
FPS_LIMIT = 21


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
  """CROP_W x CROP_H picture centred on (u, v), every step-th pixel. Returns (y, uv, left, top) or None when the centre
  is outside the picture. y_plane: (H, W); uv_plane: (H/2, W) NV12 interleaved."""
  h, w = y_plane.shape
  if not (0 <= u < w and 0 <= v < h):
    return None
  sw, sh = CROP_W * step, CROP_H * step
  if sw > w or sh > h:
    return None
  left = int(min(max(u - sw / 2, 0), w - sw)) & ~3
  top = int(min(max(v - sh / 2, 0), h - sh)) & ~3
  yc = y_plane[top:top + sh:step, left:left + sw:step].copy()
  uvc = uv_plane[top // 2:top // 2 + sh // 2:step, left:left + sw].reshape(sh // 2 // step, sw // 2, 2)[:, ::step].copy()
  return yc, uvc, left, top


class Car:
  def __init__(self, uid: int, t: float, d: float, y: float):
    self.uid, self.t, self.d, self.y = uid, t, d, y
    self.born = t
    self.frames: deque = deque()        # (t, d, y, off, left, top, step, v_ego, y picture, uv picture)
    self.zone_t = -1e9                  # last time it was a neighbouring-lane car
    self.saved_t = -1e9
    self.pending = None                 # (kind, event time)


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

  def on_car_state(self, t: float, v_ego: float, blinker: bool):
    self.v = float(v_ego)
    if blinker:
      self.blinker_t = t

  def on_model(self, t: float, px, py):
    px = np.asarray(px, dtype=float)
    if len(px) >= 2:
      self.px, self.py, self.t_model = px, np.asarray(py, dtype=float), t

  def on_points(self, t: float, points):
    """points: [[d, y], ...] radar convention (y left positive), as the observer writes them for the screen."""
    self.points, self.t_points = [(float(p[0]), float(p[1])) for p in points], t
    free = list(self.cars)
    for d, y in sorted(self.points):
      best = min(free, key=lambda c: abs(c.d - d) + 3. * abs(c.y - y), default=None)
      if best is not None and abs(best.d - d) < GATE_D and abs(best.y - y) < GATE_Y:
        free.remove(best)
        best.t, best.d, best.y = t, d, y
      else:
        self.cars.append(Car(self.next_uid, t, d, y))
        self.next_uid += 1
    self.cars = [c for c in self.cars if t - c.t < LOST_S or c.pending]

  def off_path(self, d: float, y: float) -> float:
    return abs(-y - float(np.interp(d, self.px, self.py)))   # the model's y is right positive

  def on_frame(self, t: float, y_plane: np.ndarray, uv_plane: np.ndarray) -> list:
    if self.last_control is None:
      self.last_control = t
    if self.px is None or t - self.t_model > 0.3 or t - self.t_points > 0.3:
      return []
    moving = self.v >= MIN_V
    quiet = t - self.blinker_t > BLINKER_HOLD_S
    out = []
    live = [c for c in self.cars if t - c.t < 0.3]
    for c in live:
      c.off = self.off_path(c.d, c.y)
      if ZONE[0] <= c.off < ZONE[1] and BUFFER_D[0] < c.d < BUFFER_D[1]:
        c.zone_t = t
    # pictures for the nearest cars that are, or just were, in a neighbouring lane
    followed = sorted((c for c in live if t - c.zone_t < KEEP_S or c.pending), key=lambda c: c.d)[:MAX_CARS]
    for c in followed:
      step = 2 if c.d < NEAR_M else 1
      uv = self.projector(c.d + RADAR_TO_CAMERA, c.y, CAR_HEIGHT_M)
      got = crop(y_plane, uv_plane, uv[0], uv[1], step) if uv else None
      if got is not None:
        c.frames.append((t, c.d, c.y, c.off, got[2], got[3], step, self.v, got[0], got[1]))
      while c.frames and t - c.frames[0][0] > KEEP_S + POST_S:
        c.frames.popleft()
    for c in self.cars:
      if c not in followed and not c.pending:
        c.frames.clear()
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
        steady[0].pending = ("control", t)
        self.last_control = t
    for c in list(self.cars):
      if c.pending and (t - c.pending[1] >= POST_S or t - c.t > 0.3):
        kind, te = c.pending
        frames = [f for f in c.frames if te - KEEP_S <= f[0] <= te + POST_S]
        if len(frames) >= 30:
          out.append(self.episode(kind, te, frames))
        c.pending, c.saved_t = None, t
        c.frames.clear()
    return out

  def episode(self, kind: str, te: float, frames: list) -> dict:
    meta = np.array([[f[0] - te, f[1], f[2], f[3], f[4], f[5], f[6], f[7]] for f in frames], np.float32)
    p = self.projector
    info = dict(kind=kind, version=VERSION, focal=p.focal, centre=[p.cx, p.cy], rpy=p.rpy, cam_height=p.cam_height,
                wall_time=time.time(), frames=len(frames))
    return dict(kind=kind, y=np.stack([f[8] for f in frames]), uv=np.stack([f[9] for f in frames]), meta=meta, info=info)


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


# --- the thread ---------------------------------------------------------------------------------------------
def read_points(path: str = OBJECTS):
  try:
    with open(path) as f:
      stamp, points = json.load(f)
    return float(stamp), points
  except (OSError, ValueError, TypeError):
    return None


def planes(buf):
  data = np.frombuffer(buf.data, dtype=np.uint8)
  y = data[:buf.uv_offset].reshape(-1, buf.stride)[:buf.height, :buf.width]
  uv = data[buf.uv_offset:buf.uv_offset + buf.stride * (buf.height // 2)].reshape(-1, buf.stride)[:buf.height // 2, :buf.width]
  return y, uv


def run(params, log, make_client, make_submaster, get_option, camera_config, clock=time.monotonic, sleep=time.sleep,
        root: str = LAMP_DIR, stop=lambda: False):
  """Loops for ever. Any error ends the collection until the next start of the device; sentryd is not affected."""
  sm = make_submaster(["deviceState", "carState", "modelV2", "extrinsicsCalibration", "narrowRoadCameraState"])
  client = None
  collector = None
  next_check, wanted, saved = -1e9, False, 0
  while not stop():
    now = clock()
    if now >= next_check:
      next_check = now + 2.
      sm.update(0)
      wanted = bool(get_option(params, "lamp_capture")) and sm.alive["deviceState"] and bool(sm["deviceState"].started)
      if not wanted and client is not None:
        client, collector = None, None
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
    got = read_points()
    if got is not None and got[0] != collector.t_points:
      collector.on_points(got[0], got[1])
    y, uv = planes(buf)
    for ep in collector.on_frame(t, y, uv):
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
