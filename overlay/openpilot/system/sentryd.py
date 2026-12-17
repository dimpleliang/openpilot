#!/usr/bin/env python3
"""ars510: parking sentry, stage 1 (recording only).

Two situations are watched, each as its own session:
  - ignition on, gear in P (the cameras run anyway): for as long as the car stays in P
  - for SENTRY_DURATION after the ignition goes off: the cameras are kept on for this
In both this process looks at the wide road camera and the cabin camera about once a second. It saves a small picture (PNG, 1/4 size) whenever the picture changed, plus one
every KEYFRAME_S, and writes one line per look to events.csv: how much of the picture moved, how much of the road
picture is red, and the driver-monitoring model's face probabilities. Nothing is recognised yet and nothing is sent
anywhere; the recordings are there to tune stage 2 (red vehicle ahead, a face at the window) on real pictures.

Bursts: when the road picture changes, BURST_FRAMES pictures are taken BURST_INTERVAL_S apart and saved in grey at
1/BURST_SCALE size. They are for telling a flashing warning lamp from a steady light by its rhythm, whatever its colour,
which one picture a second cannot show.

Switch: param ArsSentry (Developer settings), off by default.

How the cameras are kept on: this process writes the end of the window (time.monotonic(), which all processes of one
boot share) to the param ArsSentryUntil. The manager runs camerad and dmonitoringmodeld while sentry_active() is true
(process_config.py). So the window also ends by itself if this process dies, and the param is cleared at every manager
start. It ends early when the ignition comes on, the car battery is low, or the device is hot.

Where: SENTRY_DIR/<date-time the session began>[-P]/ (-P: ignition on, gear in P). The oldest sessions are deleted to stay under TOTAL_LIMIT_MB.
"""
import os
import shutil
import struct
import time
import zlib

import numpy as np

PARAM_ON = "ArsSentry"
PARAM_UNTIL = "ArsSentryUntil"

SENTRY_DURATION = 30 * 60.     # s after ignition off
PARK_SETTLE_S = 5.             # s in P before a session starts (not while the lever passes through P)
SETTLE_S = 20.                 # s after ignition off before the cameras are started again (the drive's processes stop first)
LEAVE_S = 90.                  # s after ignition off tagged "leave": the driver getting out
LOOK_S = 1.0                   # s between looks
KEYFRAME_S = 60.               # s, a picture is saved at least this often
MIN_VOLTAGE_MV = 12000         # car battery; below this for LOW_VOLTAGE_COUNT looks the window ends
LOW_VOLTAGE_COUNT = 5
SCALE = 4                      # saved pictures are 1/SCALE of the camera size
MOTION_BLOCK = 16              # px, motion is judged on SCALE*MOTION_BLOCK... see motion_grid()
MOTION_DIFF = 10.              # change (0-255, any colour channel) of a block that counts as changed, after removing the common shift
MOTION_FRAC = 0.02             # share of changed blocks that counts as motion
REF_ALPHA = 0.05               # how fast the reference picture follows the scene
BURST_FRAMES = 15              # pictures per burst (about 3 s)
BURST_INTERVAL_S = 0.2
BURST_GAP_S = 20.              # s between two bursts of one camera
BURST_SCALE = 2                # burst pictures are 1/BURST_SCALE of the camera size, brightness only
SESSION_LIMIT_MB = 250
BURST_SHARE = 0.6
TOTAL_LIMIT_MB = 2000
MIN_FREE_MB = 3000             # no pictures are saved with less free space than this

SENTRY_DIR = os.environ.get("SENTRY_DIR", "/data/media/0/sentry")


def sentry_active(params, now: float | None = None) -> bool:
  """True while a sentry window is open. Used by the manager (process_config.py) to keep the cameras running."""
  try:
    until = params.get(PARAM_UNTIL)
    if until is None:
      return False
    left = float(until) - (time.monotonic() if now is None else now)
  except Exception:
    return False
  return 0. < left <= SENTRY_DURATION   # a value further ahead than a whole window is stale: ignore it


def png_bytes(img: np.ndarray) -> bytes:
  """Encode an (h, w, 3) colour or (h, w) grey uint8 picture as PNG with numpy and zlib only (no image library on the device)."""
  h, w = img.shape[:2]
  c = 3 if img.ndim == 3 else 1
  flat = img.reshape(h, w * c)
  raw = np.empty((h, 1 + w * c), dtype=np.uint8)
  raw[:, 0] = 1                              # PNG filter 1 (Sub): each byte minus the same channel of the pixel to its left
  raw[:, 1:1 + c] = flat[:, :c]
  raw[:, 1 + c:] = flat[:, c:] - flat[:, :-c]    # uint8 arithmetic wraps, as PNG wants

  def chunk(tag: bytes, data: bytes) -> bytes:
    return struct.pack(">I", len(data)) + tag + data + struct.pack(">I", zlib.crc32(tag + data) & 0xFFFFFFFF)

  return (b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 2 if c == 3 else 0, 0, 0, 0)) +
          chunk(b"IDAT", zlib.compress(raw.tobytes(), 3)) + chunk(b"IEND", b""))


def block_mean(a: np.ndarray, n: int) -> np.ndarray:
  h, w = (a.shape[0] // n) * n, (a.shape[1] // n) * n
  return a[:h, :w].reshape(h // n, n, w // n, n).mean(axis=(1, 3))


def small_rgb(data, width: int, height: int, stride: int, uv_offset: int) -> np.ndarray:
  """NV12 camera buffer -> RGB picture at 1/SCALE size (block averages, BT.601 as system/camerad/snapshot.py)."""
  buf = np.frombuffer(data, dtype=np.uint8)
  y = buf[:uv_offset].reshape(-1, stride)[:height, :width]
  uv = buf[uv_offset:uv_offset + stride * (height // 2)].reshape(-1, stride)[:height // 2, :width]
  ys = block_mean(y, SCALE)
  us = block_mean(uv[:, 0::2], SCALE // 2) - 128.
  vs = block_mean(uv[:, 1::2], SCALE // 2) - 128.
  h, w = min(ys.shape[0], us.shape[0]), min(ys.shape[1], us.shape[1])
  ys, us, vs = ys[:h, :w], us[:h, :w], vs[:h, :w]
  rgb = np.stack((ys + 1.13983 * vs, ys - 0.39465 * us - 0.58060 * vs, ys + 2.03211 * us), axis=-1)
  return rgb.clip(0, 255).astype(np.uint8)


def small_grey(data, width: int, height: int, stride: int, uv_offset: int) -> np.ndarray:
  """NV12 camera buffer -> brightness picture at 1/BURST_SCALE size."""
  y = np.frombuffer(data, dtype=np.uint8)[:uv_offset].reshape(-1, stride)[:height, :width]
  return block_mean(y, BURST_SCALE).astype(np.uint8)


def motion_grid(rgb: np.ndarray) -> np.ndarray:
  """The three colour channels on a coarse grid (MOTION_BLOCK/SCALE px of the small picture per cell).
  Colour, not brightness alone: a red car in front of a grey wall of the same brightness must still count."""
  n = max(MOTION_BLOCK // SCALE, 1)
  return np.stack([block_mean(rgb[..., i].astype(np.float32), n) for i in range(3)], axis=-1)


def red_fraction(rgb: np.ndarray) -> float:
  """Share of red pixels, dark red included. Logged only; stage 2 decides what a red vehicle is.
  Tuned on the owner's sample of the colour at night (median RGB 38, 18, 21: red about 1.8 x green and blue)."""
  r, g, b = (rgb[..., i].astype(np.int16) for i in range(3))
  return float(np.mean((r > 35) & (r * 10 > g * 15) & (r * 10 > b * 15)))


class Camera:
  """One camera stream: motion against a slowly following reference picture."""

  def __init__(self, name: str, client):
    self.name = name
    self.client = client
    self.ref: np.ndarray | None = None
    self.last_saved = -1e9
    self.last_burst = -1e9

  def look(self):
    """Returns (rgb, motion share) or None when there is no picture."""
    if not self.client.is_connected() and not self.client.connect(False):
      return None
    buf = self.client.recv()
    if buf is None:
      return None
    rgb = small_rgb(buf.data, buf.width, buf.height, buf.stride, buf.uv_offset)
    grid = motion_grid(rgb)
    if self.ref is None or self.ref.shape != grid.shape:
      self.ref = grid
      return rgb, 0.
    d = grid - self.ref
    d -= np.median(d, axis=(0, 1))   # a change of the whole picture (exposure, a cloud) is not motion
    frac = float(np.mean(np.abs(d).max(axis=2) > MOTION_DIFF))
    self.ref += REF_ALPHA * (grid - self.ref)
    return rgb, frac


  def burst(self, sleep) -> list[np.ndarray]:
    """BURST_FRAMES brightness pictures, BURST_INTERVAL_S apart (blocks for about 3 s)."""
    frames = []
    for i in range(BURST_FRAMES):
      if i:
        sleep(BURST_INTERVAL_S)
      buf = self.client.recv()
      if buf is not None:
        frames.append(small_grey(buf.data, buf.width, buf.height, buf.stride, buf.uv_offset))
    return frames


class Session:
  """One parking: its folder, its events.csv and its size limit."""

  def __init__(self, root: str, begin_wall: float, suffix: str = ""):
    self.dir = os.path.join(root, time.strftime("%Y%m%d-%H%M%S", time.localtime(begin_wall)) + suffix)
    os.makedirs(self.dir, exist_ok=True)
    self.bytes = 0
    self.csv = open(os.path.join(self.dir, "events.csv"), "a", buffering=1)
    if self.csv.tell() == 0:
      self.csv.write("time,since_off_s,camera,motion,red,face_left,face_right,tag,file\n")

  def record(self, since_off: float, cam: Camera, rgb: np.ndarray, motion: float, red: float, faces, now: float):
    tag = "leave" if 0. <= since_off < LEAVE_S else ("motion" if motion >= MOTION_FRAC else "")
    fn = ""
    want = motion >= MOTION_FRAC or now - cam.last_saved >= KEYFRAME_S
    if want and self.bytes < SESSION_LIMIT_MB * 1e6 and free_mb(self.dir) > MIN_FREE_MB:
      fn = f"{cam.name}_{time.strftime('%H%M%S')}.png"
      data = png_bytes(rgb)
      tmp = os.path.join(self.dir, "." + fn)
      with open(tmp, "wb") as f:
        f.write(data)
      os.replace(tmp, os.path.join(self.dir, fn))
      self.bytes += len(data)
      cam.last_saved = now
    fl, fr = faces
    self.csv.write(f"{time.strftime('%H:%M:%S')},{since_off:.0f},{cam.name},{motion:.4f},{red:.4f},{fl},{fr},{tag},{fn}\n")

  def record_burst(self, since_off: float, cam: Camera, frames: list[np.ndarray]):
    # bursts may use BURST_SHARE of a session's space, so a busy street cannot crowd out the ordinary pictures
    if not frames or self.bytes >= BURST_SHARE * SESSION_LIMIT_MB * 1e6 or free_mb(self.dir) <= MIN_FREE_MB:
      return
    stamp = time.strftime("%H%M%S")
    for i, frame in enumerate(frames):
      data = png_bytes(frame)
      fn = f"{cam.name}_{stamp}_b{i:02d}.png"
      tmp = os.path.join(self.dir, "." + fn)
      with open(tmp, "wb") as f:
        f.write(data)
      os.replace(tmp, os.path.join(self.dir, fn))
      self.bytes += len(data)
    self.csv.write(f"{time.strftime('%H:%M:%S')},{since_off:.0f},{cam.name},,,,,burst:{len(frames)}x{BURST_INTERVAL_S}s,{cam.name}_{stamp}_b00.png\n")

  def close(self, reason: str):
    self.csv.write(f"{time.strftime('%H:%M:%S')},,,,,,,end:{reason},\n")
    self.csv.close()


def free_mb(path: str) -> float:
  try:
    return shutil.disk_usage(path).free / 1e6
  except OSError:
    return 0.


def prune(root: str, limit_mb: float = TOTAL_LIMIT_MB):
  """Delete the oldest sessions until everything under root is below the limit."""
  try:
    sessions = sorted(d for d in os.listdir(root) if os.path.isdir(os.path.join(root, d)))
  except OSError:
    return
  sizes = {}
  for d in sessions:
    p = os.path.join(root, d)
    sizes[d] = sum(os.path.getsize(os.path.join(p, f)) for f in os.listdir(p) if os.path.isfile(os.path.join(p, f)))
  total = sum(sizes.values())
  for d in sessions[:-1]:   # never the newest
    if total <= limit_mb * 1e6:
      break
    shutil.rmtree(os.path.join(root, d), ignore_errors=True)
    total -= sizes[d]


class Sentry:
  """The state machine. Everything it needs from outside is passed in, so it can be run without a device."""

  def __init__(self, params, make_cameras, root: str = SENTRY_DIR, clock=time.monotonic, log=lambda msg: None, sleep=time.sleep):
    self.params = params
    self.make_cameras = make_cameras
    self.root = root
    self.clock = clock
    self.log = log
    self.sleep = sleep
    self.started_prev = False
    self.off_t: float | None = None      # monotonic time of the ignition-off edge, while a window is wanted
    self.off_wall = 0.
    self.session: Session | None = None
    self.park_t: float | None = None     # monotonic time the gear went to P with the ignition on
    self.park_session = False             # the open session is an ignition-on-in-P one
    self.cameras: list[Camera] = []
    self.low_voltage = 0
    self.last_look = -1e9
    self.params.remove(PARAM_UNTIL)       # a restart of this process ends any open window

  def _end(self, reason: str):
    self.params.remove(PARAM_UNTIL)
    if self.session is not None:
      self.session.close(reason)
      self.log(f"ARS510 sentry end: {reason}")
    self.session = None
    self.park_session = False
    self.cameras = []
    self.off_t = None
    self.low_voltage = 0

  def _look(self, since_off: float, faces, now: float):
    if now - self.last_look < LOOK_S:
      return
    self.last_look = now
    for cam in self.cameras:
      res = cam.look()
      if res is None:
        continue
      rgb, motion = res
      red = red_fraction(rgb) if cam.name == "road" else 0.
      self.session.record(since_off, cam, rgb, motion, red, faces, now)
      # something changed in front of the car: a short fast series, to see whether a lamp is flashing
      if cam.name == "road" and motion >= MOTION_FRAC and now - cam.last_burst >= BURST_GAP_S:
        cam.last_burst = now
        self.session.record_burst(since_off, cam, cam.burst(self.sleep))

  def _update_parked(self, parked: bool, faces, now: float):
    """Ignition on: watch while the gear is in P. The cameras are running anyway, so no window is opened."""
    if not (parked and self.params.get_bool(PARAM_ON)):
      self.park_t = None
      if self.park_session:
        self._end("left P")
      return
    if self.park_t is None:
      self.park_t = now
    if now - self.park_t < PARK_SETTLE_S:
      return
    if self.session is None:
      os.makedirs(self.root, exist_ok=True)
      prune(self.root)
      self.session = Session(self.root, time.time(), "-P")
      self.park_session = True
      self.cameras = self.make_cameras()
      self.log("ARS510 sentry start (P)")
    self._look(-1., faces, now)

  def update(self, started: bool, voltage_mv: int, overheated: bool, faces=("", ""), parked: bool = False):
    now = self.clock()
    if started:
      if self.off_t is not None:
        self._end("ignition")
      self._update_parked(parked, faces, now)
    elif self.started_prev:
      if self.park_session:
        self._end("ignition off")   # the after-ignition-off window below continues in a session of its own
      self.park_t = None
      # ignition just went off: open a window if the switch is on
      if self.params.get_bool(PARAM_ON):
        self.off_t, self.off_wall = now, time.time()
    self.started_prev = started
    if self.off_t is None:
      return
    since_off = now - self.off_t
    if since_off >= SENTRY_DURATION:
      return self._end("time")
    if overheated:
      return self._end("hot")
    self.low_voltage = self.low_voltage + 1 if 5000 < voltage_mv < MIN_VOLTAGE_MV else 0
    if self.low_voltage >= LOW_VOLTAGE_COUNT:
      return self._end("voltage")
    if since_off < SETTLE_S:
      return
    if self.session is None:
      os.makedirs(self.root, exist_ok=True)
      prune(self.root)
      self.session = Session(self.root, self.off_wall)
      self.cameras = self.make_cameras()
      self.params.put(PARAM_UNTIL, float(self.off_t + SENTRY_DURATION))
      self.log("ARS510 sentry start")
    self._look(since_off, faces, now)


def main():
  import openpilot.cereal.messaging as messaging
  from msgq.visionipc import VisionIpcClient
  from openpilot.cereal.visionipc import VisionStreamType
  from openpilot.common.params import Params
  from openpilot.common.swaglog import cloudlog

  def make_cameras():
    return [Camera("road", VisionIpcClient("camerad", VisionStreamType.VISION_STREAM_WIDE_ROAD, True)),
            Camera("cabin", VisionIpcClient("camerad", VisionStreamType.VISION_STREAM_CABIN, True))]

  sentry = Sentry(Params(), make_cameras, log=cloudlog.warning)
  try:
    # ars510: an independent thread that collects pictures of neighbouring-lane cars while driving (off by default)
    from openpilot.system.ars510_lampcap import start as start_lamp_capture
    start_lamp_capture(Params(), cloudlog)
  except Exception:
    cloudlog.exception("ARS510 lamp capture not started")
  def enum_is(value, *names) -> bool:
    # capnp enum values compare equal to their name; str() is a fallback for other bindings
    return any(value == n for n in names) or str(value) in names

  sm = messaging.SubMaster(["deviceState", "peripheralState", "driverStateV2", "carState"])
  seen = False
  while True:
    sm.update(500)
    seen = seen or sm.updated["deviceState"]
    if not seen:
      continue   # no device state yet: do not mistake the default (not started) for an ignition-off edge
    faces = ("", "")
    if sm.alive["driverStateV2"]:
      ds = sm["driverStateV2"]
      faces = (f"{ds.leftDriverData.faceProb:.2f}", f"{ds.rightDriverData.faceProb:.2f}")
    try:
      hot = enum_is(sm["deviceState"].thermalStatus, "overheated", "critical")
      parked = sm.alive["carState"] and enum_is(sm["carState"].gearShifter, "park")
      sentry.update(bool(sm["deviceState"].started), int(sm["peripheralState"].voltage), hot, faces, parked)
    except Exception:
      # never leave the cameras on because of an error here
      cloudlog.exception("ARS510 sentry failed")
      sentry._end("error")


if __name__ == "__main__":
  main()
