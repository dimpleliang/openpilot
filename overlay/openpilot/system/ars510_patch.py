"""Pictures for the turn-signal detectors (ars510_turn.py), cut from the road camera's NV12 planes with numpy only.

Version 2 (cars): few numpy calls and integer arithmetic. On the device's little cores the first version took 24 ms per
vehicle and picture (17 ms of it for the lamp picture), so only one vehicle could be watched; this one takes about 5 ms.
P is the mean of 2 x 2 samples per output pixel on a regular grid (was the exact area mean), Lamp takes at most 2 x 2
samples per cell (was 4 x 4). The scooter picture is unchanged.

The detectors were tuned on pictures made from the recorded video with OpenCV: BGR -> area-mean resize -> COLOR_BGR2YUV. The camera
planes are BT.601 limited-range YUV (checked against 12 frames the device saved itself: mean difference 1.5 levels), so the same
picture is: area mean of each plane, then Y' = 1.164 (Y - 16), U' = 128 + 0.993 (U - 128), V' = 128 + 1.400 (V - 128).

Version 3 (cars): the same two pictures, byte for byte, from a small C helper (_C_SRC below). It is compiled once in the
background with the device's own compiler into CACHE_DIR, named after the hash of its source, and loaded with ctypes. Until
it is there, and whenever compiling or loading fails or the self-check on load disagrees, the numpy code below is used: the
helper can only make the pictures cheaper, never different. ARS510_PATCH_C=0 turns it off."""
import ctypes
import hashlib
import os
import subprocess
import threading

import numpy as np

FOCAL = 2648.
CAR_BOX_M, CAR_OUT = (2.8, 1.4), (96, 48)            # P: metres (w, h), pixels (w, h)
LAMP_BOX_M, LAMP_OUT = (3.5, 1.6333334), (120, 56)
SCOOTER_BOX_M, SCOOTER_OUT = (1.4, 1.4), (128, 128)
LAMP_KMAX = 2          # near cars: at most 2 x 2 source pixels per lamp cell
CAR_ST = 2             # near cars: 2 x 2 source pixels per pixel of P
AREA_OVERSAMPLE = 2    # near cars: thin the source to this many pixels per output pixel before averaging


def _area(plane, x0, x1, y0, y1, ow, oh):
  """Mean of plane[y0:y1, x0:x1] (fractional bounds, inside the plane) over an ow x oh grid, as float32 (oh, ow)."""
  st = int((x1 - x0) / (ow * AREA_OVERSAMPLE))
  if st > 1:                                   # thin a large source first; bounds scale with it
    xs, ys = int(np.floor(x0)), int(np.floor(y0))
    plane = plane[ys:int(np.ceil(y1)):st, xs:int(np.ceil(x1)):st]
    x0, x1, y0, y1 = (x0 - xs) / st, min((x1 - xs) / st, plane.shape[1]), (y0 - ys) / st, min((y1 - ys) / st, plane.shape[0])
  xa, xb, ya, yb = int(np.floor(x0)), int(np.ceil(x1)), int(np.floor(y0)), int(np.ceil(y1))
  a = plane[ya:yb, xa:xb].astype(np.float32)
  ex = np.linspace(x0 - xa, x1 - xa, ow + 1); ey = np.linspace(y0 - ya, y1 - ya, oh + 1)
  def integ(c, e, axis):                       # integral of the piecewise-constant signal up to the fractional positions e
    i = np.minimum(e.astype(np.int64), a.shape[axis] - 1); f = (e - i).astype(np.float32)
    lo = np.take(c, i, axis=axis); nxt = np.take(c, i + 1, axis=axis)
    shape = [1, 1]; shape[axis] = -1
    return lo + (nxt - lo) * f.reshape(shape)
  cx = np.concatenate([np.zeros((a.shape[0], 1), np.float32), np.cumsum(a, axis=1, dtype=np.float32)], axis=1)
  rows = np.diff(integ(cx, ex, 1), axis=1)                                   # (h, ow)
  a = rows
  cy = np.concatenate([np.zeros((1, a.shape[1]), np.float32), np.cumsum(a, axis=0, dtype=np.float32)], axis=0)
  out = np.diff(integ(cy, ey, 0), axis=0)                                    # (oh, ow)
  return out / np.float32((x1 - x0) / ow * (y1 - y0) / oh)


def _box(u, v, d_cam, box_m, shape):
  m = FOCAL / d_cam
  x0, x1 = int(round(u - box_m[0] / 2 * m)), int(round(u + box_m[0] / 2 * m)); y0, y1 = int(round(v - box_m[1] / 2 * m)), int(round(v + box_m[1] / 2 * m))
  return x0, x1, y0, y1


_A = np.arange(256, dtype=np.float32)
_LY = np.clip(np.round(1.164 * (_A - 16.) * 4), 0, 1020).astype(np.int16)      # Y' in quarter levels
_LB = np.round(-0.993 * (_A - 128.) * 4).astype(np.int16); _LR = np.round(1.400 * (_A - 128.) * 4).astype(np.int16)
_PY = np.clip(np.round(1.164 * (_A - 16.) * 16), 0, 255 * 16).astype(np.uint16)                 # Y' in 1/16 levels
_PU = np.clip(np.round((128. + 0.993 * (_A - 128.)) * 16), 0, 255 * 16).astype(np.uint16)
_PV = np.clip(np.round((128. + 1.400 * (_A - 128.)) * 16), 0, 255 * 16).astype(np.uint16)



def _grid(lo, size, n):
  return lo + ((np.arange(n) + 0.5) * (size / float(n))).astype(np.int64)


_C_SRC = r"""
#include <stdint.h>
static int16_t LY[256], LB[256], LR[256];
static uint16_t PY[256], PU[256], PV[256];
void ars_init(const int16_t *ly, const int16_t *lb, const int16_t *lr, const uint16_t *py, const uint16_t *pu, const uint16_t *pv) {
  for (int i = 0; i < 256; i++) { LY[i] = ly[i]; LB[i] = lb[i]; LR[i] = lr[i]; PY[i] = py[i]; PU[i] = pu[i]; PV[i] = pv[i]; }
}
/* P: 48 x 96 x 3. The box x0..x1, y0..y1 lies inside the picture (checked by the caller); st is 1 or 2. */
void ars_car(const uint8_t *yp, const uint8_t *uvp, int W, int x0, int x1, int y0, int y1, int st, uint8_t *out) {
  int xs[192], ys[96]; const int nx = 96 * st, ny = 48 * st;
  const double fx = (double)(x1 - x0) / (double)nx, fy = (double)(y1 - y0) / (double)ny;
  for (int i = 0; i < nx; i++) xs[i] = x0 + (int)((i + 0.5) * fx);
  for (int i = 0; i < ny; i++) ys[i] = y0 + (int)((i + 0.5) * fy);
  if (st == 1) {
    for (int r = 0; r < 48; r++) {
      const uint8_t *yr = yp + (long)ys[r] * W, *ur = uvp + (long)(ys[r] >> 1) * W;
      for (int c = 0; c < 96; c++) {
        const int x = xs[c], xu = (x >> 1) << 1;
        *out++ = (uint8_t)((PY[yr[x]] + 8) >> 4); *out++ = (uint8_t)((PU[ur[xu]] + 8) >> 4); *out++ = (uint8_t)((PV[ur[xu + 1]] + 8) >> 4);
      }
    }
  } else {
    for (int r = 0; r < 48; r++) {
      const uint8_t *ya = yp + (long)ys[2 * r] * W, *yb = yp + (long)ys[2 * r + 1] * W;
      const uint8_t *ua = uvp + (long)(ys[2 * r] >> 1) * W, *ub = uvp + (long)(ys[2 * r + 1] >> 1) * W;
      for (int c = 0; c < 96; c++) {
        const int xa = xs[2 * c], xb = xs[2 * c + 1], ua_ = (xa >> 1) << 1, ub_ = (xb >> 1) << 1;
        *out++ = (uint8_t)((PY[ya[xa]] + PY[ya[xb]] + PY[yb[xa]] + PY[yb[xb]] + 32) >> 6);
        *out++ = (uint8_t)((PU[ua[ua_]] + PU[ua[ub_]] + PU[ub[ua_]] + PU[ub[ub_]] + 32) >> 6);
        *out++ = (uint8_t)((PV[ua[ua_ + 1]] + PV[ua[ub_ + 1]] + PV[ub[ua_ + 1]] + PV[ub[ub_ + 1]] + 32) >> 6);
      }
    }
  }
}
static inline int warm(const uint8_t *yp, const uint8_t *uvp, int W, int H, int x, int y) {
  if (x < 0 || x >= W || y < 0 || y >= H) return 0;
  const uint8_t *ur = uvp + (long)(y >> 1) * W + ((x >> 1) << 1);
  const int yy = LY[yp[(long)y * W + x]], b = LB[ur[0]], br = b + LR[ur[1]];
  int s = yy + br + b - 512; const int s2 = 4 * br - 320, s3 = 2 * yy - 384;
  if (s2 < s) s = s2;
  if (s3 < s) s = s3;
  return s < 0 ? 0 : s > 1020 ? 1020 : s;
}
/* Lamp: 56 x 120, zero outside the picture; k is 1 or 2. */
void ars_lamp(const uint8_t *yp, const uint8_t *uvp, int W, int H, int a0, int a1, int b0, int b1, int k, uint8_t *out) {
  int xs[240], ys[112]; const int nx = 120 * k, ny = 56 * k;
  const double fx = (double)(a1 - a0) / (double)nx, fy = (double)(b1 - b0) / (double)ny;
  for (int i = 0; i < nx; i++) xs[i] = a0 + (int)(i * fx);
  for (int i = 0; i < ny; i++) ys[i] = b0 + (int)(i * fy);
  if (k == 1) {
    for (int r = 0; r < 56; r++) for (int c = 0; c < 120; c++) *out++ = (uint8_t)((warm(yp, uvp, W, H, xs[c], ys[r]) + 2) >> 2);
  } else {
    for (int r = 0; r < 56; r++) for (int c = 0; c < 120; c++) {
      const int p = warm(yp, uvp, W, H, xs[2 * c], ys[2 * r]), q = warm(yp, uvp, W, H, xs[2 * c + 1], ys[2 * r]);
      const int t = warm(yp, uvp, W, H, xs[2 * c], ys[2 * r + 1]), w = warm(yp, uvp, W, H, xs[2 * c + 1], ys[2 * r + 1]);
      const int hi1 = p > q ? p : q, lo1 = p > q ? q : p, hi2 = t > w ? t : w, lo2 = t > w ? w : t;
      const int mx = hi1 > hi2 ? hi1 : hi2, mn = hi1 > hi2 ? hi2 : hi1, lo = lo1 > lo2 ? lo1 : lo2;
      *out++ = (uint8_t)((mx + (mn > lo ? mn : lo) + 4) >> 3);
    }
  }
}
"""
CACHE_DIR = os.environ.get("ARS510_CACHE", "/data/ars510_cache")
_C = None              # the loaded helper; False after a failure (numpy from then on)
_C_LOCK = threading.Lock()
_C_BUILDING = False
_U8 = ctypes.POINTER(ctypes.c_uint8)


def _c_path():
  return os.path.join(CACHE_DIR, "ars510_patch_%s.so" % hashlib.sha256(_C_SRC.encode()).hexdigest()[:16])


def _c_build():
  """Compile the helper (background thread, lowest priority). Any failure just leaves the numpy code in use."""
  global _C, _C_BUILDING
  try:
    os.makedirs(CACHE_DIR, exist_ok=True)
    so = _c_path(); src = so[:-3] + ".c"; tmp = so + ".%d.tmp" % os.getpid()
    with open(src, "w") as f:
      f.write(_C_SRC)
    for cc in ("clang", "cc", "gcc"):
      try:
        r = subprocess.run(["nice", "-n", "19", cc, "-O3", "-shared", "-fPIC", "-o", tmp, src], capture_output=True, timeout=120)
      except (OSError, subprocess.TimeoutExpired):
        continue
      if r.returncode == 0 and os.path.getsize(tmp) > 0:
        os.replace(tmp, so)
        break
    else:
      _C = False
  except Exception:
    _C = False
  finally:
    _C_BUILDING = False


def _c_check(lib):
  """The helper must give exactly the numpy pictures on a fixed test frame (inside, near, far and partly outside)."""
  rng = np.random.RandomState(510); H, W = 240, 400
  yp = rng.randint(0, 256, (H, W)).astype(np.uint8); uvp = rng.randint(0, 256, (H // 2, W)).astype(np.uint8)
  for u, v, d in ((200., 120., 12.), (200., 120., 45.), (150., 100., 80.), (30., 60., 30.), (390., 230., 25.), (200., 120., 5.)):
    a = _car_np(yp, uvp, u, v, d); b = _car_c(lib, yp, uvp, u, v, d)
    if (a is None) != (b is None) or (a is not None and not np.array_equal(a, b)): return False
    a = _lamp_np(yp, uvp, u, v, d); b = _lamp_c(lib, yp, uvp, u, v, d)
    if (a is None) != (b is None) or (a is not None and not np.array_equal(a, b)): return False
  return True


def _c_lib():
  """The helper, or None while it is not available. Starts the build once when the compiled file is missing."""
  global _C, _C_BUILDING
  if _C is not None:
    return _C or None
  if os.environ.get("ARS510_PATCH_C", "1") == "0":
    _C = False
    return None
  with _C_LOCK:
    if _C is not None:
      return _C or None
    so = _c_path()
    if not os.path.exists(so):
      if not _C_BUILDING:
        _C_BUILDING = True
        threading.Thread(target=_c_build, daemon=True).start()
      return None
    try:
      lib = ctypes.CDLL(so)
      lib.ars_init.argtypes = [ctypes.c_void_p] * 6; lib.ars_init.restype = None
      lib.ars_car.argtypes = [ctypes.c_void_p, ctypes.c_void_p] + [ctypes.c_int] * 6 + [ctypes.c_void_p]; lib.ars_car.restype = None
      lib.ars_lamp.argtypes = [ctypes.c_void_p, ctypes.c_void_p] + [ctypes.c_int] * 7 + [ctypes.c_void_p]; lib.ars_lamp.restype = None
      lib.ars_init(*[np.ascontiguousarray(t).ctypes.data for t in (_LY, _LB, _LR, _PY, _PU, _PV)])
      _C = lib if _c_check(lib) else False
    except Exception:
      _C = False
    return _C or None


def _planes_ok(yp, uvp):
  """The helper reads the planes as plain rows of W bytes."""
  return (yp.dtype == np.uint8 and uvp.dtype == np.uint8 and yp.flags.c_contiguous and uvp.flags.c_contiguous
          and uvp.shape[1] == yp.shape[1] and yp.shape[1] % 2 == 0 and uvp.shape[0] * 2 >= yp.shape[0])


def _car_c(lib, yp, uvp, u, v, d_cam):
  H, W = yp.shape; x0, x1, y0, y1 = _box(u, v, d_cam, CAR_BOX_M, yp.shape)
  if x0 < 0 or y0 < 0 or x1 > W or y1 > H or x1 - x0 < 24: return None
  out = np.empty((CAR_OUT[1], CAR_OUT[0], 3), np.uint8)
  lib.ars_car(yp.ctypes.data, uvp.ctypes.data, W, x0, x1, y0, y1, CAR_ST if x1 - x0 >= CAR_OUT[0] * CAR_ST else 1, out.ctypes.data)
  return out


def _lamp_c(lib, yp, uvp, u, v, d_cam):
  H, W = yp.shape; a0, a1, b0, b1 = _box(u, v, d_cam, LAMP_BOX_M, yp.shape)
  w, h = a1 - a0, b1 - b0
  if w < 8 or h < 4: return None
  out = np.empty((LAMP_OUT[1], LAMP_OUT[0]), np.uint8)
  lib.ars_lamp(yp.ctypes.data, uvp.ctypes.data, W, H, a0, a1, b0, b1, min(LAMP_KMAX, max(1, int(np.ceil(w / float(LAMP_OUT[0]))))), out.ctypes.data)
  return out


def car_patch(yp, uvp, u, v, d_cam):
  """P (48, 96, 3) uint8 in OpenCV's YUV, or None when the 2.8 m x 1.4 m box leaves the picture or is under 24 px wide."""
  lib = _c_lib()
  if lib is not None and _planes_ok(yp, uvp):
    return _car_c(lib, yp, uvp, u, v, d_cam)
  return _car_np(yp, uvp, u, v, d_cam)


def lamp_patch(yp, uvp, u, v, d_cam):
  """Lamp (56, 120) uint8 (3.5 m x 1.633 m box, zero outside the picture)."""
  lib = _c_lib()
  if lib is not None and _planes_ok(yp, uvp):
    return _lamp_c(lib, yp, uvp, u, v, d_cam)
  return _lamp_np(yp, uvp, u, v, d_cam)


def helper_state():
  """'c', 'numpy' (helper failed or turned off) or 'building' - for the status line."""
  return "c" if _C else "numpy" if _C is False else "building"


def _car_np(yp, uvp, u, v, d_cam):
  H, W = yp.shape; x0, x1, y0, y1 = _box(u, v, d_cam, CAR_BOX_M, yp.shape)
  if x0 < 0 or y0 < 0 or x1 > W or y1 > H or x1 - x0 < 24: return None
  ow, oh = CAR_OUT; st = CAR_ST if x1 - x0 >= ow * CAR_ST else 1
  xs = _grid(x0, x1 - x0, ow * st); ys = _grid(y0, y1 - y0, oh * st)
  iy = (ys * W)[:, None] + xs                                   # flat indices into the Y plane
  iu = ((ys >> 1) * W)[:, None] + ((xs >> 1) << 1)              # ... into the interleaved UV plane (U; V is the next byte)
  out = np.empty((oh, ow, 3), np.uint16); uvf = uvp.reshape(-1)
  for c, v_ in enumerate((_PY[yp.reshape(-1)[iy]], _PU[uvf[iu]], _PV[uvf[iu + 1]])):
    if st == 1:
      out[..., c] = (v_ + 8) >> 4
    else:                                                       # 2 x 2 block mean as three additions of strided views
      out[..., c] = (v_[0::2, 0::2] + v_[0::2, 1::2] + v_[1::2, 0::2] + v_[1::2, 1::2] + 32) >> 6
  return out.astype(np.uint8)


def _lamp_np(yp, uvp, u, v, d_cam):
  H, W = yp.shape; a0, a1, b0, b1 = _box(u, v, d_cam, LAMP_BOX_M, yp.shape)
  w, h = a1 - a0, b1 - b0
  if w < 8 or h < 4: return None
  ow, oh = LAMP_OUT; k = min(LAMP_KMAX, max(1, int(np.ceil(w / float(ow)))))
  xs = a0 + (np.arange(ow * k) * (w / float(ow * k))).astype(np.int64); ys = b0 + (np.arange(oh * k) * (h / float(oh * k))).astype(np.int64)
  inside = a0 >= 0 and b0 >= 0 and a1 <= W and b1 <= H
  if not inside:
    okx = (xs >= 0) & (xs < W); oky = (ys >= 0) & (ys < H); xs = np.clip(xs, 0, W - 1); ys = np.clip(ys, 0, H - 1)
  iy = (ys * W)[:, None] + xs; iu = ((ys >> 1) * W)[:, None] + ((xs >> 1) << 1); uvf = uvp.reshape(-1)
  y = _LY[yp.reshape(-1)[iy]]; b = _LB[uvf[iu]]; br = b + _LR[uvf[iu + 1]]
  s = y + br + b - 512; np.minimum(s, 4 * br - 320, out=s); np.minimum(s, 2 * y - 384, out=s); np.clip(s, 0, 1020, out=s)
  if not inside:
    s[~oky] = 0; s[:, ~okx] = 0
  if k == 1: return ((s + 2) >> 2).astype(np.uint8)
  s = s.reshape(oh, 2, ow, 2)
  hi1 = np.maximum(s[:, 0, :, 0], s[:, 0, :, 1]); lo1 = np.minimum(s[:, 0, :, 0], s[:, 0, :, 1])
  hi2 = np.maximum(s[:, 1, :, 0], s[:, 1, :, 1]); lo2 = np.minimum(s[:, 1, :, 0], s[:, 1, :, 1])
  top = np.maximum(hi1, hi2) + np.maximum(np.minimum(hi1, hi2), np.maximum(lo1, lo2))      # the two largest of the four
  return ((top + 4) >> 3).astype(np.uint8)


def scooter_patch(yp, uvp, u, v, d_cam):
  """S (128, 128, 3) uint8 BGR of the 1.4 m square box, or None when it leaves the picture or is under 40 px wide."""
  H, W = yp.shape; x0, x1, y0, y1 = _box(u, v, d_cam, SCOOTER_BOX_M, yp.shape)
  if x0 < 0 or y0 < 0 or x1 > W or y1 > H or x1 - x0 < 40: return None
  ow, oh = SCOOTER_OUT
  if x1 - x0 >= ow:
    Y = _area(yp, x0, x1, y0, y1, ow, oh)
  else:                                         # box smaller than the picture: sample instead of averaging
    xs = np.clip((x0 + (np.arange(ow) + 0.5) * (x1 - x0) / ow).astype(np.int64), 0, W - 1); ys = np.clip((y0 + (np.arange(oh) + 0.5) * (y1 - y0) / oh).astype(np.int64), 0, H - 1)
    Y = yp[np.ix_(ys, xs)].astype(np.float32)
  if (x1 - x0) / 2 >= ow:
    U = _area(uvp[:, 0::2], x0 / 2, x1 / 2, y0 / 2, y1 / 2, ow, oh); V = _area(uvp[:, 1::2], x0 / 2, x1 / 2, y0 / 2, y1 / 2, ow, oh)
  else:
    xs = np.clip((x0 + (np.arange(ow) + 0.5) * (x1 - x0) / ow).astype(np.int64), 0, W - 1); ys = np.clip((y0 + (np.arange(oh) + 0.5) * (y1 - y0) / oh).astype(np.int64), 0, H - 1)
    uvr = uvp[ys // 2]; U = uvr[:, (xs // 2) * 2].astype(np.float32); V = uvr[:, (xs // 2) * 2 + 1].astype(np.float32)
  y = 1.164 * (Y - 16.); cb = U - 128.; cr = V - 128.
  out = np.empty((oh, ow, 3), np.float32)
  out[..., 0] = y + 2.018 * cb; out[..., 1] = y - 0.391 * cb - 0.813 * cr; out[..., 2] = y + 1.596 * cr
  return np.clip(out + 0.5, 0, 255).astype(np.uint8)
