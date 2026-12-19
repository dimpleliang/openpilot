"""Pictures for the turn-signal detectors (ars510_turn.py), cut from the road camera's NV12 planes with numpy only.

Version 2 (cars): few numpy calls and integer arithmetic. On the device's little cores the first version took 24 ms per
vehicle and picture (17 ms of it for the lamp picture), so only one vehicle could be watched; this one takes about 5 ms.
P is the mean of 2 x 2 samples per output pixel on a regular grid (was the exact area mean), Lamp takes at most 2 x 2
samples per cell (was 4 x 4). The scooter picture is unchanged.

The detectors were tuned on pictures made from the recorded video with OpenCV: BGR -> area-mean resize -> COLOR_BGR2YUV. The camera
planes are BT.601 limited-range YUV (checked against 12 frames the device saved itself: mean difference 1.5 levels), so the same
picture is: area mean of each plane, then Y' = 1.164 (Y - 16), U' = 128 + 0.993 (U - 128), V' = 128 + 1.400 (V - 128)."""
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


def car_patch(yp, uvp, u, v, d_cam):
  """P (48, 96, 3) uint8 in OpenCV's YUV, or None when the 2.8 m x 1.4 m box leaves the picture or is under 24 px wide."""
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


def lamp_patch(yp, uvp, u, v, d_cam):
  """Lamp (56, 120) uint8 (3.5 m x 1.633 m box, zero outside the picture)."""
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
