"""Pictures for the turn-signal detectors (ars510_turn.py), cut from the road camera's NV12 planes with numpy only.

The detectors were tuned on pictures made from the recorded video with OpenCV: BGR -> area-mean resize -> COLOR_BGR2YUV. The camera
planes are BT.601 limited-range YUV (checked against 12 frames the device saved itself: mean difference 1.5 levels), so the same
picture is: area mean of each plane, then Y' = 1.164 (Y - 16), U' = 128 + 0.993 (U - 128), V' = 128 + 1.400 (V - 128)."""
import numpy as np

FOCAL = 2648.
CAR_BOX_M, CAR_OUT = (2.8, 1.4), (96, 48)            # P: metres (w, h), pixels (w, h)
LAMP_BOX_M, LAMP_OUT = (3.5, 1.6333334), (120, 56)
SCOOTER_BOX_M, SCOOTER_OUT = (1.4, 1.4), (128, 128)
LAMP_KMAX = 4          # near cars: at most 4 x 4 source pixels per lamp cell (a near lamp is many pixels wide)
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


def car_patch(yp, uvp, u, v, d_cam):
  """P (48, 96, 3) uint8 in OpenCV's YUV, or None when the 2.8 m x 1.4 m box leaves the picture or is under 24 px wide."""
  H, W = yp.shape; x0, x1, y0, y1 = _box(u, v, d_cam, CAR_BOX_M, yp.shape)
  if x0 < 0 or y0 < 0 or x1 > W or y1 > H or x1 - x0 < 24: return None
  ow, oh = CAR_OUT
  Y = _area(yp, x0, x1, y0, y1, ow, oh)
  U = _area(uvp[:, 0::2], x0 / 2, x1 / 2, y0 / 2, y1 / 2, ow, oh); V = _area(uvp[:, 1::2], x0 / 2, x1 / 2, y0 / 2, y1 / 2, ow, oh)
  out = np.empty((oh, ow, 3), np.float32)
  out[..., 0] = 1.164 * (Y - 16.); out[..., 1] = 128. + 0.993 * (U - 128.); out[..., 2] = 128. + 1.400 * (V - 128.)
  return np.clip(out + 0.5, 0, 255).astype(np.uint8)


def lamp_patch(yp, uvp, u, v, d_cam):
  """Lamp (56, 120) uint8: per cell the mean of the two largest warm-brightness scores of the source pixels (3.5 m x 1.633 m box,
  zero outside the picture). Source pixels are picked on a k x k grid per cell, k = ceil(box width / 120), as in the tuning data."""
  H, W = yp.shape; a0, a1, b0, b1 = _box(u, v, d_cam, LAMP_BOX_M, yp.shape)
  w, h = a1 - a0, b1 - b0
  if w < 8 or h < 4: return None
  ow, oh = LAMP_OUT; k = min(LAMP_KMAX, max(1, int(np.ceil(w / float(ow)))))
  xs = a0 + (np.arange(ow * k) * (w / float(ow * k))).astype(np.int64); ys = b0 + (np.arange(oh * k) * (h / float(oh * k))).astype(np.int64)
  okx = (xs >= 0) & (xs < W); oky = (ys >= 0) & (ys < H); xc = np.clip(xs, 0, W - 1); yc = np.clip(ys, 0, H - 1)
  Y = 1.164 * (yp[np.ix_(yc, xc)].astype(np.float32) - 16.)
  uvr = uvp[yc // 2]; U = uvr[:, (xc // 2) * 2].astype(np.float32); V = uvr[:, (xc // 2) * 2 + 1].astype(np.float32)
  Y = np.clip(Y, 0, 255); b = -0.993 * (U - 128.); r = 1.400 * (V - 128.)
  S = np.clip(np.minimum(np.minimum(Y + 2 * b + r - 128., 4 * (b + r) - 80.), 2 * Y - 96.), 0, 255)
  S[~oky] = 0; S[:, ~okx] = 0
  S = S.reshape(oh, k, ow, k).transpose(0, 2, 1, 3).reshape(oh, ow, k * k)
  if k == 1: return (S[..., 0] + 0.5).astype(np.uint8)
  top = np.partition(S, -2, axis=2)[..., -2:]
  return ((top[..., 0] + top[..., 1] + 1.) * 0.5).astype(np.uint8)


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
