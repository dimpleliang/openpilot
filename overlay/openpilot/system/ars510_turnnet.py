"""ars510: a small picture classifier for turn signals, run with numpy only (no torch / tinygrad on the device).

One 160x120 RGB picture of a car's rear -> probabilities (none, brake, left, right). The weights
(ars510_turnnet.npz) were fitted on the TLD-LOKI set (Hugging Face ChaiJohn/TLD: 54,638 car pictures from 1920x1208
frames, 4,845 of them with a turn signal) and are the "second version" of the study: on scenarios kept out of the
fitting a single picture with left+right >= 0.7 finds 27 % of the pictures labelled as signalling (about half of those
show the lamp in its dark phase) and fires on 1.4 % of the others; the side is right 96 % of the time.
It has never been measured on this car's camera. Display only.
"""
import os

import numpy as np

WEIGHTS = os.path.join(os.path.dirname(os.path.abspath(__file__)), "ars510_turnnet.npz")
IN_W, IN_H = 160, 120
CLASSES = ("none", "brake", "left", "right")


def _conv(x: np.ndarray, w: np.ndarray, b: np.ndarray, stride: int, pad: int) -> np.ndarray:
  """x: (C, H, W); w: (O, C*k*k) laid out as (C, ky, kx); returns relu(conv + b): (O, H', W')."""
  c, h, wd = x.shape
  k = int(round((w.shape[1] / c) ** 0.5))
  xp = np.zeros((c, h + 2 * pad, wd + 2 * pad), np.float32)
  xp[:, pad:pad + h, pad:pad + wd] = x
  ho, wo = (h + 2 * pad - k) // stride + 1, (wd + 2 * pad - k) // stride + 1
  cols = np.empty((c, k, k, ho, wo), np.float32)
  for i in range(k):
    for j in range(k):
      cols[:, i, j] = xp[:, i:i + stride * ho:stride, j:j + stride * wo:stride]
  out = w @ cols.reshape(c * k * k, ho * wo)
  out += b[:, None]
  np.maximum(out, 0, out=out)
  return out.reshape(-1, ho, wo)


def _pool2(x: np.ndarray) -> np.ndarray:
  c, h, w = x.shape
  h2, w2 = h // 2, w // 2
  return x[:, :h2 * 2, :w2 * 2].reshape(c, h2, 2, w2, 2).max(axis=(2, 4))


def _adaptive_avg(x: np.ndarray, oh: int, ow: int) -> np.ndarray:
  c, h, w = x.shape
  out = np.empty((c, oh, ow), np.float32)
  for i in range(oh):
    r0, r1 = (i * h) // oh, -((-(i + 1) * h) // oh)
    for j in range(ow):
      c0, c1 = (j * w) // ow, -((-(j + 1) * w) // ow)
      out[:, i, j] = x[:, r0:r1, c0:c1].mean(axis=(1, 2))
  return out


class TurnNet:
  def __init__(self, path: str = WEIGHTS):
    z = np.load(path)
    self.layers = [(z[f"w{i}"].astype(np.float32), z[f"b{i}"].astype(np.float32)) for i in range(5)]
    self.fc_w, self.fc_b = z["fc_w"].astype(np.float32), z["fc_b"].astype(np.float32)

  def __call__(self, rgb: np.ndarray) -> np.ndarray:
    """rgb: (120, 160, 3) uint8. Returns the 4 class probabilities."""
    x = (rgb.astype(np.float32).transpose(2, 0, 1) / 255. - 0.45) / 0.25
    x = _conv(x, *self.layers[0], stride=2, pad=2)            # 160x120 -> 80x60
    x = _pool2(_conv(x, *self.layers[1], stride=1, pad=1))   # -> 40x30
    x = _pool2(_conv(x, *self.layers[2], stride=1, pad=1))   # -> 20x15
    x = _pool2(_conv(x, *self.layers[3], stride=1, pad=1))   # -> 10x7
    x = _conv(x, *self.layers[4], stride=1, pad=1)
    v = self.fc_w @ _adaptive_avg(x, 3, 4).ravel() + self.fc_b
    v = np.exp(v - v.max())
    return v / v.sum()
