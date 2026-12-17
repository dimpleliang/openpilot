"""ars510: the cars the cut-in prediction wants marked (written by selfdrive/car/ars_observer.py), for the driving screen.

The stock renderer (model_renderer.py) only calls draw_cutin_marks() after it has drawn the usual radar markers; how a
mark looks is decided here, so changing it needs no patch."""
import json
import time

import numpy as np

CUTIN = '/dev/shm/ars510_cutin.json'
MAX_AGE_S = 0.4
RADIUS = 46                  # px, half the diamond's diagonal (the usual radar markers: 18)
LINE, OUTLINE = 9, 15        # px (the usual markers: 5 and 9)
AMBER = (255, 176, 0, 255)
DARK = (40, 26, 0, 230)


def cutin_points() -> list:
  """[[dRel, yRel], ...] in radar convention (left positive); empty when the prediction is off or its data is stale."""
  try:
    with open(CUTIN) as f:
      stamp, marks = json.load(f)
    if not 0 <= time.monotonic() - stamp < MAX_AGE_S:
      return []
    return [[float(m[0]), float(m[1])] for m in marks[:4]]
  except (OSError, ValueError, TypeError, IndexError):
    return []


def draw_cutin_marks(renderer, rect, rl):
  """Called by ModelRenderer._draw_radar_objects, inside its own error handling, after the usual markers."""
  marks = cutin_points()
  if not marks:
    return
  path = renderer._path.raw_points
  for d, y in marks:
    z = float(np.interp(d, path[:, 0], path[:, 2]))
    pt = renderer._map_to_screen(d, -y, z + renderer._path_offset_z)   # radar y is left positive, the model right positive
    if pt is None:
      continue
    x, bottom = map(float, pt)
    cy = bottom - 36                                                   # same anchor as the usual marker of that car
    if not (rect.x + 38 < x < rect.x + rect.width - 38 and rect.y + 80 < cy < rect.y + rect.height - 190):
      continue
    r = RADIUS
    v = [rl.Vector2(x + dx, cy + dy) for dx, dy in ((0, -r), (r, 0), (0, r), (-r, 0), (0, -r))]
    for width, color in ((OUTLINE, rl.Color(*DARK)), (LINE, rl.Color(*AMBER))):
      for start, end in zip(v, v[1:]):
        rl.draw_line_ex(start, end, width, color)
