"""ars510: the cars the cut-in prediction wants marked (written by selfdrive/car/ars_observer.py), for the driving screen.

The stock renderer (model_renderer.py) asks marker_size() for the size of its usual radar markers and calls
draw_cutin_marks() after it has drawn them; how the marks look is decided here, so changing it needs no patch."""
import json
import time

import numpy as np

CUTIN = '/dev/shm/ars510_cutin.json'
MAX_AGE_S = 0.4
# The usual radar markers: (half the diamond's diagonal, line width, dark outline width), px
MARKER_OWN_LANE = (18, 5, 9)       # red
MARKER_OTHER_LANE = (28, 6, 11)    # cyan
# The cut-in mark, drawn around the cyan marker of that car
RADIUS = 46
LINE, OUTLINE = 9, 15
AMBER = (255, 176, 0, 255)
DARK = (40, 26, 0, 230)
# Turn-signal icon: an arrow beside the car's marker, on the side the signal points to, flashing like an indicator.
# Written by the turn-signal detector (not built yet): TURN = [time, [[dRel, yRel, "L" or "R"], ...]]
TURN = '/dev/shm/ars510_turn.json'
ARROW_LEN, ARROW_HALF = 84, 40     # px: tip to tail, half height of the head
ARROW_GAP = 58                     # px from the marker's centre to the arrow's near end (clear of the 46 px cut-in mark)
ARROW_GREEN = (0, 235, 80, 255)
ARROW_DARK = (0, 40, 12, 240)
FLASH_HZ, FLASH_ON = 2.0, 0.65     # shown 65 % of each half second


# Speed number: red while the car is braking (the driver's pedal, or openpilot asking for a clear deceleration)
BRAKE_RED = (255, 64, 48, 255)
BRAKE_ON, BRAKE_OFF = -0.5, -0.25  # m/s2 asked for by openpilot: red from the first value on, white again above the second
_brake = [False]
_speed_hook = [False, 0]           # installed, attempts


def braking(sm) -> bool:
  """True while the brake pedal is pressed or openpilot's own speed control asks for BRAKE_ON or stronger."""
  try:
    if sm['carState'].brakePressed:
      return True
    cc = sm['carControl']
    accel = float(cc.actuators.accel) if cc.longActive else 0.
    _brake[0] = accel <= (BRAKE_OFF if _brake[0] else BRAKE_ON)
    return _brake[0]
  except Exception:
    _brake[0] = False
    return False


class _Red:
  """The stock colour table with WHITE replaced; everything else is passed through."""
  def __init__(self, base, red):
    self._base, self.WHITE = base, red

  def __getattr__(self, name):
    return getattr(self._base, name)


def install_speed_colour() -> bool:
  """Wrap the stock HUD's speed drawing so that the number is red while braking. Needs no patch: the stock function is
  called unchanged, only its colour table is swapped for that one call. Any surprise leaves the stock drawing as it is."""
  if _speed_hook[0] or _speed_hook[1] >= 5:
    return _speed_hook[0]
  _speed_hook[1] += 1
  try:
    from openpilot.selfdrive.ui.onroad import hud_renderer as H
    from openpilot.selfdrive.ui.ui_state import ui_state
    stock = H.HudRenderer._draw_current_speed
    if getattr(stock, 'ars510', False):
      _speed_hook[0] = True
      return True
    red = _Red(H.COLORS, H.rl.Color(*BRAKE_RED))

    def _draw_current_speed(self, rect):
      if not braking(ui_state.sm):
        return stock(self, rect)
      keep = H.COLORS
      H.COLORS = red
      try:
        return stock(self, rect)
      finally:
        H.COLORS = keep

    _draw_current_speed.ars510 = True
    H.HudRenderer._draw_current_speed = _draw_current_speed
    _speed_hook[0] = True
  except Exception:
    pass
  return _speed_hook[0]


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


def marker_size(own_lane: bool) -> tuple:
  return MARKER_OWN_LANE if own_lane else MARKER_OTHER_LANE


def draw_cutin_marks(renderer, rect, rl):
  """Called by ModelRenderer._draw_radar_objects, inside its own error handling, after the usual markers."""
  if not _speed_hook[0]:
    install_speed_colour()
  try:
    draw_turn_icons(renderer, rect, rl)
  except Exception:
    pass                       # an icon must never take the markers down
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


def turn_points() -> list:
  """[[dRel, yRel, "L" | "R"], ...]; empty when there is no detector output or it is stale."""
  try:
    with open(TURN) as f:
      stamp, cars = json.load(f)
    if not 0 <= time.monotonic() - stamp < MAX_AGE_S:
      return []
    return [[float(c[0]), float(c[1]), str(c[2])] for c in cars[:4] if str(c[2]) in ("L", "R")]
  except (OSError, ValueError, TypeError, IndexError):
    return []


def arrow_shape(x: float, cy: float, side: str):
  """Outline of the arrow, tip first, for a marker centred on (x, cy). "L": left of the marker, pointing left."""
  s = -1. if side == "L" else 1.
  near, tip = x + s * ARROW_GAP, x + s * (ARROW_GAP + ARROW_LEN)
  neck = tip - s * ARROW_HALF * 1.1
  h, t = ARROW_HALF, ARROW_HALF * 0.45
  return [(tip, cy), (neck, cy - h), (neck, cy - t), (near, cy - t), (near, cy + t), (neck, cy + t), (neck, cy + h)]


def draw_turn_icons(renderer, rect, rl, now=None):
  cars = turn_points()
  if not cars:
    return
  now = time.monotonic() if now is None else now
  if (now * FLASH_HZ) % 1. >= FLASH_ON:
    return
  path = renderer._path.raw_points
  for d, y, side in cars:
    z = float(np.interp(d, path[:, 0], path[:, 2]))
    pt = renderer._map_to_screen(d, -y, z + renderer._path_offset_z)
    if pt is None:
      continue
    x, bottom = map(float, pt)
    # A vehicle nearer than about 9 m has its road point in the bottom band of the screen, where nothing is drawn: until
    # 2026-12-21 its arrow was dropped (the car waiting in front at a light never showed one). Now the arrow is drawn at
    # the lowest allowed height instead.
    cy = min(bottom - 36, rect.y + rect.height - 190 - ARROW_HALF - 4)
    p = arrow_shape(x, cy, side)
    xs = [q[0] for q in p]
    if not (rect.x + 8 < min(xs) and max(xs) < rect.x + rect.width - 8 and rect.y + 80 < cy < rect.y + rect.height - 190):
      continue
    v = [rl.Vector2(a, b) for a, b in p]
    green, dark = rl.Color(*ARROW_GREEN), rl.Color(*ARROW_DARK)
    # filled with thick lines only (draw_line_ex is what the radar markers already use): the tail as one stroke, the
    # head as a fan of strokes from the tip to its base
    tip, neck, near = p[0][0], p[1][0], p[3][0]
    rl.draw_line_ex(rl.Vector2(near, cy), rl.Vector2(neck, cy), ARROW_HALF * 0.9, green)
    for k in range(-ARROW_HALF, ARROW_HALF + 1, 3):
      rl.draw_line_ex(rl.Vector2(tip, cy), rl.Vector2(neck, cy + k), 5, green)
    for start, end in zip(v, v[1:] + v[:1]):
      rl.draw_line_ex(start, end, 5, dark)


install_speed_colour()             # at import; tried again from draw_cutin_marks if the HUD was not importable yet
