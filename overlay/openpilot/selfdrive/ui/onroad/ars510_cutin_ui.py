"""ars510: the cars the cut-in prediction wants marked (written by selfdrive/car/ars_observer.py), for the driving screen."""
import json
import time

CUTIN = '/dev/shm/ars510_cutin.json'
MAX_AGE_S = 0.4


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
