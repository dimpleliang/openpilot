"""Run on the device or on a copy of the directory. No third party dependencies."""
import json
import sys
from pathlib import Path
from collections import Counter
from statistics import median


def report(folder):
  n = Counter()
  differences = []
  for suffix in ('.3', '.2', '.1', ''):
    f = folder / ('tracks.jsonl' + suffix)
    if not f.exists():
      continue
    with f.open() as src:
      for line in src:
        try:
          row = json.loads(line)
        except ValueError:
          continue
        if 'objects' not in row:
          continue
        n['samples'] += 1
        n['multiple_objects'] += int(len(row['objects']) > 1)
        if row['fused'] and row['fused'][0]:
          n['lead1_radar' if row['fused'][0][2] else 'lead1_vision'] += 1
        if row['vision'] is None or row['acc'] is None or abs(row['age'][0]-row['age'][2]) > .10:
          n['missing_or_unsynced'] += 1
          continue
        if not row['acc']:
          n['no_acc_target'] += 1
          continue
        x,y = row['acc'][0]
        near = [(abs(x-d), d-x) for d,l,p in row['vision'] if p > .5 and abs(y-l) < 1.5 and abs(x-d) < max(5, .25*x)]
        if near:
          n['matched_samples'] += 1
          differences.append(min(near)[1])
        else:
          n['no_nearby_vision_lead'] += 1
  return dict(counts=dict(n), median_vision_minus_acc_m=round(median(differences),2) if differences else None)


if __name__ == '__main__':
  print(json.dumps(report(Path(sys.argv[1] if len(sys.argv)>1 else '/data/ars510_observer')), indent=2))
