# 12/03: when / where did the unusual events of the overnight trip happen?
import sys, os, glob, zstandard, time
from multiprocessing import Pool
ROOT = os.path.expanduser('~/ars510_rlogs'); sys.path[:0] = [ROOT + '/op', ROOT + '/op/opendbc_repo']
WATCH = ('canError', 'steerSaturated', 'resumeRequired', 'driverDistracted2', 'laneChangeBlocked', 'noGps', 'commIssue', 'locationdTemporaryError')
def seg(p):
  from openpilot.cereal import log
  R = []; v = 0.; en = False; ang = 0.; prev = set(); pa = ''; wall = None; tq = 0.; lat = False
  try:
    d = zstandard.ZstdDecompressor().decompressobj().decompress(open(p, 'rb').read())
    for m in log.Event.read_multiple_bytes(d, traversal_limit_in_words=2**61):
      w = m.which(); t = m.logMonoTime / 1e9
      if w == 'clocks' and wall is None and m.clocks.wallTimeNanos > 1.7e18: wall = m.clocks.wallTimeNanos / 1e9 - t
      elif w == 'carState': c = m.carState; v = c.vEgo; en = bool(c.cruiseState.enabled); ang = c.steeringAngleDeg; tq = c.steeringTorque
      elif w == 'carControl': lat = bool(m.carControl.latActive)
      elif w == 'onroadEvents':
        names = set(str(e.name) for e in m.onroadEvents)
        for nm in names - prev:
          if nm in WATCH: R.append((t, nm, round(v * 3.6), en, lat, round(ang, 1), round(tq)))
        prev = names
      elif w == 'selfdriveState':
        a = m.selfdriveState.alertText1 + ' | ' + m.selfdriveState.alertText2
        if a != pa and ('Unknown' in a or 'IMMEDIATELY' in a): R.append((t, 'ALERT ' + a, round(v * 3.6), en, lat, round(ang, 1), round(tq)))
        pa = a
  except Exception as e: pass
  return [(time.strftime('%H:%M:%S', time.localtime(x[0] + (wall or 0))), p.split('--')[-1].split('/')[0]) + x[1:] for x in R]
if __name__ == '__main__':
  with Pool(9) as pool:
    for r in sys.argv[1:]:
      fs = sorted(glob.glob(ROOT + '/raw/' + r + '--*/rlog.zst'), key=lambda p: int(p.split('--')[-1].split('/')[0]))
      print('==', r)
      for P in pool.map(seg, fs):
        for x in P: print('  ', x)
