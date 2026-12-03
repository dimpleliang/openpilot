# 12/02: like extract.py plus the planner's angle (controlsState angleState.steeringAngleDesiredDeg) so pre-unload
# (sent command != planner angle) is visible, and the route's commit / wall time. Output work/unw/data2/<route>.npz
import glob, os, sys, numpy as np, zstandard
from multiprocessing import Pool
ROOT = os.path.expanduser('~/ars510_rlogs'); sys.path[:0] = [ROOT + '/op', ROOT + '/op/opendbc_repo']
def seg(p):
  from openpilot.cereal import log
  R = []; want = out = des = np.nan; lat = 0.; info = None
  try:
    d = zstandard.ZstdDecompressor().decompressobj().decompress(open(p, 'rb').read())
    for m in log.Event.read_multiple_bytes(d, traversal_limit_in_words=2**61):
      w = m.which()
      if w == 'initData': info = (m.initData.gitCommit[:7], m.initData.wallTimeNanos / 1e9)
      elif w == 'carControl': want = m.carControl.actuators.steeringAngleDeg; lat = float(m.carControl.latActive)
      elif w == 'carOutput': out = m.carOutput.actuatorsOutput.steeringAngleDeg
      elif w == 'controlsState':
        ls = m.controlsState.lateralControlState
        if ls.which() == 'angleState': des = ls.angleState.steeringAngleDesiredDeg
      elif w == 'carState':
        c = m.carState
        R.append((m.logMonoTime / 1e9, c.vEgo, c.steeringAngleDeg, c.steeringRateDeg, want, out, lat, c.steeringTorque, c.steeringTorqueEps,
                  float(c.leftBlinker or c.rightBlinker), c.steeringAngleOffsetDeg, des, float(c.steerFaultTemporary or c.steerFaultPermanent)))
  except Exception as e:
    print('ERR', p, repr(e)[:80], flush=True)
  return np.array(R, dtype=np.float64).reshape(-1, 13), info
if __name__ == '__main__':
  os.makedirs(ROOT + '/work/unw/data2', exist_ok=True)
  with Pool(9) as pool:
    for r in sys.argv[1:]:
      fs = sorted(glob.glob(ROOT + '/raw/' + r + '--*/rlog.zst'), key=lambda p: int(p.split('--')[-1].split('/')[0]))
      res = pool.map(seg, fs); A = np.concatenate([x[0] for x in res]); info = next((x[1] for x in res if x[1]), ('?', 0))
      np.savez_compressed(ROOT + '/work/unw/data2/%s.npz' % r, a=A)
      t, v, ang, rate, want, out, lat, tq, tqe, bl, off, des, flt = A.T
      on = (lat > 0) & np.isfinite(des) & (np.abs(want - des) > 0.05)
      import time
      print(r, info[0], time.strftime('%m/%d %H:%M', time.localtime(info[1])), 'segs', len(fs), 'min %.0f' % (len(A) / 6000), 'active min %.0f' % ((lat > 0).sum() / 6000),
            'speed p50/p90 %.0f/%.0f km/h' % tuple(np.percentile(v * 3.6, [50, 90])), '| pre-unload samples', int(on.sum()), '| steer fault samples', int(flt.sum()), flush=True)
