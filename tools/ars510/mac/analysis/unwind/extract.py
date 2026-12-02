# 12/02: steering dataset for the 'wheel trails the command when unwinding' work. One npz per route, 100 Hz (carState):
# t, v, ang (measured wheel deg), rate (deg/s), want (carControl actuators.steeringAngleDeg = planner, before rate limit),
# out (carOutput = what was sent to the EPS after limits / override logic), lat (latActive), tq (driver torque),
# tqe (EPS torque), bl (blinker), off (steeringAngleOffsetDeg).
import glob, os, sys, numpy as np, zstandard
from multiprocessing import Pool
ROOT = os.path.expanduser('~/ars510_rlogs'); sys.path[:0] = [ROOT + '/op', ROOT + '/op/opendbc_repo']

def seg(p):
  from openpilot.cereal import log
  R = []; want = out = np.nan; lat = 0.
  try:
    d = zstandard.ZstdDecompressor().decompressobj().decompress(open(p, 'rb').read())
    for m in log.Event.read_multiple_bytes(d, traversal_limit_in_words=2**61):
      w = m.which()
      if w == 'carControl': want = m.carControl.actuators.steeringAngleDeg; lat = float(m.carControl.latActive)
      elif w == 'carOutput': out = m.carOutput.actuatorsOutput.steeringAngleDeg
      elif w == 'carState':
        c = m.carState
        R.append((m.logMonoTime / 1e9, c.vEgo, c.steeringAngleDeg, c.steeringRateDeg, want, out, lat, c.steeringTorque, c.steeringTorqueEps,
                  float(c.leftBlinker or c.rightBlinker), c.steeringAngleOffsetDeg))
  except Exception as e:
    print('ERR', p, repr(e)[:80], flush=True)
  return np.array(R, dtype=np.float64).reshape(-1, 11)

if __name__ == '__main__':
  os.makedirs(ROOT + '/work/unw/data', exist_ok=True)
  with Pool(9) as pool:
    for r in sys.argv[1:]:
      dst = ROOT + '/work/unw/data/%s.npz' % r
      if os.path.exists(dst): continue
      fs = sorted(glob.glob(ROOT + '/raw/' + r + '--*/rlog.zst'), key=lambda p: int(p.split('--')[-1].split('/')[0]))
      A = np.concatenate(pool.map(seg, fs))
      np.savez_compressed(dst, a=A.astype(np.float32), t0=A[0, 0] if len(A) else 0, t=A[:, 0])
      print(r, len(fs), len(A), flush=True)
  print('ALLDONE', flush=True)
