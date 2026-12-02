# 12/02: the model's own plan as a predictor of where the steering command goes next. Per modelV2 frame (20 Hz):
# t, v, logged desiredCurvature (action), lateralDelay, and planned yaw rate (orientationRate.z) at +0.1 ... +1.2 s.
import glob, os, sys, numpy as np, zstandard
from multiprocessing import Pool
ROOT = os.path.expanduser('~/ars510_rlogs'); sys.path[:0] = [ROOT + '/op', ROOT + '/op/opendbc_repo']
TG = np.arange(0.1, 1.25, 0.1)
def seg(p):
  from openpilot.cereal import log
  R = []; v = 0.; ld = 0.3
  try:
    d = zstandard.ZstdDecompressor().decompressobj().decompress(open(p, 'rb').read())
    for m in log.Event.read_multiple_bytes(d, traversal_limit_in_words=2**61):
      w = m.which()
      if w == 'carState': v = m.carState.vEgo
      elif w == 'lateralDelay': ld = m.lateralDelay.lateralDelay
      elif w == 'modelV2':
        mv = m.modelV2; T = np.array(mv.orientationRate.t); r = np.array(mv.orientationRate.z)
        if len(T) < 5: continue
        R.append([m.logMonoTime / 1e9, v, mv.action.desiredCurvature, ld, r[0]] + list(np.interp(TG, T, r)))
  except Exception as e:
    print('ERR', p, repr(e)[:80], flush=True)
  return np.array(R, dtype=np.float64).reshape(-1, 5 + len(TG))
if __name__ == '__main__':
  with Pool(9) as pool:
    for r in sys.argv[1:]:
      dst = ROOT + '/work/unw/data/%s.plan.npz' % r
      if os.path.exists(dst): continue
      fs = sorted(glob.glob(ROOT + '/raw/' + r + '--*/rlog.zst'), key=lambda p: int(p.split('--')[-1].split('/')[0]))
      A = np.concatenate(pool.map(seg, fs)); np.savez_compressed(dst, a=A)
      print(r, len(A), flush=True)
  print('ALLDONE', flush=True)
