# 12/02: can the model's plan tell ~0.4 s ahead that the steering command is about to unwind?
import glob, os, numpy as np
ROOT = os.path.expanduser('~/ars510_rlogs'); TG = np.arange(0.1, 1.25, 0.1)
def loadp():
  L = []
  for f in sorted(glob.glob(ROOT + '/work/unw/data/*.plan.npz')):
    P = np.load(f)['a']; z = np.load(f.replace('.plan', '')); S = z['a'].astype(np.float64); S[:, 0] = z['t']
    L.append((P, S))
  return L
if __name__ == '__main__':
  D = loadp(); X = []
  for P, S in D:
    t = P[:, 0]; v = np.maximum(P[:, 1], 1.); dc = P[:, 2]; K = P[:, 5:] / v[:, None]; k0 = P[:, 4] / v
    lat = np.interp(t, S[:, 0], S[:, 6]) > 0.5; tq = np.abs(np.interp(t, S[:, 0], S[:, 7]))
    fut = {h: np.interp(t + h, t, dc) for h in (0.2, 0.4, 0.6)}
    X.append(np.c_[t, v, dc, lat, tq, fut[0.2], fut[0.4], fut[0.6], k0, K])
  A = np.concatenate(X); t, v, dc, lat, tq, f2, f4, f6, k0 = A[:, :9].T; K = A[:, 9:]
  m = (lat > 0) & (tq < 100) & (v > 4) & (np.abs(dc) > 2e-3)
  print('frames', m.sum(), '| which plan time matches the command now? corr / slope of plan curvature vs desiredCurvature:')
  print('   ' + '  '.join('%.1fs: %.3f/%.2f' % (TG[i], np.corrcoef(K[m, i], dc[m])[0, 1], np.sum(K[m, i] * dc[m]) / np.sum(dc[m] ** 2)) for i in range(0, 10)))
  sgn = np.sign(np.sum(K[m, 3] * dc[m]))
  for h, fut in ((0.2, f2), (0.4, f4), (0.6, f6)):
    best = None
    for i0 in range(0, 6):
      i1 = i0 + int(round(h / 0.1))
      pred = sgn * (K[:, i1] - K[:, i0]); act = fut - dc
      c = np.corrcoef(pred[m], act[m])[0, 1]; s = np.sum(pred[m] * act[m]) / np.sum(pred[m] ** 2)
      if best is None or c > best[0]: best = (c, s, TG[i0])
    print('predict the command change over the next %.1f s from the plan: best base time %.1fs, corr %.3f, slope %.2f' % (h, best[2], best[0], best[1]))
