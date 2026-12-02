# 12/02: how does the EPS follow the LTA angle command? rate of the wheel vs (command d seconds ago - wheel angle),
# split by unwinding / winding, speed, and driver torque. Columns of data/*.npz: see extract.py.
import glob, os, numpy as np
ROOT = os.path.expanduser('~/ars510_rlogs')
def load():
  L = []
  for f in sorted(glob.glob(ROOT + '/work/unw/data/*.npz')):
    if f.endswith(chr(46) + chr(112) + chr(108) + chr(97) + chr(110) + chr(46) + chr(110) + chr(112) + chr(122)): continue  # 12/02: skip the model-plan files
    z = np.load(f); a = z['a'].astype(np.float64); a[:, 0] = z['t']; L.append(a)
  return L
if __name__ == '__main__':
  L = load(); print('routes', len(L), 'hours %.1f' % (sum(len(a) for a in L) / 100 / 3600))
  for d in (0.04, 0.08, 0.12, 0.16, 0.20):
    X = []; Y = []
    for a in L:
      t, v, ang, rate, want, out, lat, tq = a[:, :8].T
      k = int(round(d * 100)); o = np.roll(out, k)
      m = (lat > 0) & (np.abs(tq) < 100) & (v > 4) & np.isfinite(o) & (np.roll(lat, k + 50) > 0); m[:k + 50] = False
      X.append((o - ang)[m]); Y.append(rate[m])
    X = np.concatenate(X); Y = np.concatenate(Y); big = np.abs(X) > 1
    kk = np.sum(X[big] * Y[big]) / np.sum(X[big] ** 2); r2 = 1 - np.sum((Y[big] - kk * X[big]) ** 2) / np.sum((Y[big] - Y[big].mean()) ** 2)
    print('delay %.2f: rate = %.2f * err  (tau %.2fs)  R2 %.3f  n %d' % (d, kk, 1 / kk, r2, big.sum()))
  d = 0.08; k = 8
  rows = []
  for a in L:
    t, v, ang, rate, want, out, lat, tq, tqe = a[:, :9].T
    o = np.roll(out, k); m = (lat > 0) & (v > 4) & np.isfinite(o) & (np.roll(lat, k + 50) > 0); m[:k + 50] = False
    err = o - ang; sg = np.sign(err)
    unw = np.abs(o) < np.abs(ang)  # command closer to centre than the wheel: unwinding
    rows.append(np.c_[np.abs(err), rate * sg, unw, v * 3.6, tq * sg, np.abs(tqe), np.abs(ang)][m])
  R = np.concatenate(rows)
  eb = [(1, 2), (2, 4), (4, 7), (7, 12), (12, 20), (20, 40)]
  print('median wheel rate toward the command (deg/s) by |err| bin; n in brackets')
  def tab(name, sel):
    s = '  %-34s' % name
    for lo, hi in eb:
      q = sel & (R[:, 0] >= lo) & (R[:, 0] < hi)
      s += ' %5.1f(%5d)' % (np.median(R[q, 1]), q.sum()) if q.sum() >= 30 else '     -      '
    print(s)
  print('  %-34s' % 'err bin' + ''.join('  %5s-%-4s ' % b for b in eb))
  lowtq = np.abs(R[:, 4]) < 50
  tab('all, |driver tq|<50', lowtq)
  tab('unwinding, |tq|<50', lowtq & (R[:, 2] > 0)); tab('winding in, |tq|<50', lowtq & (R[:, 2] == 0))
  for lo, hi in ((15, 30), (30, 50), (50, 80), (80, 200)):
    sp = (R[:, 3] >= lo) & (R[:, 3] < hi)
    tab('unwinding %d-%d km/h, |tq|<50' % (lo, hi), lowtq & sp & (R[:, 2] > 0)); tab('winding in %d-%d km/h, |tq|<50' % (lo, hi), lowtq & sp & (R[:, 2] == 0))
  # driver torque: signed along the direction the command wants to go (+ = driver helps, - = driver resists)
  for lo, hi in ((-150, -100), (-100, -50), (-50, -20), (-20, 20), (20, 50), (50, 100), (100, 150)):
    tab('driver tq %+d..%+d (- = resisting)' % (lo, hi), (R[:, 4] >= lo) & (R[:, 4] < hi))
  print('EPS torque used (median |tqe|) by |err| bin, all:')
  s = '  ' + ' ' * 34
  for lo, hi in eb:
    q = (R[:, 0] >= lo) & (R[:, 0] < hi); s += ' %5.0f       ' % np.median(R[q, 5]) if q.sum() > 30 else '     -      '
  print(s)
