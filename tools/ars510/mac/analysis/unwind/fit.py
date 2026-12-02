# 12/02: identify the EPS in LTA angle mode from logs, to design a faster unwind.
# Seen in the traces: when the command starts to unwind, the wheel stays put for ~0.5 s while the EPS torque ramps
# down (about -1700 -> -400), then returns fast. So look at (1) the torque that holds an angle at a speed,
# (2) how fast the EPS changes its torque as a function of the angle error, (3) how the wheel moves vs torque surplus.
import numpy as np, sys, os
sys.path.insert(0, os.path.dirname(__file__))
from explore import load
def sm(x, n):  # centred moving average
  return np.convolve(x, np.ones(n) / n, 'same')
if __name__ == '__main__':
  H = []; C = []
  for a in load():
    t, v, ang, rate, want, out, lat, tq, tqe, bl, off = a.T
    o = out - off; err = o - ang
    dang = np.gradient(sm(ang, 5), 0.01); dtqe = np.gradient(sm(tqe, 11), 0.01); derr = np.gradient(sm(err, 5), 0.01); do = np.gradient(sm(o, 5), 0.01)
    act = (lat > 0) & np.isfinite(o) & (v > 4) & (sm((lat > 0).astype(float), 101) > 0.99)
    H.append(np.c_[v, ang, tqe, tq, dang, err, dtqe, derr, do][act])
  A = np.concatenate(H); v, ang, tqe, tq, dang, err, dtqe, derr, do = A.T
  print('samples', len(A))
  print('(1) holding torque: tqe = c * ang when the wheel is still (|rate|<1.5, |driver tq|<30, |ang|>5)')
  cs = {}
  for lo, hi in ((15, 25), (25, 35), (35, 50), (50, 70), (70, 100), (100, 140)):
    m = (v * 3.6 >= lo) & (v * 3.6 < hi) & (np.abs(dang) < 1.5) & (np.abs(tq) < 30) & (np.abs(ang) > 5) & (np.abs(derr) < 3)
    if m.sum() < 200: continue
    c = np.sum(tqe[m] * ang[m]) / np.sum(ang[m] ** 2); res = tqe[m] - c * ang[m]
    cs[(lo, hi)] = c
    print('   %3d-%3d km/h: c %5.1f per deg, residual p10/p50/p90 %5.0f %5.0f %5.0f, n %d, |ang| p50/p90 %.0f %.0f' % (lo, hi, c, *np.percentile(res, [10, 50, 90]), m.sum(), *np.percentile(np.abs(ang[m]), [50, 90])))
  print('(2) EPS torque rate vs error (|driver tq| < 50): d(tqe)/dt = ki*err + kp*d(err)/dt')
  for lo, hi in ((15, 35), (35, 60), (60, 140)):
    m = (v * 3.6 >= lo) & (v * 3.6 < hi) & (np.abs(tq) < 50) & (np.abs(err) > 1.0) & (np.abs(err) < 25)
    X = np.c_[err[m], derr[m]]; y = dtqe[m]; k, *_ = np.linalg.lstsq(X, y, rcond=None)
    r2 = 1 - np.sum((y - X @ k) ** 2) / np.sum((y - y.mean()) ** 2)
    print('   %3d-%3d km/h: ki %6.1f /s per deg, kp %6.1f per deg, R2 %.2f, n %d; |dtqe| p50/p95/p99 %.0f %.0f %.0f' % (lo, hi, k[0], k[1], r2, m.sum(), *np.percentile(np.abs(y), [50, 95, 99])))
    s = '      median d(tqe)/dt toward the command by |err|:'
    for a, b in ((1, 2), (2, 4), (4, 7), (7, 12), (12, 25)):
      q = m & (np.abs(err) >= a) & (np.abs(err) < b)
      s += '  %d-%d: %5.0f' % (a, b, np.median((dtqe * np.sign(err))[q])) if q.sum() > 50 else ''
    print(s)
