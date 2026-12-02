# 12/02: natural experiment for 'pre-unload'. Two explanations of the ~0.4 s the wheel stays put at the start of an unwind:
#   A torque ramp: the EPS torque must fall through a band first; a small inward error beforehand starts that ramp early,
#     so the wheel answers the main unwind sooner the longer the small error existed.
#   B fixed delay on the angle command: the wheel answers the main unwind a fixed time after it starts, whatever came before.
# Event: wheel holding in a curve (|ang| > 10), then the command unwinds fast (>= 8 deg/s, and >= 2.5 deg more in 0.3 s).
# s = start of that fast unwind. pre = how long before s the command already sat > PRE deg inside the wheel angle.
# residual = time from s until the wheel returns at >= 5 deg/s (negative: it moved before s).
import numpy as np, sys, os
sys.path.insert(0, os.path.dirname(__file__))
from explore import load
from fit import sm
PRE = 1.0
if __name__ == '__main__':
  E = []; ST = []
  for a in load():
    t, v, ang, rate, want, out, lat, tq, tqe, bl, off = a.T
    o = out - off; sg = np.sign(ang); same = np.sign(o) == sg
    err_c = (np.abs(ang) - np.abs(o)) * same
    dang = np.gradient(sm(ang, 5), 0.01); ret = -dang * sg
    ok = (lat > 0) & np.isfinite(o) & (v > 4)
    ao = np.abs(o); n = len(t); i = 200
    while i < n - 200:
      if ok[i] and abs(ang[i]) > 10 and same[i] and ao[i - 10] - ao[i] >= 0.8 and ao[i - 20] - ao[i - 10] < 0.8 and ao[i] - ao[i + 30] >= 2.5:
        s = i - 10; on = s
        while on > s - 150 and err_c[on - 1] > PRE: on -= 1
        w = slice(on - 20, i + 150)
        if ok[w].all() and np.max(np.abs(tq[w])) < 100 and np.max(np.abs(dang[on - 20:on + 1])) < 3:
          mv = np.where(sm((ret[on:i + 150] >= 5).astype(float), 5) > 0.99)[0]
          if len(mv):
            tm = on + mv[0]; hs = np.sign(tqe[on]) if tqe[on] != 0 else 1.
            E.append(((s - on) * 0.01, (tm - s) * 0.01, (tqe[on] - tqe[s]) * hs, abs(tqe[on]), (tqe[on] - tqe[tm]) * hs, abs(ang[on]) - abs(ang[s]), v[i] * 3.6, np.mean(err_c[on:s + 1]), abs(ang[on])))
        i += 100; continue
      i += 1
    # stalled small errors: command sits 1-3 deg inside a still wheel for >= 0.25 s (no fast unwind): does the torque fall?
    inb = ok & (np.abs(ang) > 10) & (err_c > 1.0) & (err_c < 3.0) & (np.abs(tq) < 100)
    i = 50
    while i < n - 100:
      if inb[i] and not inb[i - 1] and np.max(np.abs(dang[i - 20:i + 1])) < 3:
        j = i
        while j < n - 1 and inb[j + 1]: j += 1
        if j - i >= 25:
          hs = np.sign(tqe[i]) if tqe[i] != 0 else 1.; k = i + 25
          ST.append(((tqe[i] - tqe[k]) * hs / 0.25, abs(ang[i]) - abs(ang[k]), np.mean(err_c[i:k]), (tqe[i] - tqe[i + 5]) * hs, (tqe[i] - tqe[i + 10]) * hs))
        i = j + 1; continue
      i += 1
  E = np.array(E); pre, res, pdrop, tq0, drop_mv, moved, V, em, A0 = E.T
  print('events', len(E), '| corr(pre, residual) %.2f | corr(torque already dropped before s, residual) %.2f' % (np.corrcoef(pre, res)[0, 1], np.corrcoef(pdrop, res)[0, 1]))
  print('by how long the small inward error existed before the fast unwind:')
  for lo, hi in ((0, 0.03), (0.03, 0.12), (0.12, 0.25), (0.25, 0.5), (0.5, 2)):
    m = (pre >= lo) & (pre < hi)
    if m.sum() >= 4: print('  pre %.2f-%.2f s n %3d | residual p25/p50/p75 %5.2f %5.2f %5.2f s | torque dropped before s %4.0f | wheel moved before s %4.1f deg | total drop at wheel start %4.0f | speed %.0f km/h, angle %.0f' % (lo, hi, m.sum(), *np.percentile(res[m], [25, 50, 75]), np.median(pdrop[m]), np.median(moved[m]), np.median(drop_mv[m]), np.median(V[m]), np.median(A0[m])))
  print('by torque already dropped before the fast unwind:')
  for lo, hi in ((-999, 80), (80, 200), (200, 400), (400, 9999)):
    m = (pdrop >= lo) & (pdrop < hi)
    if m.sum() >= 4: print('  pre-drop %5d..%5d n %3d | residual p25/p50/p75 %5.2f %5.2f %5.2f s | pre %.2f s' % (lo, hi, m.sum(), *np.percentile(res[m], [25, 50, 75]), np.median(pre[m])))
  S = np.array(ST)
  print('stalled small errors (1-3 deg inside a still wheel for >= 0.25 s): n %d | torque fall rate p25/p50/p75 %.0f %.0f %.0f per s | wheel moved in 0.25 s p50/p90 %.1f %.1f deg | mean err %.1f | torque fall after 0.05 s %.0f, after 0.10 s %.0f'
        % (len(S), *np.percentile(S[:, 0], [25, 50, 75]), *np.percentile(S[:, 1], [50, 90]), np.median(S[:, 2]), np.median(S[:, 3]), np.median(S[:, 4])))
