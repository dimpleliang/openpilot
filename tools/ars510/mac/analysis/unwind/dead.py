# 12/02: dead time at the start of an unwind. Event: wheel holding in a curve (|ang| > 12, still for 0.3 s), then the
# command moves toward centre by > 1.5 deg. T_dead = time until the wheel returns at > 5 deg/s. Is it explained by the
# EPS torque having to ramp down (d_tqe / slew), and does a larger error shorten it?
import numpy as np, sys, os
sys.path.insert(0, os.path.dirname(__file__))
from explore import load
from fit import sm
if __name__ == '__main__':
  E = []
  for a in load():
    t, v, ang, rate, want, out, lat, tq, tqe, bl, off = a.T
    o = out - off; sg = np.sign(ang); err_c = (np.abs(ang) - np.abs(o)) * (np.sign(o) == sg)  # command inside the wheel angle, deg
    dang = np.gradient(sm(ang, 5), 0.01); ret = -dang * sg  # return rate toward centre
    still = sm((np.abs(dang) < 2).astype(float), 31) > 0.99
    ok = (lat > 0) & np.isfinite(o) & (v > 4)
    n = len(t); i = 40
    while i < n - 250:
      if ok[i] and abs(ang[i]) > 12 and still[i - 15] and err_c[i] > 1.5 and err_c[i - 5] <= 1.5:
        j = i
        while j < i + 200 and ok[j] and ret[j] < 5 and err_c[j] > 0.5: j += 1
        if j < i + 200 and ok[j] and ret[j] >= 5 and np.max(np.abs(tq[i:j + 1])) < 150:
          k = max(i - 20, 0)  # error began a little earlier than the 1.5 deg crossing
          while k < i and err_c[k] < 0.3: k += 1
          E.append((v[i] * 3.6, abs(ang[i]), (j - k) * 0.01, abs(tqe[k]), abs(tqe[j]) if np.sign(tqe[j]) == np.sign(tqe[k]) else -abs(tqe[j]), np.mean(err_c[k:j + 1]), np.max(err_c[k:j + 1]),
                    np.mean(tq[k:j + 1] * sg[i]), np.max(ret[j:j + 30])))
          i = j + 50; continue
      i += 1
  E = np.array(E); V, ANG, TD, TQ0, TQ1, EM, EX, DRV, RR = E.T
  drop = TQ0 - TQ1; slew = drop / TD
  print('events', len(E))
  print('dead time p25/p50/p75/p90: %.2f %.2f %.2f %.2f s' % tuple(np.percentile(TD, [25, 50, 75, 90])))
  print('EPS torque at start p50 %.0f, when the wheel starts back p50 %.0f, drop p50 %.0f, drop/T_dead p25/p50/p75 %.0f %.0f %.0f per s' % (np.median(TQ0), np.median(TQ1), np.median(drop), *np.percentile(slew, [25, 50, 75])))
  print('corr(T_dead, torque drop) %.2f | corr(T_dead, mean err) %.2f | corr(slew, mean err) %.2f' % (np.corrcoef(TD, drop)[0, 1], np.corrcoef(TD, EM)[0, 1], np.corrcoef(slew, EM)[0, 1]))
  print('by speed:')
  for lo, hi in ((15, 30), (30, 45), (45, 60), (60, 90), (90, 140)):
    m = (V >= lo) & (V < hi)
    if m.sum() >= 8: print('  %3d-%3d km/h n %3d | T_dead %.2f s | angle %3.0f | drop %4.0f | slew %4.0f/s | mean err %.1f max err %.1f | return rate after %.0f deg/s' % (lo, hi, m.sum(), np.median(TD[m]), np.median(ANG[m]), np.median(drop[m]), np.median(slew[m]), np.median(EM[m]), np.median(EX[m]), np.median(RR[m])))
  print('by mean error during the dead time (does a bigger error ramp the torque faster?):')
  for lo, hi in ((0, 2), (2, 3.5), (3.5, 5), (5, 8), (8, 30)):
    m = (EM >= lo) & (EM < hi)
    if m.sum() >= 8: print('  err %4.1f-%4.1f n %3d | T_dead %.2f s | drop %4.0f | slew %4.0f/s | speed %.0f' % (lo, hi, m.sum(), np.median(TD[m]), np.median(drop[m]), np.median(slew[m]), np.median(V[m])))
  print('by driver torque along the curve direction (+ = holding the wheel into the curve):')
  for lo, hi in ((-150, -30), (-30, 30), (30, 80), (80, 150)):
    m = (DRV >= lo) & (DRV < hi)
    if m.sum() >= 8: print('  tq %+4d..%+4d n %3d | T_dead %.2f s | drop %4.0f | slew %4.0f/s' % (lo, hi, m.sum(), np.median(TD[m]), np.median(drop[m]), np.median(slew[m])))
  np.save(os.path.expanduser('~/ars510_rlogs/work/unw/dead.npy'), E)
