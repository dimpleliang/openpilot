# 12/03: did pre-unload shorten the wait at the start of an unwind on the overnight trip (5feb82f)?
# Unwind start s is taken from the PLANNER angle (controlsState ... steeringAngleDesiredDeg, not changed by pre-unload):
# falls >= 0.8 deg in 0.1 s and >= 2.5 deg more in the next 0.3 s, wheel holding (> 10 deg, |rate| < 3 deg/s) just before.
# wait = time from s until the wheel returns at >= 5 deg/s. Split by whether pre-unload (sent command held constant
# 0.8-3.1 deg inside the planner angle) was running in the 0.5 s before s.
import numpy as np, os, sys
sys.path.insert(0, os.path.expanduser('~/ars510_rlogs/work/unw'))
from fit import sm
ROOT = os.path.expanduser('~/ars510_rlogs')
EV = []; ACT = []; hours = 0.
for r in sys.argv[1:]:
  A = np.load(ROOT + '/work/unw/data2/%s.npz' % r)['a']; t, v, ang, rate, want, out, lat, tq, tqe, bl, off, des, flt = A.T
  n = len(t); hours += (lat > 0).sum() / 360000
  d = np.abs(des) - np.abs(want); const = np.abs(np.diff(want, prepend=want[0])) < 1e-4
  on0 = (lat > 0) & np.isfinite(des) & (d > 0.8) & (d < 3.1) & const & (np.sign(des) == np.sign(want)) & (v > 4) & (v < 19.5)
  on = np.zeros(n, bool); idx = np.where(on0)[0]; i = 0
  while i < len(idx):
    j = i
    while j + 1 < len(idx) and idx[j + 1] - idx[j] <= 2: j += 1
    a, b = idx[i], idx[j]
    if b - a >= 5 and abs(abs(ang[a]) - abs(want[a]) - 2.0) < 0.6:   # >= 0.06 s and latched 2 deg inside the wheel angle
      on[a:b + 1] = True; e = min(b + 60, n - 1)
      ACT.append(((b - a + 1) * 0.01, v[a] * 3.6, abs(ang[a]), abs(des[a]) - abs(des[min(a + 60, n - 1)]), abs(ang[a]) - abs(ang[b]), (abs(tqe[a]) - abs(tqe[b])), np.max(np.abs(tq[a:b + 1])),
                  abs(ang[a]) - np.min(np.abs(ang[a:e])) ))
    i = j + 1
  sg = np.sign(ang); dang = np.gradient(sm(ang, 5), 0.01); ret = -dang * sg; ad = np.abs(des); ok = (lat > 0) & np.isfinite(des) & (v > 4)
  i = 200
  while i < n - 200:
    if ok[i] and abs(ang[i]) > 10 and np.sign(des[i]) == sg[i] and ad[i - 10] - ad[i] >= 0.8 and ad[i - 20] - ad[i - 10] < 0.8 and ad[i] - ad[i + 30] >= 2.5:
      s = i - 10
      if ok[s - 60:i + 150].all() and np.max(np.abs(tq[s - 60:i + 150])) < 100 and np.max(np.abs(dang[s - 60:s - 40])) < 3:
        mv = np.where(sm((ret[s - 50:i + 150] >= 5).astype(float), 5) > 0.99)[0]
        if len(mv):
          pre = on[s - 50:s + 1]; lead = pre.sum() * 0.01
          EV.append(((s - 50 + mv[0] - s) * 0.01, lead, v[i] * 3.6, abs(ang[s]), ad[s] - ad[min(s + 60, n - 1)], float(on[s - 50:s + 30].any())))
      i += 100; continue
    i += 1
E = np.array(EV); A = np.array(ACT)
print('steering-active hours %.1f | pre-unload activations %d (%.0f per hour) | length p50/p90 %.2f/%.2f s | speed p50 %.0f km/h' % (hours, len(A), len(A) / hours, *np.percentile(A[:, 0], [50, 90]), np.median(A[:, 1])))
good = A[:, 3] >= 1.5; bad = A[:, 3] < -1.5
print('  followed by a real planner unwind (>= 1.5 deg in 0.6 s) %.0f%% | planner went further into the curve %.0f%% | neither %.0f%%' % (100 * good.mean(), 100 * bad.mean(), 100 * (~good & ~bad).mean()))
long_ = A[:, 0] >= 0.25
print('  activations >= 0.25 s (n %d): EPS torque fell p50 %.0f | wheel moved inward during it p50/p90 %.1f/%.1f deg | driver torque p50 %.0f' % (long_.sum(), np.median(A[long_, 5]), *np.percentile(A[long_, 4], [50, 90]), np.median(A[long_, 6])))
m = long_ & ~good
if m.sum(): print('  of those, planner did NOT unwind (n %d): wheel pulled inward at most p50/p90/max %.1f/%.1f/%.1f deg within 0.6 s' % (m.sum(), *np.percentile(A[m, 7], [50, 90, 100])))
print('unwind-start events (planner-based) %d' % len(E))
for name, q in (('no pre-unload before', E[:, 1] == 0), ('pre-unload 0.05-0.2 s before', (E[:, 1] >= 0.05) & (E[:, 1] < 0.2)), ('pre-unload >= 0.2 s before', E[:, 1] >= 0.2)):
  if q.sum() >= 3: print('  %-30s n %3d | wait p25/p50/p75 %5.2f %5.2f %5.2f s | speed %.0f km/h | angle %.0f deg | unwind size %.1f deg' % (name, q.sum(), *np.percentile(E[q, 0], [25, 50, 75]), np.median(E[q, 2]), np.median(E[q, 3]), np.median(E[q, 4])))
lo = E[:, 2] < 70
for name, q in (('< 70 km/h, no pre-unload', lo & (E[:, 1] == 0)), ('< 70 km/h, with pre-unload', lo & (E[:, 1] > 0)), ('>= 70 km/h (never active)', ~lo)):
  if q.sum() >= 3: print('  %-30s n %3d | wait p25/p50/p75 %5.2f %5.2f %5.2f s' % (name, q.sum(), *np.percentile(E[q, 0], [25, 50, 75])))
