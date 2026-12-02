# 12/02: run the real PreUnload class (review/openpilot .../ars510_pre_unload.py) over logged drives, open loop:
# inputs are the logged wheel angle / rate / driver torque / planner command and the logged model plan, so this shows
# when it would have acted and for how long, not how the wheel would have answered.
import glob, os, sys, importlib.util, numpy as np
from multiprocessing import Pool
ROOT = os.path.expanduser('~/ars510_rlogs')
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from fit import sm
sp = importlib.util.spec_from_file_location('pu', ROOT + '/review/openpilot/openpilot/selfdrive/controls/lib/ars510_pre_unload.py')
PU = importlib.util.module_from_spec(sp); sp.loader.exec_module(PU)
TG = np.arange(0.1, 1.25, 0.1)
VB = np.array([5, 8, 11, 14, 17, 21.]); DPK = np.array([2524, 2649, 2760, 2859, 3025, 3346.])  # deg per curvature from logs

def run(f):
  P = np.load(f)['a']; z = np.load(f.replace('.plan', '')); S = z['a'].astype(np.float64); S[:, 0] = z['t']
  t, v, ang, rate, want, out, lat, tq, tqe, bl, off = S.T
  n = len(t); idx = np.clip(np.searchsorted(P[:, 0], t, side='right') - 1, 0, len(P) - 1)
  fresh = (t - P[idx, 0]) < 0.3
  unw_p = np.array([PU.predicted_unwind_deg(TG, P[i, 5:], P[i, 1], float(np.interp(max(P[i, 1], 1.), VB, DPK))) for i in range(len(P))])
  pu = PU.PreUnload(); pu.enabled = True
  new = np.empty(n); acts = []; was = False; a0 = 0
  for i in range(n):
    if not np.isfinite(want[i]):
      new[i] = np.nan; continue
    if lat[i] <= 0 and pu.active: pu.reset()
    new[i] = pu.update(lat[i] > 0, v[i], ang[i], rate[i], tq[i], want[i], unw_p[idx[i]] if fresh[i] else 0.)
    if pu.active and not was: a0 = i
    if was and not pu.active:
      # what the planner's command did in the 0.6 s after the pre-unload started, and the wheel during it
      b = min(a0 + 60, n - 1)
      acts.append((t[a0], (i - a0) * 0.01, ['conditions', 'unwind arrived', 'turning in', 'prediction gone', 'timeout'].index(pu.end_reason), v[a0] * 3.6, abs(ang[a0]),
                   abs(want[a0]) - abs(want[b]), abs(ang[a0]) - abs(ang[i]), float(bl[a0])))
    was = pu.active
  # real unwind-start events (same definition as dead.py) and how much earlier the pre-unload started
  o = out - off; sg = np.sign(ang); err_c = (np.abs(ang) - np.abs(o)) * (np.sign(o) == sg)
  dang = np.gradient(sm(ang, 5), 0.01); ret = -dang * sg; still = sm((np.abs(dang) < 2).astype(float), 31) > 0.99
  ok = (lat > 0) & np.isfinite(o) & (v > 4); on = np.isfinite(new) & (np.abs(new - want) > 1e-6)
  ev = []; i = 40
  while i < n - 250:
    if ok[i] and abs(ang[i]) > 12 and still[i - 15] and err_c[i] > 1.5 and err_c[i - 5] <= 1.5:
      j = i
      while j < i + 200 and ok[j] and ret[j] < 5 and err_c[j] > 0.5: j += 1
      if j < i + 200 and ok[j] and ret[j] >= 5 and np.max(np.abs(tq[i:j + 1])) < 150:
        k = max(i - 20, 0)
        while k < i and err_c[k] < 0.3: k += 1
        g = np.where(on[max(k - 60, 0):k + 1])[0]; lead = (len(g) and (k - (max(k - 60, 0) + g[0])) * 0.01) or 0.
        ev.append(((j - k) * 0.01, lead, v[i] * 3.6, abs(o[k]) - abs(o[min(k + 60, n - 1)])))
        i = j + 50; continue
    i += 1
  dev = np.nanmax(np.abs(new - want)) if on.any() else 0.
  return np.array(acts).reshape(-1, 8), np.array(ev).reshape(-1, 4), n / 100 / 3600, (lat > 0).sum() / 100 / 3600, dev

if __name__ == '__main__':
  fs = sorted(glob.glob(ROOT + '/work/unw/data/*.plan.npz'))
  with Pool(9) as pool: R = pool.map(run, fs)
  A = np.concatenate([r[0] for r in R]); E = np.concatenate([r[1] for r in R]); H = sum(r[2] for r in R); HL = sum(r[3] for r in R)
  print('hours %.1f (steering active %.1f) | pre-unloads %d = %.1f per active hour | total time on %.0f s (%.2f%% of active time) | largest change to the command %.2f deg'
        % (H, HL, len(A), len(A) / HL, A[:, 1].sum(), 100 * A[:, 1].sum() / (HL * 3600), max(r[4] for r in R)))
  print('length p50/p90/max %.2f %.2f %.2f s | speed p10/p50/p90 %.0f %.0f %.0f km/h | wheel angle p50/p90 %.0f %.0f deg | with blinker %d%%'
        % (*np.percentile(A[:, 1], [50, 90, 100]), *np.percentile(A[:, 3], [10, 50, 90]), *np.percentile(A[:, 4], [50, 90]), 100 * np.mean(A[:, 7] > 0)))
  for c, name in enumerate(['conditions', 'unwind arrived', 'turning in', 'prediction gone', 'timeout']):
    m = A[:, 2] == c
    if m.sum(): print('  ended by %-16s n %4d (%2d%%) | length p50 %.2f s | planner command unwound in the next 0.6 s: p25/p50/p75 %5.1f %5.1f %5.1f deg | wheel moved inward meanwhile p50/p90 %.1f %.1f deg'
                      % (name, m.sum(), 100 * m.mean(), np.median(A[m, 1]), *np.percentile(A[m, 5], [25, 50, 75]), *np.percentile(A[m, 6], [50, 90])))
  right = A[:, 5] >= 1.5; print('pre-unloads followed by a real unwind (>= 1.5 deg in 0.6 s): %d%% | followed by the command going further into the curve (< -1.5 deg): %d%%' % (100 * right.mean(), 100 * np.mean(A[:, 5] < -1.5)))
  td, lead = E[:, 0], E[:, 1]; left = np.maximum(td - lead, 0)
  print('unwind-start events %d | wheel waited p50/p90 %.2f/%.2f s | pre-unload started before %d%% of them, lead p50 %.2f s | estimated wait left p50/p90 %.2f/%.2f s' % (len(E), np.median(td), np.percentile(td, 90), 100 * np.mean(lead > 0), np.median(lead[lead > 0]) if (lead > 0).any() else 0, np.median(left), np.percentile(left, 90)))
  for lo, hi in ((0, 4), (4, 8), (8, 99)):
    q = (E[:, 3] >= lo) & (E[:, 3] < hi)
    if q.sum() >= 3: print('   unwind %2d-%2d deg in 0.6 s: n %2d | waited %.2f s -> est. %.2f s (p90 %.2f) | covered %d%%' % (lo, hi, q.sum(), np.median(td[q]), np.median(left[q]), np.percentile(left[q], 90), 100 * np.mean(lead[q] > 0)))
  np.save(ROOT + '/work/unw/replay_acts.npy', A)
