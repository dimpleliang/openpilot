# 12/03: why does the lead flag flicker on the 12/02 23:03 highway drive? Look at radarState.leadOne around short gaps.
import sys, os, glob, zstandard, numpy as np
from multiprocessing import Pool
ROOT = os.path.expanduser('~/ars510_rlogs'); sys.path[:0] = [ROOT + '/op', ROOT + '/op/opendbc_repo']
def seg(p):
  from openpilot.cereal import log
  R = []; v = 0.; npts = -1; err = 0; T = []
  try:
    d = zstandard.ZstdDecompressor().decompressobj().decompress(open(p, 'rb').read())
    for m in log.Event.read_multiple_bytes(d, traversal_limit_in_words=2**61):
      w = m.which(); t = m.logMonoTime / 1e9
      if w == 'carState': v = m.carState.vEgo
      elif w == 'liveTracks':
        lt = m.liveTracks; npts = len(lt.points); T.append(t)
        try: err = int(lt.errors.canError) + 2 * int(lt.errors.radarFault) + 4 * int(lt.errors.wrongConfig) + 8 * int(lt.errors.radarUnavailableTemporary)
        except Exception: err = len(lt.errors) if hasattr(lt.errors, '__len__') else -1
      elif w == 'radarState':
        l = m.radarState.leadOne
        R.append((t, float(l.dRel > 0), l.dRel, l.vLead, float(l.radar), l.modelProb, v, npts, err, l.radarTrackId, float(m.valid)))
  except Exception as e: print('ERR', repr(e)[:150], flush=True)
  return np.array(R).reshape(-1, 11), np.array(T)
if __name__ == '__main__':
  r = sys.argv[1]
  fs = sorted(glob.glob(ROOT + '/raw/' + r + '--*/rlog.zst'), key=lambda p: int(p.split('--')[-1].split('/')[0]))
  with Pool(9) as pool: res = pool.map(seg, fs)
  A = np.concatenate([x[0] for x in res]); T = np.concatenate([x[1] for x in res])
  t, st, d, vl, rad, mp, v, npts, err, tid, valid = A.T
  dt = np.diff(T); print(r, 'radarState msgs', len(A), '| liveTracks rate median %.1f Hz, gaps > 0.2 s: %d | errors seen %s | radarState valid %.1f%%' % (1 / np.median(dt), (dt > 0.2).sum(), np.unique(err), 100 * valid.mean()))
  hw = v > 22
  print('highway: lead status on %.0f%% | of on-time radar-backed %.0f%% | points per liveTracks p10/p50/p90 %s' % (100 * st[hw].mean(), 100 * rad[hw & (st > 0)].mean(), np.percentile(npts[hw], [10, 50, 90])))
  off = np.where((np.diff(st) < 0) & hw[1:])[0] + 1
  print('lead lost events on highway:', len(off))
  rows = []
  for i in off:
    j = i
    while j < len(st) - 1 and st[j] == 0: j += 1
    rows.append(((j - i) * 0.05, d[i - 1], vl[i - 1] - v[i - 1], rad[i - 1], mp[i - 1], d[j], rad[j], npts[i], tid[i - 1], tid[j]))
  Rw = np.array(rows)
  print('gap length p25/p50/p75 %.2f %.2f %.2f s | distance before loss p10/p50/p90 %.0f %.0f %.0f m | radar-backed before %.0f%% | same track id after %.0f%% | model prob before p50 %.2f'
        % (*np.percentile(Rw[:, 0], [25, 50, 75]), *np.percentile(Rw[:, 1], [10, 50, 90]), 100 * Rw[:, 3].mean(), 100 * np.mean(Rw[:, 8] == Rw[:, 9]), np.median(Rw[:, 4])))
  for x in rows[:14]: print('   gap %.2fs | before: %5.1f m rel v %+5.1f radar %d prob %.2f id %d | after: %5.1f m radar %d id %d | points %d' % (x[0], x[1], x[2], x[3], x[4], x[8], x[5], x[6], x[9], x[7]))
  # 12/03: leads at 90-125 m on the highway: how often radar-backed, model prob distribution
  far = hw & (st > 0) & (d > 90) & (d < 125)
  print('far leads (90-125 m) on highway: %.1f min | radar-backed %.0f%% | model prob p25/p50/p75 %.2f %.2f %.2f | vision-only with prob 0.45-0.60: %.0f%% of far time'
        % (far.sum() * 0.05 / 60, 100 * rad[far].mean(), *np.percentile(mp[far], [25, 50, 75]), 100 * np.mean((rad[far] == 0) & (mp[far] > 0.45) & (mp[far] < 0.6))))
  print('highway min %.1f, lead lost per highway min %.1f' % (hw.sum() * 0.05 / 60, len(off) / (hw.sum() * 0.05 / 60)))
