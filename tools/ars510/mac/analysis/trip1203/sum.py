# 12/03: overview of the overnight trip (routes 147-14a): time, distance, engagement, alerts / events, overrides,
# hard braking, steering faults, lead flag flicker. One pass per segment.
import sys, os, glob, zstandard, numpy as np, time, json
from multiprocessing import Pool
from collections import Counter
ROOT = os.path.expanduser('~/ars510_rlogs'); sys.path[:0] = [ROOT + '/op', ROOT + '/op/opendbc_repo']
def seg(p):
  from openpilot.cereal import log
  o = dict(seg=p.split('/')[-2], n=0, dist=0., en=0, lat=0, ev=Counter(), alerts=Counter(), wall=None, commit=None, vmax=0., brk=0, gas=0, steerov=0, fault=0,
           hard=[], amin=0., leadon=0, hw=0, hwlead=0, stops=0, cmdmin=0., dis=[], bsm=0, errs=Counter())
  prev = dict(en=False, brk=False, gas=False, sp=False, lead=False, ev=set(), alert='', flt=False, still=False, bs=False)
  v = 0.; en = False; lat = False; lead = False; last_t = None; cmd = 0.; hard_t = -99
  try:
    d = zstandard.ZstdDecompressor().decompressobj().decompress(open(p, 'rb').read())
    for m in log.Event.read_multiple_bytes(d, traversal_limit_in_words=2**61):
      w = m.which(); t = m.logMonoTime / 1e9
      if w == 'initData': o['commit'] = m.initData.gitCommit[:7]
      elif w == 'clocks' and o['wall'] is None and m.clocks.wallTimeNanos > 1.7e18: o['wall'] = m.clocks.wallTimeNanos / 1e9
      elif w == 'gpsLocationExternal' and o['wall'] is None and m.gpsLocationExternal.unixTimestampMillis > 1.7e12: o['wall'] = m.gpsLocationExternal.unixTimestampMillis / 1e3
      elif w == 'carState':
        c = m.carState; v = c.vEgo; en = bool(c.cruiseState.enabled); o['n'] += 1; o['dist'] += v * 0.01; o['vmax'] = max(o['vmax'], v)
        o['en'] += en; o['lat'] += lat
        if en and c.brakePressed and not prev['brk']: o['brk'] += 1
        if en and c.gasPressed and not prev['gas']: o['gas'] += 1
        if lat and c.steeringPressed and not prev['sp']: o['steerov'] += 1
        flt = bool(c.steerFaultTemporary or c.steerFaultPermanent)
        if flt and not prev['flt'] and v > 1: o['fault'] += 1
        if en and c.aEgo < -3.0 and t - hard_t > 5: o['hard'].append((round(t, 1), round(v * 3.6), round(c.aEgo, 2), bool(c.brakePressed), round(cmd, 2))); hard_t = t
        if en: o['amin'] = min(o['amin'], c.aEgo)
        still = v < 0.1
        if still and not prev['still'] and en: o['stops'] += 1
        bs = bool(c.leftBlindspot or c.rightBlindspot)
        if bs and not prev['bs']: o['bsm'] += 1
        if prev['en'] and not en: o['dis'].append((round(t, 1), round(v * 3.6), bool(c.brakePressed)))
        prev.update(en=en, brk=bool(c.brakePressed), gas=bool(c.gasPressed), sp=bool(c.steeringPressed), flt=flt, still=still, bs=bs)
        if v > 22 and en:
          o['hw'] += 1; o['hwlead'] += lead
      elif w == 'carControl':
        cc = m.carControl; lat = bool(cc.latActive); cmd = cc.actuators.accel; ld = bool(cc.hudControl.leadVisible) or v < 12
        if en: o['cmdmin'] = min(o['cmdmin'], cmd)
        if ld and not prev['lead'] and en: o['leadon'] += 1
        prev['lead'] = ld; lead = ld
      elif w == 'onroadEvents':
        names = set(str(e.name) for e in m.onroadEvents)
        for nm in names - prev['ev']: o['ev'][nm] += 1
        prev['ev'] = names
      elif w == 'selfdriveState':
        a = m.selfdriveState.alertText1
        if a and a != prev['alert']: o['alerts'][a + ' | ' + m.selfdriveState.alertText2] += 1
        prev['alert'] = a
      elif w == 'errorLogMessage': o['errs'][m.errorLogMessage[:150]] += 1
  except Exception as e:
    o['errs']['READ ' + repr(e)[:80]] += 1
  for k in ('ev', 'alerts', 'errs'): o[k] = dict(o[k])
  return o
if __name__ == '__main__':
  allr = {}
  with Pool(9) as pool:
    for r in sys.argv[1:]:
      fs = sorted(glob.glob(ROOT + '/raw/' + r + '--*/rlog.zst'), key=lambda p: int(p.split('--')[-1].split('/')[0]))
      allr[r] = pool.map(seg, fs)
      S = allr[r]; n = sum(s['n'] for s in S); en = sum(s['en'] for s in S)
      w0 = next((s['wall'] for s in S if s['wall']), 0)
      ev = Counter(); al = Counter(); er = Counter()
      for s in S: ev.update(s['ev']); al.update(s['alerts']); er.update(s['errs'])
      hwn = sum(s['hw'] for s in S)
      print('== %s %s start %s | %d segs, %.0f min, %.0f km, max %.0f km/h | cruise on %.0f min (%.0f%%), steering on %.0f min | driver: brake while on %d, gas %d, steering override %d | steer faults %d | stops %d | hardest actual decel %.2f, commanded %.2f | lead icon on %d (%.1f/min; highway lead present %.0f%%) | BSM events %d'
            % (r, S[0]['commit'], time.strftime('%m/%d %H:%M', time.localtime(w0)), len(S), n / 6000, sum(s['dist'] for s in S) / 1000, max(s['vmax'] for s in S) * 3.6, en / 6000, 100 * en / max(n, 1), sum(s['lat'] for s in S) / 6000,
               sum(s['brk'] for s in S), sum(s['gas'] for s in S), sum(s['steerov'] for s in S), sum(s['fault'] for s in S), sum(s['stops'] for s in S), min(s['amin'] for s in S), min(s['cmdmin'] for s in S),
               sum(s['leadon'] for s in S), sum(s['leadon'] for s in S) / max(en / 6000, 0.01), 100 * sum(s['hwlead'] for s in S) / max(hwn, 1), sum(s['bsm'] for s in S)), flush=True)
      print('   events:', ', '.join('%s %d' % kv for kv in ev.most_common(40)))
      print('   alerts:', '; '.join('%s x%d' % kv for kv in al.most_common(25)))
      if er: print('   error log:', '; '.join('%s x%d' % kv for kv in er.most_common(8)))
      hard = [(s['seg'].split('--')[-1],) + tuple(h) for s in S for h in s['hard']]
      print('   decel < -3 while cruise on (seg, t, km/h, aEgo, driver brake, commanded):', hard[:25], flush=True)
  json.dump(allr, open(ROOT + '/work/trip1203/sum.json', 'w'))
  print('ALLDONE')
