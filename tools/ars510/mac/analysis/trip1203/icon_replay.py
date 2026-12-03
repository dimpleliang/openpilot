# 12/03: replay the real LeadIconDebounce over the overnight trip: lead icon turn-ons per minute before / after, and
# how late the icon is for leads that stay.
import sys, os, glob, zstandard, numpy as np, importlib.util
from multiprocessing import Pool
ROOT = os.path.expanduser('~/ars510_rlogs'); sys.path[:0] = [ROOT + '/op', ROOT + '/op/opendbc_repo']
def seg(p):
  from openpilot.cereal import log
  R = []; en = 0; v = 0.
  try:
    d = zstandard.ZstdDecompressor().decompressobj().decompress(open(p, 'rb').read())
    for m in log.Event.read_multiple_bytes(d, traversal_limit_in_words=2**61):
      w = m.which()
      if w == 'carState': en = int(m.carState.cruiseState.enabled); v = m.carState.vEgo
      elif w == 'carControl': R.append((float(m.carControl.hudControl.leadVisible), en, v))
  except Exception: pass
  return np.array(R).reshape(-1, 3)
if __name__ == '__main__':
  sp = importlib.util.spec_from_file_location('li', ROOT + '/review/openpilot/openpilot/selfdrive/controls/lib/ars510_lead_icon.py'); li = importlib.util.module_from_spec(sp); sp.loader.exec_module(li)
  with Pool(9) as pool:
    for r in sys.argv[1:]:
      fs = sorted(glob.glob(ROOT + '/raw/' + r + '--*/rlog.zst'), key=lambda p: int(p.split('--')[-1].split('/')[0]))
      A = np.concatenate(pool.map(seg, fs)); raw, en, v = A.T
      d = li.LeadIconDebounce(); d.enabled = True; new = np.array([d.update(x > 0) for x in raw], float)
      def ons(flag):
        mini = (flag > 0) | (v < 12.); return int(((np.diff(mini.astype(int)) > 0) & (en[1:] > 0)).sum())
      mins = en.sum() / 6000
      print(r, 'cruise min %.0f | icon turn-ons: before %d (%.1f/min) -> after %d (%.2f/min) | icon shown %.0f%% -> %.0f%% of cruise time | shown with no raw lead %.1f%% of cruise time'
            % (mins, ons(raw), ons(raw) / mins, ons(new), ons(new) / mins, 100 * raw[en > 0].mean(), 100 * new[en > 0].mean(), 100 * np.mean((new > 0) & (raw == 0) & (en > 0)) / max(en.mean(), 1e-9)), flush=True)
