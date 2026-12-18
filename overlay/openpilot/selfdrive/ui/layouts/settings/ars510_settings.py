"""ars510: the settings switches of this branch's own features, kept out of the stock settings pages.

The stock Developer page (developer.py) only creates Ars510Toggles, lists its items and calls refresh(). To add a
switch, add a line to OPTIONS here; nothing else has to change (they are all stored in the one param ArsOptions, see
common/ars510_options.py). TOGGLES are the older switches that have a param key of their own.

Titles and descriptions may only use characters that are in both the bundled Traditional Chinese font and the
translation file (the UI loads no other glyphs); a missing character shows as "?".
"""
from openpilot.common.ars510_options import get_option, set_option
from openpilot.system.ui.widgets.list_view import toggle_item

# (param key, title, description). All off by default.
TOGGLES = [
  # early response to a far, slower lead: selfdrive/controls/lib/ars510_far_rules.py. plannerd reads the param once a
  # second, so the switch also works while driving.
  ("ArsFarLead", "遠方慢車提前減速",
   "遠方有慢車或停下的車輛時，提前放開油門並提前煞車。僅會加大減速，不會減輕煞車。須開啟 openpilot 縱向控制才有作用。"),
  # parking sentry, stage 1: system/sentryd.py. In P with the ignition on, and for 30 minutes after ignition off.
  ("ArsSentry", "停車監視",
   "熄火後 30 分鐘內，前方與車內鏡頭持續開啟，畫面有變化時存下影像。電壓過低或溫度過高會提前停下。"),
]


# (option name in ArsOptions, title, description). All off by default.
OPTIONS = [
  # cut-in prediction, display only: selfdrive/car/ars510_cutin.py. The observer reads the option every 2 s.
  ("cutin_mark", "切入預測標記",
   "預測左右車道的車輛即將切入時，在畫面上以加大的標記顯示。僅顯示，不會控制油門或煞車。車速 60 km/h 以上才會標記。"),
  # pictures of neighbouring-lane cars for a turn-signal detector, record only: system/ars510_lampcap.py
  # first, unvalidated turn-signal classifier; shows the arrow only: system/ars510_lampcap.py + ars510_turnnet.py
  ("turn_icon", "轉向訊號提示（測試）",
   "偵測到左右車道車輛的轉向訊號時，在畫面上顯示方向標記。測試版，辨識尚不準確，僅顯示，不會控制油門或煞車。"),
  ("lamp_capture", "左右車道影像記錄",
   "記錄左右車道車輛切入前後的原始畫面，供轉向訊號辨識使用。僅記錄，不會控制油門或煞車。車速 50 km/h 以上才會記錄，儲存空間有上限，超過時自動清除。"),
]


class Ars510Toggles:
  def __init__(self, params):
    self._params = params
    self._rows = []   # (list item, function that reads its stored state)
    for key, title, description in TOGGLES:
      self._add(title, description, lambda k=key: params.get_bool(k), lambda state, k=key: params.put_bool(k, state, block=True))
    for name, title, description in OPTIONS:
      self._add(title, description, lambda n=name: get_option(params, n), lambda state, n=name: set_option(params, n, state))

  def _add(self, title, description, read, write):
    item = toggle_item(lambda t=title: t, description=lambda d=description: d, initial_state=read(), callback=write)
    self._rows.append((item, read))

  @property
  def items(self) -> list:
    return [item for item, _ in self._rows]

  def refresh(self):
    """Mirror changes made elsewhere, as the Developer page does for its own switches."""
    for item, read in self._rows:
      item.action_item.set_state(read())
