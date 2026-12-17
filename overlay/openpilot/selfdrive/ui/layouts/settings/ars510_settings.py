"""ars510: the settings switches of this branch's own features, kept out of the stock settings pages.

The stock Developer page (developer.py) only calls build_toggles() and lists what it returns. To add a switch, add a line
to TOGGLES here and its key to common/params_keys.h; nothing else in the UI has to change.

Titles and descriptions may only use characters that are in both the bundled Traditional Chinese font and the
translation file (the UI loads no other glyphs); a missing character shows as "?".
"""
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


def build_toggles(params) -> list:
  """One (param key, list item) pair per switch, in the shape the Developer page uses to refresh its toggles."""
  out = []
  for key, title, description in TOGGLES:
    item = toggle_item(lambda t=title: t, description=lambda d=description: d, initial_state=params.get_bool(key),
                       callback=lambda state, k=key: params.put_bool(k, state, block=True))
    out.append((key, item))
  return out
