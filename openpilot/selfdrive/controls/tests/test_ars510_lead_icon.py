# dimpleliang/ars510: lead flag debounce for the instrument cluster (lib/ars510_lead_icon.py)
from openpilot.selfdrive.controls.lib import ars510_lead_icon as li
from openpilot.selfdrive.controls.lib.ars510_lead_icon import LeadIconDebounce


def make():
  d = LeadIconDebounce()
  d.enabled = True
  return d


def test_on_after_one_second_off_after_three():
  d = make()
  out = [d.update(True) for _ in range(li.ON_FRAMES)]
  assert out[:-1] == [False] * (li.ON_FRAMES - 1) and out[-1] is True
  out = [d.update(False) for _ in range(li.OFF_FRAMES)]
  assert out[:-1] == [True] * (li.OFF_FRAMES - 1) and out[-1] is False


def test_flicker_is_hidden():
  # lead on, then 0.4 s gaps every 2 s: the icon stays on
  d = make()
  for _ in range(li.ON_FRAMES):
    d.update(True)
  for _ in range(20):
    assert all(d.update(False) for _ in range(40))
    assert all(d.update(True) for _ in range(200))
  # no lead, 0.5 s blips every 2 s: the icon stays off
  d = make()
  for _ in range(20):
    assert not any(d.update(True) for _ in range(50))
    assert not any(d.update(False) for _ in range(200))


def test_off_file(monkeypatch):
  monkeypatch.setattr(li.os.path, 'exists', lambda f: f == li.LEAD_ICON_OFF_FILE)
  d = LeadIconDebounce()
  assert [d.update(x) for x in (True, False, True)] == [True, False, True]
