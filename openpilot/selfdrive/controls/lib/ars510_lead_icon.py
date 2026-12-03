# dimpleliang/ars510: debounce for the lead flag sent to the instrument cluster (12/03).
#
# hudControl.leadVisible (longitudinalPlan.hasLead) becomes ACC_CONTROL MINI_CAR on Toyota, and the cluster pops up its
# driving-assist view each time that flag turns on. On an empty night motorway (12/02 23:03 drive) a car 100-120 m
# ahead, seen by vision only with a model probability hovering at the 0.5 threshold, switched the flag on 20 times a
# minute (0.6 a minute on earlier daytime drives), with gaps of 0.1-0.5 s.
# Only the displayed flag is filtered: on after the lead has been there for ON_FRAMES, off after it has been gone for
# OFF_FRAMES. Planner, radard and the longitudinal control still use the raw lead. Off with LEAD_ICON_OFF_FILE.
import os

LEAD_ICON_OFF_FILE = '/data/ars510_no_lead_icon_debounce'
ON_FRAMES = 100   # 1.0 s at 100 Hz
OFF_FRAMES = 300  # 3.0 s


class LeadIconDebounce:
  def __init__(self):
    self.enabled = not os.path.exists(LEAD_ICON_OFF_FILE)
    self.shown = False
    self.count = 0  # consecutive frames the raw flag has disagreed with what is shown

  def update(self, has_lead: bool) -> bool:
    if not self.enabled:
      return bool(has_lead)
    if bool(has_lead) == self.shown:
      self.count = 0
    else:
      self.count += 1
      if self.count >= (ON_FRAMES if has_lead else OFF_FRAMES):
        self.shown = bool(has_lead)
        self.count = 0
    return self.shown
