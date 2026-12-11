"""ARS510 ACC target: a new trackId for every new target, as the radar's 6-bit TARGET_ID comes back for reacquired targets."""
from opendbc.car.toyota.ars510_acc_target import RadarInterface


class FakeParser:
  """Stands in for CANParser: one radar cycle per call to set()."""
  def __init__(self):
    self.can_valid = True
    self.vl = {"ACC_TARGET_1": {}, "ACC_TARGET_2": {}, "ACC_TARGET_3": {"TIMESTAMP": 0}}

  def set(self, cycle, target_id, present=True):
    self.vl["ACC_TARGET_3"]["TIMESTAMP"] = cycle
    self.vl["ACC_TARGET_1"] = {"STATE": 5 if present else 1, "TARGET_ID": target_id, "REL_SPEED": -1.0}
    self.vl["ACC_TARGET_2"] = {"PRESENT": 1 if present else 0, "LONG_DIST": 30.0, "LAT_DIST": 0.2}

  def update(self, _):
    return {0x235, 0x237, 0x239}


def make():
  ri = RadarInterface.__new__(RadarInterface)
  ri.rcp = FakeParser()
  ri.trigger_msg, ri.lat_msg = 0x239, 0x237
  ri.updated_messages, ri.cycle, ri.lat_wrapped = set(), 0, False
  ri.target_id, ri.track = None, 0
  return ri


def step(ri, cycle, target_id, present=True):
  ri.rcp.set(cycle, target_id, present)
  ret = ri.update([])
  return [p.trackId for p in ret.points]


def test_same_target_keeps_track_id():
  ri = make()
  ids = [step(ri, c, 7)[0] for c in range(1, 6)]
  assert len(set(ids)) == 1


def test_target_change_gets_new_track_id():
  ri = make()
  a = step(ri, 1, 7)[0]
  b = step(ri, 2, 9)[0]
  assert a != b


def test_same_radar_id_after_gap_gets_new_track_id():
  ri = make()
  a = step(ri, 1, 7)[0]
  assert step(ri, 2, 0, present=False) == []  # idle cycle
  b = step(ri, 3, 7)[0]  # the radar hands out the same 6-bit ID again
  assert a != b


def test_same_radar_id_after_invalid_can_gets_new_track_id():
  ri = make()
  a = step(ri, 1, 7)[0]
  ri.rcp.can_valid = False
  ri.rcp.set(2, 7)
  assert ri.update([]).errors.canError
  ri.rcp.can_valid = True
  b = step(ri, 3, 7)[0]
  assert a != b
