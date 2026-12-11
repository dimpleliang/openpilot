"""ars510_acc_summaries: the ACC target gets a new trackId for every new target (the radar's 6-bit TARGET_ID is reused)."""
from opendbc.car.toyota import ars510_acc_summaries as mod
from opendbc.car.toyota.ars510_acc_summaries import RadarInterface, ACC_ID_WRAP, SUMMARY_ID


def make():
  ri = RadarInterface.__new__(RadarInterface)
  ri.frame = 0
  ri.acc = ri.pos = ri.last_t = ri.clock = None
  ri.fault = 0
  ri.ident, ri.summaries, ri.hist, ri.kf = {}, {}, {}, {}
  ri.last_239, ri.snap = None, (None, None)
  ri.target_id, ri.track = None, 0
  return ri


def frames(cycle, target_id, present=True):
  """One radar burst: 0x235 (status nibble 5 = present, TARGET_ID in the low 6 bits), 0x237 (bit 10 = present), 0x239 (clock)."""
  d235 = bytearray(8)
  d235[1] = 0x05 if present else 0x01
  d235[7] = target_id & 0x3F
  d237 = bytearray(8)
  d237[6] = 0x04 if present else 0x00
  d239 = bytearray(8)
  d239[3:7] = (cycle << 3).to_bytes(4, "big")  # TIMESTAMP: 32 bits from bit 3
  return [(0x235, bytes(d235), 1), (0x237, bytes(d237), 1), (0x239, bytes(d239), 1)]


def step(ri, cycle, target_id, present=True):
  ret = ri.update([(int(cycle * 6e7), frames(cycle, target_id, present))])
  return [p.trackId for p in ret.points]


def setup_module():
  mod.wrapped = lambda address, dat: False  # the lateral-wrap check byte is not under test


def test_same_target_keeps_track_id():
  ri = make()
  ids = [step(ri, c, 7)[0] for c in range(1, 6)]
  assert len(set(ids)) == 1


def test_target_change_gets_new_track_id():
  ri = make()
  assert step(ri, 1, 7)[0] != step(ri, 2, 9)[0]


def test_same_radar_id_after_idle_gets_new_track_id():
  ri = make()
  a = step(ri, 1, 7)[0]
  assert step(ri, 2, 0, present=False) == []
  assert step(ri, 3, 7)[0] != a  # the radar hands out the same 6-bit ID again


def test_track_ids_stay_below_summary_ids():
  ri = make()
  ids = {step(ri, c, 7 if c % 2 else 9)[0] for c in range(1, 200)}  # alternating targets: a new trackId every cycle
  assert max(ids) < SUMMARY_ID and len(ids) == ACC_ID_WRAP
