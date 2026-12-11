"""Toyota / Continental ARS510 front radar (RAV4 2022+, fwdRadar 8821F0R03100): the car Toyota's ACC follows.

Besides its raw object list (0x80, one record over 106 frames), the radar sends the one target its own ACC acts on
(ACC_TARGET_1 / ACC_TARGET_2 in toyota_tss2_ars510.dbc, the cycle clock in ACC_TARGET_3): a converged, in-path track chosen by the radar's tracker, with
distance, lateral position, closing speed and an ID that changes when the radar switches targets. Toyota's ACC acts on
this target alone. This interface publishes that target as openpilot's only radar point; radard matches it to the
camera's lead as for any radar, and every other car comes from the camera. The frames repeat at 50 Hz; a report goes out
once per 60 ms radar cycle, when the radar's cycle clock (ACC_TARGET_3) advances, with or without a target. Standalone
form of the radar_interface.py change in ars510-radar's upstream/opendbc_ars510.patch, plus one guard the patch leaves out:
LAT_DIST holds the low 12 bits of the radar's 13-bit lateral distance, so a target more than 20.95 m to the left (in turns
and at junctions) reads 40.96 m too far right; the frame's check byte tells when, and the 40.96 m is added back. docs/17
("The ACC target alone") has the evidence.
"""
from opendbc.can import CANParser
from opendbc.car.structs import RadarData
from opendbc.car.interfaces import RadarInterfaceBase

RADAR_DBC = "ars510_acc_target"
# ACC_TARGET_2's CHECK_BYTE is a CRC-8 over the frame's signals, linear in the payload bits: one column per bit (byte 1
# bit 7 first) and a constant 0xFE (docs/05). When LAT_DIST has wrapped, the remainder is the hidden 13th bit's column 0x14.
LAT_CHECK = bytes.fromhex("0f89ca6599c261be5fa1de6fb9d269ba5d0a058c46239fc1ee77b5d46a35944a259c4e279dc06030180c06038f272c2eefef9898771d3a74")
LAT_WRAP_M = 40.96
TRACK_ID_WRAP = 64  # trackIds count up inside 0..63, as the radar's own IDs did: radard's far-target log and the special trackIds (1 << 26 and up) rely on it


def lat_dist_wrapped(dat: bytes) -> bool:
  crc = 0xFE ^ dat[0]
  for i, column in enumerate(LAT_CHECK):
    crc ^= column if dat[1 + i // 8] >> (7 - i % 8) & 1 else 0
  return crc == 0x14


class RadarInterface(RadarInterfaceBase):
  def __init__(self, CP, *args, **kwargs):  # forks pass more (sunnypilot: CP_SP)
    super().__init__(CP, *args, **kwargs)
    self.rcp = CANParser(RADAR_DBC, [("ACC_TARGET_1", 50), ("ACC_TARGET_2", 50), ("ACC_TARGET_3", 50)], 1)
    # 12/01: trigger on ACC_TARGET_3 (0x239), the last frame of the radar's 0x235 -> 0x237 -> 0x239 burst and the one that
    # carries the cycle clock, as opendbc#3860 does since its 11/28 rebase. On 0x237 the clock was still the previous
    # cycle's whenever 0x239 landed in a later CAN batch (~10 % of cycles on recorded drives), which held that report back
    # to the next 50 Hz repeat (+20 ms). The lateral-distance unwrap still reads 0x237's payload.
    self.trigger_msg = 0x239
    self.lat_msg = 0x237
    self.updated_messages = set()
    self.cycle = 0
    self.lat_wrapped = False
    # 12/11: published trackId. The radar's TARGET_ID is only 6 bits and came back for a reacquired target 5 times in 58
    # recorded minutes (ds-sebastian/ars510-radar#257, commaai/opendbc#3860), but radard keys its tracks and the lead hold's
    # keep_id by trackId, so a reused ID could pair a new car with the previous car's track. A new trackId is issued for every
    # new target: the TARGET_ID changes, or the same one returns after a cycle without a target.
    self.target_id = None
    self.track = 0

  def update(self, can_strings):
    self.updated_messages.update(self.rcp.update(can_strings))
    for _, frames in can_strings:  # CANParser keeps signals, not the payload the check byte covers
      for address, dat, src in frames:
        if address == self.lat_msg and src == 1 and len(dat) == 8:
          self.lat_wrapped = lat_dist_wrapped(dat)
    if self.trigger_msg not in self.updated_messages:
      return None
    cycle = self.rcp.vl["ACC_TARGET_3"]["TIMESTAMP"]
    if cycle == self.cycle:  # the frames repeat at 50 Hz: one report per 60 ms radar cycle
      return None
    self.cycle = cycle
    self.updated_messages.clear()

    ret = RadarData()
    if not self.rcp.can_valid:
      ret.errors.canError = True
      self.target_id = None  # a target seen again after an invalid cycle is a new track
      return ret

    target, position = self.rcp.vl["ACC_TARGET_1"], self.rcp.vl["ACC_TARGET_2"]
    if target["STATE"] == 5 and position["PRESENT"]:  # 1 = idle, with every field zero
      pt = RadarData.RadarPoint()
      if int(target["TARGET_ID"]) != self.target_id:  # a new target, or the same ID after a cycle without one
        self.target_id = int(target["TARGET_ID"])
        self.track = (self.track + 1) % TRACK_ID_WRAP
      pt.trackId = self.track
      pt.dRel = position["LONG_DIST"]
      pt.yRel = position["LAT_DIST"] + LAT_WRAP_M * self.lat_wrapped
      pt.vRel = target["REL_SPEED"]
      ret.points = [pt]  # assigned as a list: forks with capnp-backed structs (sunnypilot) take list assignment only
    else:
      self.target_id = None  # idle: the next target gets a new trackId even if the radar hands out the same ID
    return ret
