"""Dash icons (dimpleliang/ars510, from ds-sebastian research doc 07): LKAS_HUD carries the green LTA icon while steering,
the lane-line highlight (off while the follow-up dots show) and the follow-up dots (bit 38)."""
from opendbc.can import CANPacker
from opendbc.car.toyota import toyotacan


def _frame(enabled, follow_up=False, dash_icons=True, left_line=True):
  packer = CANPacker("toyota_nodsu_pt_generated")
  msg = toyotacan.create_ui_command(packer, False, False, left_line, True, False, False, enabled, {},
                                    follow_up=follow_up, dash_icons=dash_icons)
  return bytes(msg[1])


def test_frames_match_the_stock_camera():
  # Frames from the research doc (the follow-up frame has a weak lane line, so one line is not shown): steering with both lines 95 04 0c 00 00 2c 38 02, follow-up a4 04 0c 00 40 2c 38 02
  assert _frame(True).hex() == '95040c00002c3802', _frame(True).hex()
  assert _frame(True, follow_up=True, left_line=False).hex() == 'a4040c00402c3802', _frame(True, follow_up=True, left_line=False).hex()


def test_switch_off_keeps_the_old_frame():
  # dash_icons=False: LKAS_STATUS stays 1 (white icon), highlight on while steering, no dots
  assert _frame(True, dash_icons=False)[4] == 0x00
  assert _frame(True, dash_icons=False) != _frame(True, dash_icons=True)


def test_not_steering_is_white():
  # LKAS_STATUS (bits 7..6 of byte 0) is 1 while not steering, 2 while steering
  assert _frame(False)[0] >> 6 == 1
  assert _frame(True)[0] >> 6 == 2
