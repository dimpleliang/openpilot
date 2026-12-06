# dimpleliang/ars510: opt-in LKA torque steering for the Japan-built RAV4 2023 (interface.LKA_TORQUE_FILE)
from opendbc.car import DT_CTRL, structs
from opendbc.can.parser import CANParser
from opendbc.car.toyota import interface
from opendbc.car.toyota.interface import CarInterface
from opendbc.car.toyota.values import CAR, ToyotaFlags, ToyotaSafetyFlags, CarControllerParams

SteerControlType = structs.CarParams.SteerControlType
JP_EPS = b'8965B42371' + bytes(6)
US_EPS = b'8965B0R011' + bytes(6)


def params(candidate, eps):
  fw = [structs.CarParams.CarFw(ecu=structs.CarParams.Ecu.eps, fwVersion=eps, address=0x7a1)] if eps else []
  return CarInterface.get_params(candidate, {i: {} for i in range(8)}, fw, True, False, False)


def with_file(monkeypatch, present):
  real = interface.os.path.exists
  monkeypatch.setattr(interface.os.path, 'exists', lambda f: present if f == interface.LKA_TORQUE_FILE else real(f))


def test_default_is_lta(monkeypatch):
  with_file(monkeypatch, False)
  cp = params(CAR.TOYOTA_RAV4_TSS2_2023, JP_EPS)
  assert cp.steerControlType == SteerControlType.angle
  assert cp.safetyConfigs[0].safetyParam & ToyotaSafetyFlags.LTA.value


def test_file_switches_japan_built_car_to_torque(monkeypatch):
  with_file(monkeypatch, True)
  cp = params(CAR.TOYOTA_RAV4_TSS2_2023, JP_EPS)
  ref = params(CAR.TOYOTA_RAV4_TSS2_2022, JP_EPS)
  assert cp.steerControlType == SteerControlType.torque
  assert not cp.safetyConfigs[0].safetyParam & ToyotaSafetyFlags.LTA.value
  assert not cp.flags & ToyotaFlags.ANGLE_CONTROL
  assert cp.flags & ToyotaFlags.RADAR_ACC
  assert cp.carFingerprint == CAR.TOYOTA_RAV4_TSS2_2023
  # the RAV4 2022 torque tune and limits
  assert cp.lateralTuning.which() == 'torque'
  assert cp.lateralTuning.torque.latAccelFactor == ref.lateralTuning.torque.latAccelFactor > 1.0
  assert cp.lateralTuning.torque.friction == ref.lateralTuning.torque.friction
  assert (cp.steerActuatorDelay, cp.steerLimitTimer) == (ref.steerActuatorDelay, ref.steerLimitTimer)
  assert cp.safetyConfigs[0].safetyParam == ref.safetyConfigs[0].safetyParam
  assert CarControllerParams(cp).STEER_DELTA_UP == CarControllerParams(ref).STEER_DELTA_UP
  assert cp.maxLateralAccel == ref.maxLateralAccel < 2.5


def test_car_controller_sends_lka_torque_and_no_lta_request(monkeypatch):
  # the car controller in torque mode: STEERING_LKA carries the torque, STEERING_LTA never requests or carries an angle
  with_file(monkeypatch, True)
  fp = {i: {} for i in range(8)}
  fw = [structs.CarParams.CarFw(ecu=structs.CarParams.Ecu.eps, fwVersion=JP_EPS, address=0x7a1)]
  cp = CarInterface.get_params(CAR.TOYOTA_RAV4_TSS2_2023, fp, fw, True, False, False)
  ci = CarInterface(cp, CarInterface.get_params_sp(cp, CAR.TOYOTA_RAV4_TSS2_2023, fp, fw, True, False, False))
  CC = structs.CarControl()
  CC.enabled = True
  CC.latActive = True
  CC.actuators.torque = 0.5
  CC = CC.as_reader()
  rx = CANParser('toyota_nodsu_pt_generated', [('STEERING_LKA', 0), ('STEERING_LTA', 0)], 0)
  lka, lta = [], []
  now = 0
  for _ in range(300):
    ci.update([])
    _, sends = ci.apply(CC, structs.CarControlSP(), now)
    now += int(DT_CTRL * 1e9)
    rx.update([(now, [(m[0], m[1], m[2]) for m in sends])])
    lka.append((rx.vl['STEERING_LKA']['STEER_REQUEST'], rx.vl['STEERING_LKA']['STEER_TORQUE_CMD']))
    lta.append((rx.vl['STEERING_LTA']['STEER_REQUEST'], rx.vl['STEERING_LTA']['STEER_REQUEST_2'], rx.vl['STEERING_LTA']['STEER_ANGLE_CMD'], rx.vl['STEERING_LTA']['TORQUE_WIND_DOWN']))
  assert max(abs(t) for _, t in lka) > 0 and max(abs(t) for _, t in lka) <= CarControllerParams(cp).STEER_MAX
  assert all(x == (0, 0, 0, 0) for x in lta)


def test_other_eps_or_no_fw_is_untouched(monkeypatch):
  with_file(monkeypatch, True)
  assert params(CAR.TOYOTA_RAV4_TSS2_2023, US_EPS).steerControlType == SteerControlType.angle
  assert params(CAR.TOYOTA_RAV4_TSS2_2023, None).steerControlType == SteerControlType.angle
