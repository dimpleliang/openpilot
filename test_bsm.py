from collections import Counter
import pytest
from opendbc.car.toyota.interface import CarInterface as CI
from opendbc.car.toyota.values import CAR
from opendbc.car import Bus, structs
from opendbc.car.toyota.enhanced_bsm import Gear
from opendbc.safety.tests.libsafety.libsafety_py import libsafety as lib, make_CANPacket

@pytest.mark.parametrize('candidate', [CAR.TOYOTA_RAV4_TSS2_2022, CAR.TOYOTA_RAV4_TSS2_2023])
@pytest.mark.parametrize('alpha', [False, True])
@pytest.mark.parametrize('present', [False, True])
def test_lab(candidate,alpha,present):
  p=CI.get_params(candidate,{0:{1014:8} if present else {},1:{0x190:8},2:{}},[],alpha,False,False)
  ci=CI(p)
  assert not p.radarUnavailable
  assert bool(ci.CS.bsm)==bool(ci.CC.bsm_poll)==present
  lib.set_safety_hooks(structs.CarParams.SafetyModel.toyota,p.safetyConfigs[0].safetyParam)
  def tx(data,bus=0):
    return bool(lib.safety_tx_hook(make_CANPacket(0x750,bus,data)))
  assert tx(bytes.fromhex("0f023e0000000000")) == alpha
  assert not tx(bytes.fromhex("4102216900000001"))
  if not present:
    assert not tx(bytes.fromhex("4102216900000000"))
    return
  s=structs.CarState(gearShifter='drive',canValid=True)
  poll=ci.CC.bsm_poll
  msgs=[m for i in range(321) for m in poll.update(s,i)]
  assert Counter(m.dat[0] for m in msgs[2:])=={65:5,66:5}
  s.gearShifter=Gear.reverse
  stop=poll.update(s,321)
  assert len(stop)==2 and not poll.update(s,322)
  for m in msgs+stop:
    assert tx(m.dat) and not tx(m.dat,1)
  cp=ci.CS.get_can_parsers(p)[Bus.pt]
  s.gearShifter=Gear.drive
  def update(*data,stock=False):
    cp.update((1000000000,[(1880,bytes.fromhex(d),0) for d in data]))
    s.leftBlindspot=stock
    s.rightBlindspot=False
    ci.CS.bsm.merge(cp,s)
    return s.leftBlindspot,s.rightBlindspot
  assert update('41066169002e0000','4206616900003200')==(True,True)
  assert update('41066169001f0000')==(False,True)
  assert update('41037f69002e0000')==(False,True)
  for _ in range(98): result=update()
  assert result==(False,False)
  assert update(stock=True)==(True,False)
  s.gearShifter=Gear.park
  assert update('41066169002e0000')==(False,False)
