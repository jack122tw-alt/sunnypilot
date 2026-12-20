import unittest

from opendbc.car import Bus, gen_empty_fingerprint
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.radar_interface import CUSTIN_RADAR_START_ADDR, CustinSlot
from opendbc.car.hyundai.values import CAR, DBC, HyundaiFlags
from opendbc.sunnypilot.car.hyundai.escc import ESCC_MSG


class TestCustinRadar(unittest.TestCase):
  def test_flag_and_dbc(self):
    self.assertTrue(CAR.HYUNDAI_CUSTIN_1ST_GEN.config.flags & HyundaiFlags.CUSTIN_RADAR)
    self.assertFalse(HyundaiFlags.CUSTIN_RADAR & HyundaiFlags.HAS_BSM)
    self.assertEqual(DBC[CAR.HYUNDAI_CUSTIN_1ST_GEN][Bus.radar], 'custin_radar')

  def test_radar_unavailable_detection(self):
    fingerprint = gen_empty_fingerprint()
    CP = CarInterface.get_params(CAR.HYUNDAI_CUSTIN_1ST_GEN, fingerprint, [], False, False, False)
    self.assertTrue(CP.radarUnavailable)

    fingerprint[1][CUSTIN_RADAR_START_ADDR] = 8
    CP = CarInterface.get_params(CAR.HYUNDAI_CUSTIN_1ST_GEN, fingerprint, [], False, False, False)
    self.assertFalse(CP.radarUnavailable)

  def test_escc_takes_priority(self):
    fingerprint = gen_empty_fingerprint()
    fingerprint[1][CUSTIN_RADAR_START_ADDR] = 8
    fingerprint[0][ESCC_MSG] = 8
    CP = CarInterface.get_params(CAR.HYUNDAI_CUSTIN_1ST_GEN, fingerprint, [], False, False, False)
    CP_SP = CarInterface.get_params_sp(CP, CAR.HYUNDAI_CUSTIN_1ST_GEN, fingerprint, [], False, False, False)
    RD = CarInterface.RadarInterface(CP, CP_SP)
    self.assertTrue(RD.use_escc)
    self.assertTrue(RD.use_radar_interface_ext)
    self.assertEqual(RD.trigger_msg, ESCC_MSG)

  def test_custin_radar_interface_setup(self):
    fingerprint = gen_empty_fingerprint()
    fingerprint[1][CUSTIN_RADAR_START_ADDR] = 8
    CP = CarInterface.get_params(CAR.HYUNDAI_CUSTIN_1ST_GEN, fingerprint, [], False, False, False)
    CP_SP = CarInterface.get_params_sp(CP, CAR.HYUNDAI_CUSTIN_1ST_GEN, fingerprint, [], False, False, False)
    RD = CarInterface.RadarInterface(CP, CP_SP)
    self.assertTrue(RD.custin)
    self.assertFalse(RD.use_radar_interface_ext)
    self.assertEqual(RD.trigger_msg, 0x253)
    self.assertIsNotNone(RD.rcp)
    self.assertIsNotNone(RD.scp)

  def test_slot_solve_and_swap(self):
    slot = CustinSlot()
    for i in range(12):
      swapped = slot.update(i / 33., 20.0 - i * 0.1, 5.0)
      self.assertFalse(swapped)
    d_rel, v_rel = slot.solve(v_ego=10.0)
    self.assertAlmostEqual(v_rel, -5.0)
    self.assertTrue(18.0 < d_rel < 20.0)
    # range jump = different object took the slot
    self.assertTrue(slot.update(12 / 33., 5.0, 5.0))
    # long gap = slot reused
    self.assertTrue(slot.update(12 / 33. + 1.0, 5.0, 5.0))


if __name__ == "__main__":
  unittest.main()
