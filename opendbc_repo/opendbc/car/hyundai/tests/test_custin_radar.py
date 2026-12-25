import unittest

from opendbc.car import Bus, gen_empty_fingerprint
from opendbc.car.hyundai.fingerprints import FW_VERSIONS
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.radar_interface import CUSTIN_RADAR_ADDRS, CUSTIN_RADAR_START_ADDR, CustinSlot
from opendbc.car.hyundai.values import CAR, DBC, HyundaiFlags


class TestCustinRadar(unittest.TestCase):
  def test_flag_and_dbc(self):
    self.assertTrue(CAR.HYUNDAI_CUSTIN_1ST_GEN.config.flags & HyundaiFlags.CUSTIN_RADAR)
    # 2 ** 15 must stay clear of the bits carrot already uses around it
    self.assertEqual(HyundaiFlags.CUSTIN_RADAR, 2 ** 15)
    self.assertFalse(HyundaiFlags.CUSTIN_RADAR & HyundaiFlags.RADAR_SCC)
    self.assertFalse(HyundaiFlags.CUSTIN_RADAR & HyundaiFlags.CHECKSUM_CRC8)
    self.assertFalse(HyundaiFlags.CUSTIN_RADAR & HyundaiFlags.CAMERA_SCC)
    self.assertEqual(DBC[CAR.HYUNDAI_CUSTIN_1ST_GEN][Bus.pt], 'hyundai_kia_generic')
    self.assertEqual(DBC[CAR.HYUNDAI_CUSTIN_1ST_GEN][Bus.radar], 'custin_radar')
    self.assertEqual(CUSTIN_RADAR_ADDRS[-1], 0x253)

  def test_210406_fingerprint(self):
    versions = [v for vs in FW_VERSIONS[CAR.HYUNDAI_CUSTIN_1ST_GEN].values() for v in vs]
    self.assertTrue(any(b'99211-O3000 210406' in v for v in versions))

  def test_radar_unavailable_detection(self):
    fingerprint = gen_empty_fingerprint()
    CP = CarInterface.get_params(CAR.HYUNDAI_CUSTIN_1ST_GEN, fingerprint, [], False, False, False)
    self.assertTrue(CP.radarUnavailable)

    fingerprint[1][CUSTIN_RADAR_START_ADDR] = 8
    CP = CarInterface.get_params(CAR.HYUNDAI_CUSTIN_1ST_GEN, fingerprint, [], False, False, False)
    self.assertFalse(CP.radarUnavailable)
    # Factory SCC longitudinal stays in charge: no EnableRadarTracks forcing,
    # so factory FCA/AEB is not disabled by this port.
    self.assertFalse(CP.openpilotLongitudinalControl)
    self.assertTrue(CP.pcmCruise)

  def test_custin_radar_interface_setup(self):
    fingerprint = gen_empty_fingerprint()
    fingerprint[1][CUSTIN_RADAR_START_ADDR] = 8
    CP = CarInterface.get_params(CAR.HYUNDAI_CUSTIN_1ST_GEN, fingerprint, [], False, False, False)
    RD = CarInterface.RadarInterface(CP)
    self.assertTrue(RD.custin)
    self.assertEqual(RD.trigger_msg_tracks, 0x253)
    self.assertIsNotNone(RD.rcp_tracks)
    # Primary replaces the SCC11 lead point, never published twice.
    self.assertIsNone(RD.rcp_scc)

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
