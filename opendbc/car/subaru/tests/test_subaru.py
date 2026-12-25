import unittest

from opendbc.can import CANPacker, CANParser
from opendbc.car import Bus, gen_empty_fingerprint, structs
from opendbc.car.subaru import subarucan
from opendbc.car.subaru.fingerprints import FW_VERSIONS
from opendbc.car.subaru.interface import CarInterface
from opendbc.car.subaru.values import CAR, DBC, CanBus, SubaruFlags, SubaruSafetyFlags


class TestSubaruFingerprint(unittest.TestCase):
  def test_fw_version_format(self):
    for platform, fws_per_ecu in FW_VERSIONS.items():
      for (ecu, _, _), fws in fws_per_ecu.items():
        fw_size = len(fws[0])
        for fw in fws:
          assert len(fw) == fw_size, f"{platform} {ecu}: {len(fw)} {fw_size}"


class TestSubaruWRX(unittest.TestCase):
  def get_params(self, candidate=CAR.SUBARU_WRX_2024, automatic=False, is_release=False):
    fingerprint = gen_empty_fingerprint()
    if automatic:
      fingerprint[0][0x48] = 8
    return CarInterface.get_params(candidate, fingerprint, [], False, is_release, False)

  def test_steers(self):
    CP = self.get_params()
    assert not CP.dashcamOnly
    assert CP.steerControlType == structs.CarParams.SteerControlType.angle
    assert CP.safetyConfigs[0].safetyParam == SubaruSafetyFlags.GEN2 | SubaruSafetyFlags.LKAS_ANGLE

  def test_dashcam_only(self):
    assert self.get_params(automatic=True).dashcamOnly
    assert self.get_params(is_release=True).dashcamOnly
    for candidate in CAR:
      if candidate != CAR.SUBARU_WRX_2024 and candidate.config.flags & SubaruFlags.LKAS_ANGLE:
        assert self.get_params(candidate).dashcamOnly

  def test_hands_on_wheel_alert(self):
    dbc = DBC[CAR.SUBARU_WRX_2024][Bus.pt]
    packer = CANPacker(dbc)
    # payloads recorded from the camera, without the checksum and counter
    for recorded, expected in (
      ("000104000000", "000000000000"),
      ("1c0704000000", "000000000000"),
      ("1e0030000000", "000000000000"),
      # lane departure, LKAS off and all other alerts pass through
      ("0c0006000000", "0c0006000000"),
      ("190000010000", "190000010000"),
      ("0c0706000000", "0c0006000000"),
    ):
      parser = CANParser(dbc, [("WRX_ES_Alerts", 10)], CanBus.camera)
      dat = bytearray(bytes(2) + bytes.fromhex(recorded))
      dat[0] = sum(dat) + 0xC4 + 0x3 & 0xFF
      parser.update([(1, [(0x3C4, bytes(dat), CanBus.camera)])])
      addr, out, bus = subarucan.create_wrx_alerts(packer, 0, parser.vl["WRX_ES_Alerts"])
      assert (addr, bus) == (0x3C4, CanBus.main)
      assert out[2:].hex() == expected, recorded
