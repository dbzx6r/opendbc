import unittest

from opendbc.car import gen_empty_fingerprint, structs
from opendbc.car.subaru.fingerprints import FW_VERSIONS
from opendbc.car.subaru.interface import CarInterface
from opendbc.car.subaru.values import CAR, SubaruFlags, SubaruSafetyFlags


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
