import unittest

from opendbc.can import CANPacker
from opendbc.car import Bus, gen_empty_fingerprint, structs
from opendbc.car.fw_versions import match_fw_to_car
from opendbc.car.subaru.fingerprints import FW_VERSIONS
from opendbc.car.subaru.interface import CarInterface
from opendbc.car.subaru.values import CAR, DBC, CanBus


class TestSubaruFingerprint(unittest.TestCase):
  def test_fw_version_format(self):
    for platform, fws_per_ecu in FW_VERSIONS.items():
      for (ecu, _, _), fws in fws_per_ecu.items():
        fw_size = len(fws[0])
        for fw in fws:
          assert len(fw) == fw_size, f"{platform} {ecu}: {len(fw)} {fw_size}"

  def test_wrx_manual_firmware(self):
    ecu = structs.CarParams.Ecu
    fw = FW_VERSIONS[CAR.SUBARU_WRX_2026]
    abs_fw, = fw[(ecu.abs, 0x7b0, None)]
    engine_fw, = fw[(ecu.engine, 0x7a2, None)]
    abs_ecu = structs.CarParams.CarFw(brand="subaru", ecu=ecu.abs, address=0x7b0, fwVersion=abs_fw)
    engine_ecu = structs.CarParams.CarFw(brand="subaru", ecu=ecu.engine, address=0x7a2, fwVersion=engine_fw)
    for camera_fw in fw[(ecu.fwdCamera, 0x787, None)]:
      camera = structs.CarParams.CarFw(brand="subaru", ecu=ecu.fwdCamera, address=0x787, fwVersion=camera_fw)
      for ecus in ([camera, abs_ecu], [camera, abs_ecu, engine_ecu]):
        assert match_fw_to_car(ecus, "", log=False) == (True, {CAR.SUBARU_WRX_2026})

      assert CAR.SUBARU_WRX_2026 not in match_fw_to_car([camera, engine_ecu], "", log=False)[1]
      unknown_engine = structs.CarParams.CarFw(brand="subaru", ecu=ecu.engine, address=0x7a2, fwVersion=b"other")
      assert CAR.SUBARU_WRX_2026 not in match_fw_to_car([camera, abs_ecu, unknown_engine], "", log=False)[1]

    assert CAR.SUBARU_WRX_2026 not in match_fw_to_car([abs_ecu], "", log=False)[1]
    # A different camera cannot be an exact match, even when engine and ABS match.
    unknown_camera = structs.CarParams.CarFw(brand="subaru", ecu=ecu.fwdCamera, address=0x787, fwVersion=b"other")
    assert CAR.SUBARU_WRX_2026 not in match_fw_to_car([unknown_camera, abs_ecu, engine_ecu], "", allow_fuzzy=False, log=False)[1]


class TestSubaruWrxManual(unittest.TestCase):
  def setUp(self):
    self.car = CAR.SUBARU_WRX_2026
    self.fw = [structs.CarParams.CarFw(brand="subaru", ecu=ecu, address=address, fwVersion=versions[0])
               for (ecu, address, _), versions in FW_VERSIONS[self.car].items()]

  def test_dashcam_only(self):
    fingerprint = gen_empty_fingerprint()
    for release in (False, True):
      cp = CarInterface.get_params(self.car, fingerprint, self.fw, alpha_long=True, is_release=release, docs=False)
      assert cp.dashcamOnly
      CarInterface.get_params_sp(cp, self.car, fingerprint, self.fw, alpha_long=True, is_release_sp=release, docs=False)
      assert cp.dashcamOnly
      assert cp.transmissionType == structs.CarParams.TransmissionType.manual
      assert not cp.autoResumeSng
      assert not cp.alphaLongitudinalAvailable
      assert not cp.openpilotLongitudinalControl

  def test_unverified_transmission(self):
    tcm = structs.CarParams.CarFw(brand="subaru", ecu=structs.CarParams.Ecu.transmission, address=0x7a3, fwVersion=b"other")
    auto_can = gen_empty_fingerprint()
    auto_can[CanBus.main][0x48] = 8
    without_camera = [fw for fw in self.fw if fw.ecu != structs.CarParams.Ecu.fwdCamera]
    for fingerprint, fw in ((gen_empty_fingerprint(), [*self.fw, tcm]), (auto_can, self.fw), (gen_empty_fingerprint(), without_camera)):
      cp = CarInterface.get_params(self.car, fingerprint, fw, alpha_long=False, is_release=False, docs=False)
      assert cp.dashcamOnly
      assert cp.transmissionType == structs.CarParams.TransmissionType.unknown

  def test_manual_car_state(self):
    cp = CarInterface.get_params(self.car, gen_empty_fingerprint(), self.fw, alpha_long=False, is_release=False, docs=False)
    ci = CarInterface(cp, CarInterface.get_non_essential_params_sp(cp, self.car))
    packer = CANPacker(DBC[self.car][Bus.pt])
    ci.update([])  # subscribe to the signals requested by CarState
    for sample, engaged in enumerate((True, False), start=1):
      messages = [
        packer.make_can_msg("ES_Status", CanBus.alt, {"Cruise_Activated": engaged}),
        packer.make_can_msg("ES_Brake", CanBus.alt, {"Cruise_Activated": not engaged}),
      ]
      cs, _ = ci.update([(sample * 50_000_000, messages)])
      assert cs.cruiseState.enabled == engaged
      assert cs.gearShifter == structs.CarState.GearShifter.unknown

    assert "Transmission" not in ci.can_parsers[Bus.pt].vl
    assert "Brake_Pedal" not in ci.can_parsers[Bus.pt].vl
    assert "CruiseControl" not in ci.can_parsers[Bus.alt].vl
