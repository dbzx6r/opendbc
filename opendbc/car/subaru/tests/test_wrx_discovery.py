import os
import unittest
from unittest.mock import Mock, patch

from opendbc.can import CANPacker
from opendbc.car import Bus
from opendbc.car.can_definitions import CanData
from opendbc.car.car_helpers import fingerprint
from opendbc.car.subaru.fingerprints import FW_VERSIONS
from opendbc.car.subaru.values import CAR, DBC, SUBARU_VERSION_REQUEST
from opendbc.car.subaru.wrx import has_wrx_bus_layout
from opendbc.car.vin import VIN_UNKNOWN


class TestWrxDiscovery(unittest.TestCase):
  def setUp(self):
    self.platform = CAR.SUBARU_WRX_2024
    self.packer = CANPacker(DBC[self.platform][Bus.pt])
    self.versions = {address: versions[0] for (_, address, _), versions in FW_VERSIONS[self.platform].items()}

  def recv(self, wait_for_one=False):
    names = (("Throttle", "Steering_2", "BodyInfo"),
             ("Wheel_Speeds", "Brake_Status", "ES_Status", "WRX_Direction", "Cruise_Status"), ("ES_LKAS_ANGLE",))
    return [[CanData(*self.packer.make_can_msg(name, bus, {})) for bus, group in enumerate(names) for name in group]]

  def test_reject_incomplete_or_invalid_layout(self):
    packet = self.recv()[0]
    assert not has_wrx_bus_layout(lambda **kw: [packet])  # frozen counter
    assert not has_wrx_bus_layout(lambda **kw: [self.recv()[0][:-1]])
    assert not has_wrx_bus_layout(lambda **kw: [self.recv()[0] + [CanData(0x48, bytes(8), 0)]])

    def damaged(wait_for_one=False):
      frames = self.recv()[0]
      addr, data, bus = frames[-1]
      frames[-1] = CanData(addr, bytes([data[0] ^ 1]) + data[1:], bus)
      return [frames]

    assert not has_wrx_bus_layout(damaged)

  def test_direct_probe(self):
    routes = []
    queries = []

    def probe(send, recv, bus, addrs, requests, responses, offset):
      queries.append((bus, requests))
      result = {(addr, None): self.versions[addr] for addr, _ in addrs if addr in self.versions and
                requests[-1] == SUBARU_VERSION_REQUEST and bus == (0 if addr == 0x787 else 1)}
      return Mock(get_data=Mock(return_value=result))

    with patch.dict(os.environ, {"WRX_DIRECT_FW": "1", "SKIP_FW_QUERY": "", "FINGERPRINT": ""}), \
         patch("opendbc.car.car_helpers.get_vin", side_effect=AssertionError("unexpected VIN query")), \
         patch("opendbc.car.fw_versions.IsoTpParallelQuery", side_effect=probe):
      candidate, _, vin, fw, _, exact = fingerprint(self.recv, self.fail, routes.append, None)
      assert candidate == self.platform and exact and vin == VIN_UNKNOWN
      assert {f.address for f in fw if not f.logging} == set(self.versions)
      assert {bus for bus, _ in queries} == {0, 1}
      assert set(routes) == {False}
      # Engine firmware was missing on a warm restart. Both camera and ABS
      # must still identify the same manual WRX, even on the direct path.
      del self.versions[0x7a2]
      assert fingerprint(self.recv, self.fail, routes.append, None)[0] == self.platform
      del self.versions[0x7b0]
      assert fingerprint(self.recv, self.fail, routes.append, None)[0] is None
      assert set(routes) == {False}

  def test_normal_discovery_unchanged(self):
    for enabled, recv in (("0", self.recv), ("1", lambda **kw: [[CanData(0x48, bytes(8), 0)]])):
      routes = []
      with patch.dict(os.environ, {"WRX_DIRECT_FW": enabled, "SKIP_FW_QUERY": "", "FINGERPRINT": ""}), \
           patch("opendbc.car.car_helpers.get_vin", return_value=(-1, -1, VIN_UNKNOWN)) as vin, \
           patch("opendbc.car.car_helpers.get_present_ecus", return_value=set()), \
           patch("opendbc.car.car_helpers.get_fw_versions_ordered", return_value=[]):
        fingerprint(recv, self.fail, routes.append, None)
        vin.assert_called_once()
        assert routes == [True, False]
