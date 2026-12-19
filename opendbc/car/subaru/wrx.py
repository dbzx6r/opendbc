from opendbc.car.can_definitions import CanRecvCallable
from opendbc.car.subaru.subarucan import subaru_checksum
from opendbc.car.subaru.values import CanBus


# Passive layout check only. Never use this list to select a platform.
_DIRECT_LAYOUT = {
  (CanBus.main, 0x40), (CanBus.main, 0x11a), (CanBus.main, 0x3ac),
  (CanBus.alt, 0x13a), (CanBus.alt, 0x13c), (CanBus.alt, 0x222),
  (CanBus.alt, 0x22d), (CanBus.alt, 0x241), (CanBus.camera, 0x124),
}


def has_wrx_bus_layout(can_recv: CanRecvCallable) -> bool:
  """Look for consecutive checksummed frames while Panda is in normal routing."""
  counters = {}
  observed = set()
  # card receives 100 packets per second with a bounded socket timeout.
  for _ in range(60):
    for packet in can_recv(wait_for_one=True):
      for frame in packet:
        if frame.address == 0x48 and frame.src in (CanBus.main, CanBus.alt):
          return False
        key = (frame.src, frame.address)
        if key not in _DIRECT_LAYOUT or len(frame.dat) != 8:
          continue
        if subaru_checksum(frame.address, None, bytearray(frame.dat)) != frame.dat[0]:
          continue
        counter = frame.dat[1] & 0xf
        if key in counters and (counter - counters[key]) % 16 == 1:
          observed.add(key)
        counters[key] = counter
    if observed == _DIRECT_LAYOUT:
      return True
  return False
