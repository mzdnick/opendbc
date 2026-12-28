"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Tire pressures over diagnostics. Mazda does not broadcast them: each value is a UDS
ReadDataByIdentifier reply from the module at 0x720. The controller's poller sends one request a
second (TpmsPoller), carstate_ext decodes the replies into TpmsReadings, card logs them as
CarStateZP.tpms, and panda safety passes exactly this shape of frame (MAZDA_PARAM_TPMS in
safety/modes/mazda_common.h).

The values are kept in DID order, not by wheel: which wheel each DID reads is not known yet.
"""
from dataclasses import dataclass, field

from opendbc.car import uds
from opendbc.car.can_definitions import CanData

TPMS_ADDR = 0x720
TPMS_RESPONSE_ADDR = 0x728
TPMS_BUS = 0

SERVICE_ID = uds.SERVICE_TYPE.READ_DATA_BY_IDENTIFIER
# A positive reply carries the service ID with its response bit set.
POSITIVE_RESPONSE = SERVICE_ID + 0x40
# Every tire DID starts with 0x2A: 0x2A05-0x2A08 pressure, 0x2A0A-0x2A0D air temperature. Slot i of
# the readings is PRESSURE_DIDS[i] and TEMP_DIDS[i].
DID_PREFIX = 0x2A
PRESSURE_DIDS = (0x05, 0x06, 0x07, 0x08)
TEMP_DIDS = (0x0A, 0x0B, 0x0C, 0x0D)
DIDS = PRESSURE_DIDS + TEMP_DIDS
SLOTS = len(PRESSURE_DIDS)

# UNVERIFIED: which physical wheel each DID low byte reads, e.g. {0x05: "fl", 0x0A: "fl", ...}. None
# until a drive with each tire set to a distinct pressure (the 0x728 replies are in the rlog's can
# stream) pins it down; the order a 2025 CX-5 owner reported (fl, fr, rl, rr) is not trusted. Nothing
# may name a wheel from these values while this is None, and a temperature DID is not assumed to share
# a wheel with the pressure DID in its slot.
DID_TO_WHEEL: dict[int, str] | None = None

# 350 kPa across the 255-count range, the scale the MX-5 community measured on the same DIDs.
KPA_PER_COUNT = 1.373
# Air temperature in degrees C is the raw count less 50.
TEMP_OFFSET_C = 50.0
# Raw values that are not a reading. 0 is a sensor not heard yet, common until the wheels turn. 0xFF comes
# for every DID from a car with no sensors in its tires (the Mazda 3 and 6 to 2018, which judge pressure from
# wheel speed); read as a pressure it would be 51 psi all round. Both are in OBDb's captures (github.com/OBDb).
NOT_HEARD_RAW = 0
NO_SENSOR_RAW = 0xFF

# One request a second, the whole set in 8 s, then quiet until the next cycle.
CYCLE_FRAMES = 3000
STEP_FRAMES = 100
FIRST_FRAME = STEP_FRAMES
# Every Mazda is asked. One that has not shown it has sensors by the end of the second round is left alone
# until the next drive.
PROBE_FRAMES = 2 * CYCLE_FRAMES


def create_tpms_read_msg(did: int) -> CanData:
  """The request for one DID: an ISO-TP single frame (3 bytes) with zero padding. The padding is
  part of the shape panda safety pins."""
  return CanData(TPMS_ADDR, bytes([3, SERVICE_ID, DID_PREFIX, did, 0, 0, 0, 0]), TPMS_BUS)


class TpmsPoller:
  """Which tire read goes out on a control frame, if any. The schedule is a pure function of the
  frame number, so a test can start anywhere. has_sensors is TpmsReadings.has_sensors."""

  def request(self, frame: int, has_sensors: bool) -> CanData | None:
    if frame >= PROBE_FRAMES and not has_sensors:
      return None
    step = frame % CYCLE_FRAMES
    if step < FIRST_FRAME or step % STEP_FRAMES != 0:
      return None
    index = step // STEP_FRAMES - 1
    if index >= len(DIDS):
      return None
    return create_tpms_read_msg(DIDS[index])


def decode_response(pci: int, sid: int, did_hi: int, did_lo: int, data: int) -> tuple[int, int] | None:
  """The (DID low byte, raw value) of one positive single-frame reply. Anything else reads as None,
  including the negative reply (7F 22 NRC) a module sends for a DID it does not know."""
  if pci == 4 and sid == POSITIVE_RESPONSE and did_hi == DID_PREFIX and did_lo in DIDS:
    # the parser hands every signal over as a float
    return int(did_lo), int(data)
  return None


def scaled_value(did: int, raw: int) -> float:
  """kPa for a pressure DID, degrees C for a temperature DID, and 0 when the module has no reading."""
  if raw in (NOT_HEARD_RAW, NO_SENSOR_RAW):
    return 0.0
  if did in PRESSURE_DIDS:
    return raw * KPA_PER_COUNT
  return raw - TEMP_OFFSET_C


@dataclass
class TpmsReadings:
  """The latest reply per DID, in DID order (slot i: PRESSURE_DIDS[i], TEMP_DIDS[i]), kPa and degrees
  C, 0 for a DID with no reply yet or no reading. read_count is the positive replies decoded this
  drive, so a reader can tell a fresh value from a held one, and a module that stopped answering.
  has_sensors is a pressure reply other than NO_SENSOR_RAW: the car has sensors, heard yet or not."""
  pressures_kpa: list[float] = field(default_factory=lambda: [0.0] * SLOTS)
  temps_c: list[float] = field(default_factory=lambda: [0.0] * SLOTS)
  read_count: int = 0
  has_sensors: bool = False

  def update(self, did: int, raw: int) -> None:
    value = scaled_value(did, raw)
    if did in PRESSURE_DIDS:
      self.pressures_kpa[PRESSURE_DIDS.index(did)] = value
      self.has_sensors |= raw != NO_SENSOR_RAW
    else:
      self.temps_c[TEMP_DIDS.index(did)] = value
    self.read_count += 1
