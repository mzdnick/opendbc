"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Tire-pressure reads: the poller's schedule and frame shape (the shape panda safety pins), the
decode of the replies, which cars are asked and for how long, and the road from a reply on the bus to the carstate's
TpmsReadings, which card logs as CarStateZP.tpms.
"""
import pytest

from opendbc.car.mazda.tests.conftest import car_controller, car_interface, car_params
from opendbc.car.mazda.values import CAR, MazdaFlags, MazdaSafetyFlags
from opendbc.sunnypilot.car.mazda.tpms import (CYCLE_FRAMES, DID_PREFIX, DID_TO_WHEEL, DIDS, KPA_PER_COUNT, NO_SENSOR_RAW,
                                                NOT_HEARD_RAW, PRESSURE_DIDS, PROBE_FRAMES, SERVICE_ID, SLOTS, STEP_FRAMES,
                                                TEMP_DIDS, TPMS_RESPONSE_ADDR, TpmsPoller, TpmsReadings, create_tpms_read_msg,
                                                decode_response, scaled_value)

# What a 2025 CX-5 owner read on a cold morning: 0x95 is 204.6 kPa, 29.7 psi.
REPORTED_RAW = 0x95


def reply(did: int, raw: int) -> bytes:
  """One positive single-frame reply: 04 62 2A DID RAW."""
  return bytes([4, SERVICE_ID + 0x40, DID_PREFIX, did, raw, 0, 0, 0])


def feed(CI, i: int, dat: bytes, bus: int = 0) -> TpmsReadings | None:
  """One CarInterface.update that carries a single 0x728 frame; the carstate's readings after it."""
  CI.update([(int(i * 1e7), [(TPMS_RESPONSE_ADDR, dat, bus)])])
  return CI.CS.tpms_readings


class TestPoller:
  def test_one_read_a_second_then_quiet_until_the_next_cycle(self):
    poller = TpmsPoller()
    sent = {frame: poller.request(frame, True) for frame in range(2 * CYCLE_FRAMES)}
    sent = {frame: msg for frame, msg in sent.items() if msg is not None}
    first_cycle = [STEP_FRAMES * (i + 1) for i in range(len(DIDS))]
    assert sorted(sent) == first_cycle + [CYCLE_FRAMES + f for f in first_cycle]
    assert [sent[f].dat[3] for f in sorted(sent)] == list(DIDS) * 2

  @pytest.mark.parametrize("did", DIDS)
  def test_frame_shape_is_the_one_safety_pins(self, did):
    msg = create_tpms_read_msg(did)
    assert (msg.address, msg.src) == (0x720, 0)
    assert msg.dat == bytes([3, SERVICE_ID, DID_PREFIX, did, 0, 0, 0, 0])

  def test_a_car_that_shows_no_sensors_is_left_alone(self):
    poller = TpmsPoller()
    sent = [frame for frame in range(4 * CYCLE_FRAMES) if poller.request(frame, False) is not None]
    assert len(sent) == 2 * len(DIDS) and sent[-1] < PROBE_FRAMES
    assert poller.request(PROBE_FRAMES + STEP_FRAMES, True) is not None

  @pytest.mark.parametrize("candidate", [CAR.MAZDA_CX5_2022, CAR.MAZDA_CX9_2021, CAR.MAZDA_3])
  def test_the_controller_polls_every_mazda(self, candidate):
    assert car_controller(alpha_long=False, candidate=candidate).tpms_poller is not None


class TestDecode:
  @pytest.mark.parametrize(("did", "raw"), [(0x05, REPORTED_RAW), (0x08, 0xB4), (0x0A, 0x44), (0x0D, 0x3C)])
  def test_positive_reply(self, did, raw):
    assert decode_response(4, 0x62, DID_PREFIX, did, raw) == (did, raw)

  def test_the_parsers_floats_come_back_as_ints(self):
    assert decode_response(4.0, 98.0, 42.0, 5.0, 149.0) == (5, 149)
    assert all(type(v) is int for v in decode_response(4.0, 98.0, 42.0, 5.0, 149.0))

  @pytest.mark.parametrize("dat", [
    "037f223100000000",  # 7F 22 31: requestOutOfRange, a DID the module does not know
    "04622b0500000000",  # another DID page
    "046e2a0500000000",  # another service
    "04622a0900000000",  # DID 0x2A09 sits between the pressure and temperature ones
    "1041622a0595000000",  # a first frame: more than one frame long
    "0000000000000000",
  ])
  def test_anything_else_reads_as_nothing(self, dat):
    pci, sid, did_hi, did_lo, data, *_ = bytes.fromhex(dat)
    assert decode_response(pci, sid, did_hi, did_lo, data) is None


class TestScale:
  def test_pressure(self):
    assert scaled_value(0x05, REPORTED_RAW) == pytest.approx(REPORTED_RAW * KPA_PER_COUNT)

  def test_temperature(self):
    assert scaled_value(0x0A, 68) == 18.0

  @pytest.mark.parametrize("raw", [NOT_HEARD_RAW, NO_SENSOR_RAW])
  def test_no_reading_is_zero_for_both_kinds(self, raw):
    assert scaled_value(0x05, raw) == 0.0
    assert scaled_value(0x0A, raw) == 0.0


class TestSlots:
  def test_slots_follow_did_order(self):
    readings = TpmsReadings()
    for i, did in enumerate(PRESSURE_DIDS):
      readings.update(did, 100 + i)
    for i, did in enumerate(TEMP_DIDS):
      readings.update(did, 60 + i)
    assert readings.pressures_kpa == pytest.approx([(100 + i) * KPA_PER_COUNT for i in range(SLOTS)])
    assert readings.temps_c == [10.0 + i for i in range(SLOTS)]
    assert readings.read_count == len(DIDS)

  def test_no_wheel_is_named_until_a_drive_proves_it(self):
    # DID_TO_WHEEL stays None until a drive with a distinct pressure in each tire sets it. When it is
    # set it must name each wheel once per kind of DID.
    if DID_TO_WHEEL is None:
      return
    assert set(DID_TO_WHEEL) == set(DIDS)
    wheels = {"fl", "fr", "rl", "rr"}
    assert {DID_TO_WHEEL[d] for d in PRESSURE_DIDS} == wheels
    assert {DID_TO_WHEEL[d] for d in TEMP_DIDS} == wheels


class TestHasSensors:
  @pytest.mark.parametrize(("raw", "has"), [(NO_SENSOR_RAW, False), (NOT_HEARD_RAW, True), (REPORTED_RAW, True)])
  def test_only_ff_says_there_are_none(self, raw, has):
    readings = TpmsReadings()
    assert not readings.has_sensors
    for did in PRESSURE_DIDS:
      readings.update(did, raw)
    assert readings.has_sensors is has

  def test_a_temperature_does_not_count(self):
    readings = TpmsReadings()
    readings.update(TEMP_DIDS[0], 68)
    assert not readings.has_sensors


class TestFlags:
  @pytest.mark.parametrize("platform", list(CAR))
  def test_every_mazda_carries_both_together(self, platform):
    for alpha_long in (False, True):
      for teardown in (False, True):
        CP = car_params(platform, alpha_long=alpha_long, teardown=teardown)
        assert CP.flags & MazdaFlags.TPMS.value
        assert CP.safetyConfigs[0].safetyParam & MazdaSafetyFlags.TPMS.value


def test_no_two_mazda_flags_share_a_bit():
  # IntFlag takes a second name for a used bit as an alias, silently. TPMS is set on every Mazda, so sharing
  # ANGLE_EPS_V6's bit made every other angle EPS read as a V6 with the wrong build, and steering was refused.
  for flags in (MazdaFlags, MazdaSafetyFlags):
    aliases = {name for name, flag in flags.__members__.items() if flag.name != name}
    assert not aliases, f"{flags.__name__}: {aliases}"


@pytest.mark.parametrize("alpha_long", [False, True])
class TestRepliesReachTheCarState:
  def test_nothing_read_is_zero(self, alpha_long):
    readings = feed(car_interface(alpha_long), 0, bytes(8))
    assert readings == TpmsReadings()

  def test_a_reply_lands_in_its_slot_and_holds(self, alpha_long):
    CI = car_interface(alpha_long)
    readings = feed(CI, 0, reply(0x05, REPORTED_RAW))
    assert readings.read_count == 1
    assert readings.pressures_kpa[0] == pytest.approx(REPORTED_RAW * KPA_PER_COUNT)
    assert readings.pressures_kpa[1:] == [0.0] * (SLOTS - 1), "a slot without a reply reads 0"
    readings = feed(CI, 1, reply(0x0A, 68))
    assert readings.temps_c[0] == 18.0
    assert readings.pressures_kpa[0] == pytest.approx(REPORTED_RAW * KPA_PER_COUNT), "the pressure holds"
    assert readings.read_count == 2

  def test_every_did_finds_its_slot(self, alpha_long):
    CI = car_interface(alpha_long)
    for i, did in enumerate(DIDS):
      readings = feed(CI, i, reply(did, 0x64 + i))
    assert readings.pressures_kpa == pytest.approx([(0x64 + i) * KPA_PER_COUNT for i in range(SLOTS)])
    assert readings.temps_c == [0x64 + SLOTS + i - 50.0 for i in range(SLOTS)]
    assert readings.read_count == len(DIDS)

  def test_a_negative_reply_changes_nothing(self, alpha_long):
    CI = car_interface(alpha_long)
    feed(CI, 0, reply(0x05, REPORTED_RAW))
    readings = feed(CI, 1, bytes.fromhex("037f223100000000"))
    assert readings.read_count == 1

  def test_a_no_reading_reply_stays_zero(self, alpha_long):
    readings = feed(car_interface(alpha_long), 0, reply(0x06, 0))
    assert readings.pressures_kpa[1] == 0.0
    assert readings.read_count == 1

  def test_a_reply_on_the_camera_bus_is_not_read(self, alpha_long):
    readings = feed(car_interface(alpha_long), 0, reply(0x05, REPORTED_RAW), bus=2)
    assert readings.read_count == 0
