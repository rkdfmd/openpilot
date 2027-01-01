"""AutoOvertake raises the set speed for a pass: the driver's own one must be back afterwards, whatever the driver does."""
import time

import pytest

from openpilot.cereal import car
import openpilot.selfdrive.car.cruise as cruise
from openpilot.selfdrive.car.cruise import ButtonType
from openpilot.selfdrive.car.tests.test_toyota_pcm_mode0 import MemoryParams, MemoryReader, SubMaster, make_cp

OWN, BOOST = 110, 10


class Drive:
  """The whole cruise.py step at 100 Hz with pedals, buttons and commands; carControl follows two frames later."""
  def __init__(self, tap_speed=0):
    self.cruise = cruise.VCruiseCarrot(make_cp(brand="hyundai", carFingerprint="KIA_SORENTO_HEV_4TH_GEN", pcmCruise=False))
    self.cruise.params.values.update(AutoGasTokSpeed=tap_speed)
    self.cs = car.CarState(canValid=True, tbtRearInputsAvailable=True, gearShifter="drive", cruiseState={"available": True})
    self.sm = SubMaster(self.cs)
    self.engaged, self.follow = False, []
    self.speed(OWN)
    self.run(0.1)
    self.press(ButtonType.accelCruise)
    self.cruise.v_cruise_kph = self.cruise.v_cruise_cluster_kph = OWN
    self.run(1.0)

  @property
  def set_kph(self):
    assert self.cruise.v_cruise_kph == self.cruise.v_cruise_cluster_kph
    return round(float(self.cruise.v_cruise_kph), 1)

  def speed(self, kph):
    self.cs.vEgo = self.cs.vEgoCluster = kph / 3.6

  def frame(self, *events):
    self.cs.buttonEvents = [car.CarState.ButtonEvent(type=button, pressed=pressed) for button, pressed in events]
    if self.cs.brakePressed or any(e.type == ButtonType.cancel for e in self.cs.buttonEvents):
      self.engaged = False
    elif any(not e.pressed and e.type in (ButtonType.accelCruise, ButtonType.resumeCruise, ButtonType.decelCruise)
             for e in self.cs.buttonEvents):
      self.engaged = True
    self.follow.append(self.engaged)
    enabled = self.follow[-3] if len(self.follow) > 2 else False
    self.sm["carControl"] = car.CarControl(enabled=enabled, longActive=enabled, latActive=True)
    self.sm.recv_time["carrotMan"] = time.monotonic()
    self.cruise.update_v_cruise(self.cs, self.sm, True)

  def run(self, seconds):
    for _ in range(max(1, round(seconds * 100))):
      self.frame()

  def press(self, button):
    self.frame((button, True))
    self.run(0.1)
    self.frame((button, False))
    self.run(0.1)

  def brake(self, seconds):
    self.cs.brakePressed = True
    self.run(seconds)
    self.cs.brakePressed = False

  def tap_gas(self, seconds=0.2):
    self.cs.gasPressed = True
    self.run(seconds)
    self.cs.gasPressed = False
    self.run(0.1)

  def command(self, cmd, arg):
    self.sm["carrotMan"].carrotCmdIndex += 100
    self.sm["carrotMan"].carrotCmd, self.sm["carrotMan"].carrotArg = cmd, str(arg)
    self.frame()


@pytest.fixture
def drive(monkeypatch):
  monkeypatch.setattr(cruise, "Params", MemoryParams)
  monkeypatch.setattr(cruise, "CommandReader", MemoryReader)
  value = Drive()
  assert value.set_kph == OWN and value.engaged
  return value


def test_raised_and_restored(drive):
  drive.command("BOOST", BOOST)
  assert drive.set_kph == OWN + BOOST
  drive.run(5.0)
  assert drive.set_kph == OWN + BOOST
  drive.command("BOOST", 0)
  assert drive.set_kph == OWN
  drive.command("BOOST", 0)
  assert drive.set_kph == OWN


@pytest.mark.parametrize("resume", [ButtonType.accelCruise, ButtonType.resumeCruise])
@pytest.mark.parametrize("held", [0.01, 0.03, 0.1, 0.5, 3.0])
@pytest.mark.parametrize("after", [0.05, 0.3, 2.0, 15.0])
@pytest.mark.parametrize("restore", [None, "braking", "released"])
def test_resume_after_braking_brings_the_own_speed_back(drive, resume, held, after, restore):
  drive.command("BOOST", BOOST)
  drive.speed(118)
  drive.run(0.5)
  drive.brake(held)
  assert drive.set_kph == OWN  # at once, without any command
  if restore == "braking":
    drive.command("BOOST", 0)
  drive.run(0.02)
  if restore == "released":
    drive.command("BOOST", 0)
  drive.speed(95)
  drive.run(after)
  drive.press(resume)
  assert drive.engaged and drive.set_kph == OWN


def test_cancel_ends_the_boost(drive):
  drive.command("BOOST", BOOST)
  drive.press(ButtonType.cancel)
  assert drive.set_kph == OWN
  drive.press(ButtonType.accelCruise)
  assert drive.engaged and drive.set_kph == OWN


def test_set_after_braking_still_takes_the_current_speed(drive):
  drive.command("BOOST", BOOST)
  drive.speed(118)
  drive.brake(0.5)
  drive.run(0.5)
  drive.speed(114)
  drive.press(ButtonType.decelCruise)
  assert drive.engaged and drive.set_kph == 114


def test_the_next_braking_keeps_the_normal_behaviour(drive):
  drive.command("BOOST", BOOST)
  drive.speed(118)
  drive.brake(0.5)
  drive.run(0.5)
  drive.press(ButtonType.accelCruise)
  drive.run(1.0)
  drive.speed(125)
  drive.brake(0.5)
  drive.run(0.5)
  assert drive.set_kph == 125
  drive.press(ButtonType.accelCruise)
  assert drive.set_kph == 125


@pytest.mark.parametrize("button,expected", [(ButtonType.accelCruise, OWN + BOOST + 10), (ButtonType.decelCruise, OWN + BOOST - 10)])
def test_a_set_speed_the_driver_chooses_meanwhile_stays(drive, button, expected):
  drive.cruise.params.values.update(CruiseSpeedUnitBasic=10)
  drive.run(1.1)
  drive.command("BOOST", BOOST)
  drive.press(button)
  assert drive.set_kph == expected
  drive.command("BOOST", 0)
  assert drive.set_kph == expected
  drive.brake(0.5)
  drive.speed(100)
  drive.run(0.5)
  drive.press(ButtonType.accelCruise)
  assert drive.set_kph == expected


def test_an_accelerator_tap_counts_for_the_own_speed(drive):
  drive.command("BOOST", BOOST)
  drive.tap_gas()
  assert drive.set_kph == OWN + 20
  drive.command("BOOST", 0)
  assert drive.set_kph == OWN + 10  # the same as a tap without a pass


def test_a_long_push_on_the_accelerator_changes_nothing(drive):
  drive.command("BOOST", BOOST)
  drive.tap_gas(2.0)
  assert drive.set_kph == OWN + BOOST
  drive.command("BOOST", 0)
  assert drive.set_kph == OWN


def test_the_boost_ends_by_itself_when_nobody_ends_it(drive):
  drive.command("BOOST", BOOST)
  drive.run(129.0)
  assert drive.set_kph == OWN + BOOST
  drive.run(1.5)
  assert drive.set_kph == OWN


def test_the_boost_ends_with_the_process_that_asked_for_it(drive):
  drive.command("BOOST", BOOST)
  drive.command("OVERTAKE", "RIGHT")
  drive.run(1.0)
  assert drive.set_kph == OWN + BOOST
  drive.sm.alive["carrotMan"] = False
  drive.frame()
  assert drive.set_kph == OWN


def test_the_boost_ends_when_that_process_starts_anew(drive):
  drive.command("BOOST", BOOST)
  carrot_man = drive.sm["carrotMan"]
  carrot_man.carrotCmdIndex, carrot_man.carrotCmd, carrot_man.carrotArg = 0, "", ""
  drive.frame()
  assert drive.set_kph == OWN
  drive.command("BOOST", BOOST)  # the same index as before
  assert drive.set_kph == OWN + BOOST


@pytest.mark.parametrize("arg", ["", "UP", "-10", "1.5"])
def test_no_boost_without_a_whole_number(drive, arg):
  drive.command("BOOST", arg)
  assert drive.set_kph == OWN


def test_no_boost_while_cruise_is_off_or_braking(drive):
  drive.cs.brakePressed = True
  drive.command("BOOST", BOOST)
  assert drive.set_kph == OWN
  drive.brake(0.3)
  drive.speed(90)
  drive.run(0.5)
  assert drive.set_kph == 90 and not drive.engaged  # upstream: releasing the brake shows the current speed
  drive.command("BOOST", BOOST)
  assert drive.set_kph == 90
  drive.press(ButtonType.accelCruise)
  assert drive.set_kph == OWN


def test_the_raised_speed_stays_within_the_cruise_range(drive):
  drive.cruise.v_cruise_kph = drive.cruise.v_cruise_cluster_kph = 158.0
  drive.command("BOOST", BOOST)
  assert drive.set_kph == 161
  drive.command("BOOST", 0)
  assert drive.set_kph == 158


def test_the_app_speed_command_is_unchanged(drive):
  drive.command("SPEED", 90)
  assert drive.set_kph == 90
  drive.command("BOOST", BOOST)
  drive.command("SPEED", 80)
  assert drive.set_kph == 80
  drive.command("BOOST", 0)
  assert drive.set_kph == 80


@pytest.mark.parametrize('arg', ['21', '99', '²', '２', '1' * 5000])
def test_only_configured_boost_range_is_accepted(drive, arg):
  drive.command('BOOST', arg)
  assert drive.set_kph == OWN


@pytest.mark.parametrize('speed', [1, 5, 10, 20])
def test_supported_boost_values_restore(drive, speed):
  drive.command('BOOST', speed)
  assert drive.set_kph == OWN + speed
  drive.command('BOOST', 0)
  assert drive.set_kph == OWN


@pytest.mark.parametrize("signal", ["canValid", "tbtRearInputsAvailable"])
@pytest.mark.parametrize("extra", range(1, 21))
def test_sensor_loss_restores_and_does_not_replay_boost(drive, signal, extra):
  drive.command("BOOST", extra)
  assert drive.set_kph == OWN + extra
  setattr(drive.cs, signal, False)
  drive.run(1.)
  assert drive.set_kph == OWN + extra  # carrot_serv decides first, and a few bad frames are normal
  drive.run(1.)
  assert drive.set_kph == OWN
  drive.command("BOOST", extra)
  assert drive.set_kph == OWN
  setattr(drive.cs, signal, True)
  drive.run(.5)
  assert drive.set_kph == OWN


@pytest.mark.parametrize('extra', range(1, 21))
def test_abort_ends_boost_even_while_lane_command_occupies_slot(drive, extra):
  drive.command('BOOST', extra)
  assert drive.set_kph == OWN + extra
  drive.command('OVERTAKE', 'RIGHT')
  drive.command('OVERTAKE', 'ABORT')
  assert drive.set_kph == OWN
  drive.command('OVERTAKE', 'NONE')
  drive.run(.8)
  assert drive.set_kph == OWN


@pytest.mark.parametrize("name,value", [("canValid", False), ("tbtRearInputsAvailable", False), ("stockSccLeadUnavailable", True)])
@pytest.mark.parametrize("extra", range(1, 21))
def test_no_new_boost_on_first_unavailable_frame(drive, name, value, extra):
  setattr(drive.cs, name, value)
  drive.command("BOOST", extra)
  assert drive.set_kph == OWN
  setattr(drive.cs, name, not value)
  drive.run(.3)
  assert drive.set_kph == OWN


def test_confirmed_radar_block_ends_boost_immediately(drive):
  drive.command("BOOST", BOOST)
  assert drive.set_kph == OWN + BOOST
  drive.cs.stockSccLeadUnavailable = True
  drive.frame()
  assert drive.set_kph == OWN
