"""lfa2: lane keeping on or off survives an ignition cycle (selfdrive/carrot/lat_enabled_keep.py)."""
import pytest

from openpilot.cereal import car
import openpilot.selfdrive.car.cruise as cruise
from openpilot.selfdrive.car.cruise import ButtonType
from openpilot.selfdrive.car.tests.test_toyota_pcm_mode0 import MemoryParams, MemoryReader, SubMaster, make_cp

KEEP, LAST = "LatEnabledKeep", "LatEnabledLast"


class Car:
  """One device: the parameters stay, card (and with it VCruiseCarrot) starts again with every ignition."""
  def __init__(self, monkeypatch, **values):
    self.params = MemoryParams()
    self.params.values.update({KEEP: 1, "CancelButtonMode": 0, "LfaButtonMode": 0, "AutoGasTokSpeed": 0, **values})
    self.writes = []
    put = self.params.put_bool_nonblocking
    self.params.put_bool_nonblocking = lambda key, value: (self.writes.append((key, value)), put(key, value))[1]
    monkeypatch.setattr(cruise, "Params", lambda *args: self.params)
    monkeypatch.setattr(cruise, "CommandReader", MemoryReader)
    self.ignition()

  def ignition(self):
    self.cruise = cruise.VCruiseCarrot(make_cp(brand="hyundai", carFingerprint="KIA_SORENTO_HEV_4TH_GEN", pcmCruise=False))
    self.cs = car.CarState(canValid=True, gearShifter="drive", vEgo=20., vEgoCluster=20.)
    self.sm = SubMaster(self.cs)
    self.sm["carControl"] = car.CarControl(enabled=False)
    self.frame()

  def frame(self, *events):
    self.cs.buttonEvents = [car.CarState.ButtonEvent(type=button, pressed=pressed) for button, pressed in events]
    self.cruise.update_v_cruise(self.cs, self.sm, True)

  def press(self, button, frames=10):
    self.frame((button, True))
    for _ in range(frames):
      self.frame()
    self.frame((button, False))

  @property
  def lane_keeping(self):
    return self.cruise._lat_enabled


def test_lane_keeping_starts_as_the_driver_left_it(monkeypatch):
  drive = Car(monkeypatch)
  assert not drive.lane_keeping  # nothing remembered yet
  drive.press(ButtonType.lfaButton)
  assert drive.lane_keeping
  for _ in range(3):
    drive.ignition()
    assert drive.lane_keeping
  drive.press(ButtonType.lfaButton)
  for _ in range(2):
    drive.ignition()
    assert not drive.lane_keeping


def test_every_way_of_switching_is_remembered(monkeypatch):
  drive = Car(monkeypatch)
  drive.press(ButtonType.accelCruise)  # SET/RES also switch steering on
  drive.ignition()
  assert drive.lane_keeping
  drive.press(ButtonType.cancel, frames=120)  # a long cancel switches it off
  assert not drive.lane_keeping
  drive.ignition()
  assert not drive.lane_keeping


@pytest.mark.parametrize("auto_engage", (0, 1, 2))
def test_auto_engage_still_starts_with_lane_keeping_on(monkeypatch, auto_engage):
  drive = Car(monkeypatch, AutoEngage=auto_engage, **{LAST: 0})
  assert drive.lane_keeping == (auto_engage > 0)


def test_setting_off_restores_the_old_start(monkeypatch):
  drive = Car(monkeypatch, **{KEEP: 0, LAST: 1})
  assert not drive.lane_keeping
  drive.press(ButtonType.lfaButton)
  drive.ignition()
  assert not drive.lane_keeping


def test_state_is_written_only_when_it_changes(monkeypatch):
  drive = Car(monkeypatch, **{LAST: 1})
  for _ in range(300):
    drive.frame()
  assert drive.writes == []
  drive.press(ButtonType.lfaButton)
  for _ in range(300):
    drive.frame()
  assert drive.writes == [(LAST, False)]
