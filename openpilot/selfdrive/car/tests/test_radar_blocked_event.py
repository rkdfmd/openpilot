"""lfa2: the driver has to take over when the car reports a blocked front radar."""
import pytest

from openpilot.cereal import car, log
from opendbc.car.hyundai.values import HyundaiFlags
from openpilot.selfdrive.car.car_specific import CarSpecificEvents
from openpilot.selfdrive.selfdrived.events import ET

EventName = log.OnroadEvent.EventName


@pytest.mark.parametrize("brand,flags,blocked,expected", [
  ("hyundai", HyundaiFlags.CANFD | HyundaiFlags.CANFD_CAMERA_SCC, True, True),
  ("hyundai", HyundaiFlags.CANFD | HyundaiFlags.CANFD_CAMERA_SCC, False, False),
  ("hyundai", 0, True, False),   # the Casper uses the field for itself
])
def test_blocked_radar_ends_cruise_and_prevents_its_start(brand, flags, blocked, expected):
  CP = car.CarParams.new_message(brand=brand, flags=int(flags), openpilotLongitudinalControl=True)
  CS = car.CarState.new_message(canValid=True, gearShifter="drive", stockSccLeadUnavailable=blocked, vEgo=20.)
  events = CarSpecificEvents(CP.as_reader()).update(CS.as_reader(), car.CarState.new_message(canValid=True).as_reader(), car.CarControl.new_message().as_reader())
  assert (EventName.radarTempUnavailable in events.names) == expected
  assert events.contains(ET.SOFT_DISABLE) == expected and (not expected or events.contains(ET.NO_ENTRY))
