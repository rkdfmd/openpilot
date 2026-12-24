"""DesireHelper side of the lfa2 AutoOvertake feature.

Kept out of desire_helper.py so upstream carrot-wip merges touch as few of its lines as possible; desire_helper.py
only calls these methods from a handful of one-line hooks.

carrot_serv (selfdrive/carrot/auto_overtake_serv.py) holds carrotCmd "OVERTAKE LEFT/RIGHT" in the shared command slot
while it wants a lane change and releases it on the first laneChangeFinishing frame. The held request is honoured
only while carrotMan is fresh and never on Tesla auto signals; every normal lane-change admission check still applies.
"""
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.desire_lib.constants import (
  LaneChangeState, LaneChangeDirection, BLINKER_LEFT, BLINKER_RIGHT,
)


OVERTAKE_ARGS = ("LEFT", "RIGHT", "RIGHT_NOW")  # RIGHT_NOW: oncoming traffic, return without the indicator lead time
SIGNAL_LEAD_S = 3.0  # indicator time before an AutoOvertake change moves (about 80-100 m at motorway speed)


class AutoOvertakeDesireMixin:
  carrot_fresh = False          # carrotMan + radarState fresh this frame (set from atc_valid in update)
  overtake_lane_change = False  # the running change was started by an AutoOvertake request (not the driver)
  overtake_signal_time = None   # seconds the indicator has been requested before the start, None = not signalling

  def _overtake_lamp_output(self):
    """AutoBlinkerControl=2 with an indicator output this car may use; read once per lane change."""
    kick = self.params.get_bool("CanfdBlinkerKick")
    supported = self.kick_supported if kick else self.external_indicator_supported
    return supported and self.params.get_int("AutoBlinkerControl") == 2

  def _overtake_signalled(self, driver_enabled, carrotMan):
    """An admitted AutoOvertake change first shows the indicator; admission is checked again on the start frame."""
    if driver_enabled or not self._overtake_requested(carrotMan):
      return True
    if self.overtake_signal_time is None:
      if not self._overtake_lamp_output():
        return True
      self.overtake_signal_time = 0.0
    if carrotMan.carrotArg == "RIGHT_NOW":
      return True
    return self.overtake_signal_time >= SIGNAL_LEAD_S

  def _overtake_lamp(self, driver_enabled, carrotMan):
    """Publish the indicator request (modelV2.meta.autoTurnSignal) before and throughout an AutoOvertake change.

    The output side keeps every existing rule: AutoBlinkerControl=2, a verified indicator output, the driver's lever
    first, and our own lamp never read back as a driver request.
    """
    waiting = (self.lane_change_state == LaneChangeState.preLaneChange and self.overtake_signal_time is not None and
               not driver_enabled and self._overtake_requested(carrotMan))
    self.overtake_signal_time = self.overtake_signal_time + DT_MDL if waiting else None
    if waiting or self.overtake_lane_change:
      self.auto_turn_signal = self.lane_change_direction
      self.auto_turn_signal_lane_change = True

  def _overtake_requested(self, carrotMan):
    return (not self.tesla_auto_signals and self.carrot_fresh and
            getattr(carrotMan, "carrotCmd", "") == "OVERTAKE" and getattr(carrotMan, "carrotArg", "") in OVERTAKE_ARGS)

  def _overtake_blinker(self, carrotMan):
    """Re-arms the ATC blinker request while AutoOvertake holds it; it expires 0.2 s after release or staleness."""
    if not self._overtake_requested(carrotMan):
      return False
    self.carrot_lane_change_count = int(0.2 / DT_MDL)
    self.carrot_blinker_state = BLINKER_LEFT if carrotMan.carrotArg == "LEFT" else BLINKER_RIGHT
    return True

  @staticmethod
  def _overtake_other_request(carrotMan):
    return carrotMan.carrotCmd == 'OVERTAKE' and carrotMan.carrotArg in OVERTAKE_ARGS

  def _overtake_start(self, driver_enabled, carrotMan):
    self.overtake_lane_change = not driver_enabled and self._overtake_requested(carrotMan)

  def _overtake_bsd_cancel(self, carstate, since_crossing):
    """Cancel an AutoOvertake change when the target blind spot lights before the car crosses the line.

    Only while the model lane lines can show the crossing; without them the position is unknown and the change
    continues like any other (driver countersteer still cancels). AutoOvertake sees the cancelled change and ends
    without retrying.
    """
    if (self.lane_change_state != LaneChangeState.laneChangeStarting or not self.overtake_lane_change or
        since_crossing >= 0.0 or self.crossing.y_min is None):
      return False
    left = self.lane_change_direction == LaneChangeDirection.left
    if not getattr(carstate, "leftBlindspot" if left else "rightBlindspot", False):
      return False
    self.lane_change_state = LaneChangeState.off
    self.lane_change_direction = LaneChangeDirection.none
    self.overtake_lane_change = False
    self.desireLog = "OVERTAKE:BSD_CANCEL"
    return True
