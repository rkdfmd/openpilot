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


class AutoOvertakeDesireMixin:
  carrot_fresh = False          # carrotMan + radarState fresh this frame (set from atc_valid in update)
  overtake_lane_change = False  # the running change was started by an AutoOvertake request (not the driver)

  def _overtake_requested(self, carrotMan):
    return (not self.tesla_auto_signals and self.carrot_fresh and
            getattr(carrotMan, "carrotCmd", "") == "OVERTAKE" and getattr(carrotMan, "carrotArg", "") in ("LEFT", "RIGHT"))

  def _overtake_blinker(self, carrotMan):
    """Re-arms the ATC blinker request while AutoOvertake holds it; it expires 0.2 s after release or staleness."""
    if not self._overtake_requested(carrotMan):
      return False
    self.carrot_lane_change_count = int(0.2 / DT_MDL)
    self.carrot_blinker_state = BLINKER_LEFT if carrotMan.carrotArg == "LEFT" else BLINKER_RIGHT
    return True

  @staticmethod
  def _overtake_other_request(carrotMan):
    return carrotMan.carrotCmd == 'OVERTAKE' and carrotMan.carrotArg in ('LEFT', 'RIGHT')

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
