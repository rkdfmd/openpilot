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


OVERTAKE_ARGS = ("LEFT", "RIGHT", "RIGHT_NOW")  # RIGHT_NOW: oncoming traffic, return without waiting for the indicator
SIGNAL_FLASHES = 3      # complete lamp flashes seen on the car before an AutoOvertake change moves
SIGNAL_OFF_FLASHES = 5  # the indicator is released after this many, also when the change is still running
POINT_OF_NO_RETURN_M = 0.4  # car centre to the line being crossed
MIN_LIT_FRAMES = 2      # shorter lamp glitches are not flashes


class AutoOvertakeDesireMixin:
  carrot_fresh = False          # carrotMan + radarState fresh this frame (set from atc_valid in update)
  overtake_lane_change = False  # the running change was started by an AutoOvertake request (not the driver)
  overtake_signalling = False   # the indicator is requested ahead of an admitted change
  overtake_flashes = 0          # complete flashes on the target side since then
  overtake_lit_frames = 0
  overtake_armed = False        # carrot_lane_change_count was armed by an AutoOvertake request

  def _overtake_lamp_output(self):
    """AutoBlinkerControl=2 with an indicator output this car may use; read once per lane change."""
    kick = self.params.get_bool("CanfdBlinkerKick")
    supported = self.kick_supported if kick else self.external_indicator_supported
    return supported and self.params.get_int("AutoBlinkerControl") == 2

  def _overtake_signalled(self, driver_enabled, carrotMan):
    """An admitted AutoOvertake change starts after three real flashes; admission is checked again on that frame.

    The lamp comes from the car (carState.blinkerLamp), so a request that never lights it never moves: AutoOvertake
    times out and shows it. AutoBlinkerControl other than 2 keeps the previous start without the indicator.
    """
    if driver_enabled or not self._overtake_requested(carrotMan):
      return True
    if not self.overtake_signalling:
      if not self._overtake_lamp_output():
        return True
      self.overtake_signalling = True
    if carrotMan.carrotArg == "RIGHT_NOW":
      return True
    return SIGNAL_FLASHES <= self.overtake_flashes < SIGNAL_OFF_FLASHES  # never start once the indicator is off again

  def _overtake_lamp(self, driver_enabled, carrotMan, lamp):
    """Publish the indicator request (modelV2.meta.autoTurnSignal) before and during an AutoOvertake change,
    up to five flashes in total.

    The output side keeps every existing rule: AutoBlinkerControl=2, a verified indicator output, the driver's lever
    first, and our own lamp never read back as a driver request.
    """
    waiting = (self.lane_change_state == LaneChangeState.preLaneChange and self.overtake_signalling and
               not driver_enabled and self._overtake_requested(carrotMan))
    if not waiting:
      self.overtake_signalling = False
    if not waiting and not self.overtake_lane_change:
      self.overtake_flashes = self.overtake_lit_frames = 0
    elif lamp == (BLINKER_LEFT if self.lane_change_direction == LaneChangeDirection.left else BLINKER_RIGHT):
      self.overtake_lit_frames += 1
    else:
      self.overtake_flashes += self.overtake_lit_frames >= MIN_LIT_FRAMES
      self.overtake_lit_frames = 0
    if waiting or self.overtake_lane_change:
      lit = self.overtake_flashes < SIGNAL_OFF_FLASHES
      self.auto_turn_signal = self.lane_change_direction if lit else LaneChangeDirection.none
      self.auto_turn_signal_lane_change = True

  def _overtake_requested(self, carrotMan):
    return (not self.tesla_auto_signals and self.carrot_fresh and
            getattr(carrotMan, "carrotCmd", "") == "OVERTAKE" and getattr(carrotMan, "carrotArg", "") in OVERTAKE_ARGS)

  def _overtake_blinker(self, carrotMan):
    """Re-arms the ATC blinker request while AutoOvertake holds it; see _overtake_release for its end."""
    if not self._overtake_requested(carrotMan):
      return False
    self.carrot_lane_change_count = int(0.2 / DT_MDL)
    self.carrot_blinker_state = BLINKER_LEFT if carrotMan.carrotArg == "LEFT" else BLINKER_RIGHT
    self.overtake_armed = True
    return True

  def _overtake_release(self, carrotMan):
    """A withdrawn or stale request ends on the same frame.

    The 0.2 s countdown would otherwise outlive it as an ordinary request that no longer waits for the indicator,
    and start the very change that was just withdrawn because of traffic.
    """
    if self.overtake_armed and not self._overtake_requested(carrotMan):
      self.overtake_armed = False
      self.carrot_lane_change_count = 0

  @staticmethod
  def _overtake_other_request(carrotMan):
    return carrotMan.carrotCmd == 'OVERTAKE' and carrotMan.carrotArg in OVERTAKE_ARGS

  def _overtake_start(self, driver_enabled, carrotMan):
    self.overtake_lane_change = not driver_enabled and self._overtake_requested(carrotMan)

  def _overtake_cancel(self, carstate, carrotMan, since_crossing):
    """Cancel an AutoOvertake change before the car crosses the line: the target blind spot lights, or carrot_serv
    sends ABORT (a car close ahead in the target lane, or the driver brakes).

    Only while the model lane lines can show the crossing; without them the position is unknown and the change
    continues like any other (driver countersteer still cancels). AutoOvertake sees the cancelled change and ends
    without retrying.
    """
    if self.lane_change_state != LaneChangeState.laneChangeStarting or not self.overtake_lane_change:
      return False
    left = self.lane_change_direction == LaneChangeDirection.left
    torque = getattr(carstate, "steeringTorque", 0.0)
    # The common countersteer cancel follows the held request, which may be released during the change.
    countersteer = getattr(carstate, "steeringPressed", False) and (torque < 0 if left else torque > 0)
    # Closer than POINT_OF_NO_RETURN_M the model may settle in either lane: finish, AutoOvertake then knows where we are.
    if not countersteer and (since_crossing >= 0.0 or self.crossing.y_min is None or self.crossing.y_min < POINT_OF_NO_RETURN_M):
      return False
    abort = (self.carrot_fresh and getattr(carrotMan, "carrotCmd", "") == "OVERTAKE" and
             getattr(carrotMan, "carrotArg", "") == "ABORT")
    if not countersteer and not abort and not getattr(carstate, "leftBlindspot" if left else "rightBlindspot", False):
      return False
    self.lane_change_state = LaneChangeState.off
    self.lane_change_direction = LaneChangeDirection.none
    self.overtake_lane_change = False
    self.desireLog = "OVERTAKE:COUNTERSTEER" if countersteer else "OVERTAKE:ABORT" if abort else "OVERTAKE:BSD_CANCEL"
    return True
