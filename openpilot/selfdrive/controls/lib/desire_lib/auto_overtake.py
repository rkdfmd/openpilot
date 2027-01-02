"""DesireHelper side of the lfa2 AutoOvertake feature.

Kept out of desire_helper.py so upstream carrot-wip merges touch as few of its lines as possible; desire_helper.py
only calls these methods from a handful of one-line hooks.

carrot_serv (selfdrive/carrot/auto_overtake_serv.py) holds carrotCmd "OVERTAKE LEFT/RIGHT" in the shared command slot
while it wants a lane change and releases it on the first laneChangeFinishing frame. The held request is honoured
only while carrotMan is fresh and never on Tesla auto signals; every normal lane-change admission check still applies.

Route-guided changes (ATC) get one more check here: no start next to a car that has just gone out of every sensor's view.
"""
import time

from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.desire_lib.constants import (
  LaneChangeState, LaneChangeDirection, BLINKER_LEFT, BLINKER_RIGHT,
)
from openpilot.selfdrive.controls.lib.desire_lib.hidden_car import HiddenCar
from openpilot.selfdrive.controls.lib.desire_lib.roadside import cars_beside
from openpilot.selfdrive.controls.lib.desire_lib.side_guard import marking_current, side_veto


OVERTAKE_ARGS = ("LEFT", "RIGHT", "RIGHT_NOW")  # RIGHT_NOW: oncoming traffic, return without waiting for the indicator
SIGNAL_FLASHES = 3      # complete lamp flashes seen on the car before an AutoOvertake change moves
SIGNAL_OFF_FLASHES = 5  # the indicator is released after this many, also when the change is still running
MIN_LIT_FRAMES = 2      # shorter lamp glitches are not flashes
SHOULDER_MAX_M = 4.0    # a wider space beside us is more than a hard shoulder
SHOULDER_GROWTH_M = 0.8
SHOULDER_TAU_S = 2.0
HOME_LANE_S = 600.0     # the lane that a pass has left is still there this much later
EDGE_STD_MAX = 0.4      # a road edge that the model is sure of
LANE_MIN_M = 2.5
YELLOW_DASHES = (20, 25)


def _dashed(side):
  return side.lane_line_info_raw != 0 and side.lane_line_info_mod in (0, 5)  # 0 is an unknown line


class AutoOvertakeDesireMixin:
  carrot_fresh = False          # carrotMan + radarState fresh this frame (set from atc_valid in update)
  overtake_lane_change = False  # the running change was started by an AutoOvertake request (not the driver)
  route_lane_change = False     # track ordinary automatic ATC separately from the overtake lamp
  overtake_signalling = False   # the indicator is requested ahead of an admitted change
  overtake_flashes = 0          # complete flashes on the target side since then
  overtake_lit_frames = 0
  overtake_armed = False        # carrot_lane_change_count was armed by an AutoOvertake request
  beside = None                 # (left, right) HiddenCar
  nudge = 0.0                   # the driver steers: positive to the left
  overtake_home = 0             # frames left in which a request to the right is the return to the lane that the pass left
  shoulder_m = None             # from our right line to the edge of the road while there is no lane

  def _overtake_inputs(self, atc_valid, carstate, radarState, modeldata=None):
    """Every frame, before the lane change logic."""
    self.carrot_fresh = bool(atc_valid)
    self.overtake_car = carstate
    self.overtake_radar = radarState = cars_beside(radarState, getattr(carstate, "vEgo", 0.0), modeldata)
    self.nudge = getattr(carstate, "steeringTorque", 0.0) if getattr(carstate, "steeringPressed", False) else 0.0
    self._watch_shoulder(self.right)
    if self.beside is None:
      self.beside = (HiddenCar(), HiddenCar())
    try:
      lead = radarState.leadOne
      ahead = (float(lead.dRel), float(lead.vLead)) if lead.status else None
      now, v_ego = time.monotonic(), float(carstate.vEgo)
      for car, name in zip(self.beside, ("left", "right"), strict=True):
        if self.lane_change_state == LaneChangeState.laneChangeStarting:
          car.reset()
          continue
        leads = (*getattr(radarState, "leadsLeft" if name == "left" else "leadsRight"),
                 radarState.leadLeft if name == "left" else radarState.leadRight)
        car.update(now, v_ego, [(float(l.dRel), float(l.vRel), float(l.dPath)) for l in leads if l.status],
                   bool(getattr(carstate, name + "Blindspot")), float(getattr(carstate, name + "RearLongDist", 0.0)),
                   float(getattr(carstate, name + "LongDist", 0.0)), ahead, self.carrot_fresh)
    except (AttributeError, TypeError, ValueError):
      self.beside = None  # unreadable: the checks of DesireHelper itself remain

  def _overtake_view(self, carrotMan, radarState):
    """What the side checks of this frame look at: only for our own changes without the guard rails."""
    return self.overtake_radar if self._overtake_requested(carrotMan) or self.overtake_lane_change or self.route_lane_change else radarState

  def _overtake_geometry(self, modeldata, carrotMan):
    """Every frame after the lane geometry. The car passed hides the outer line of the lane that we return to, and the
    model then sees no lane there: the change waited for it until it timed out. The camera of the car still shows the
    white dashed line, and we have just come from that lane. Every car and blind-spot check stays.

    The blind spot is also remembered for a while after it got dark. That car is the one just passed, and the return is only
    requested once it has measurably fallen back or the return delay is over: then it does not hold the indicator any more."""
    self.overtake_home = max(0, self.overtake_home - 1)
    if self._overtake_requested(carrotMan):
      self._yellow_dashes(self.left if carrotMan.carrotArg == "LEFT" else self.right)
    side = self.right
    if not (self.overtake_home and self._overtake_requested(carrotMan) and carrotMan.carrotArg != "LEFT" and
            side.lane_line_info_raw in (10, 15, *YELLOW_DASHES)):
      return
    if not side.lane_change_available_geom:
      stds = list(modeldata.roadEdgeStds)
      if len(stds) == 2 and stds[1] <= EDGE_STD_MAX and side.dist_to_edge < LANE_MIN_M:
        return
      side.lane_change_available_geom = True
    if not side.bsd_detected_now and carrotMan.carrotArg == "RIGHT":
      side.bsd_hold_counter = 0
    side.lane_change_available = not side.side_object_detected and (side.bsd_hold_counter == 0 or self.laneChangeBsd < 0)

  def _yellow_dashes(self, side):
    """The camera of the car reports the same dashed line in white and in yellow. AutoOvertake asks for the change only
    while it is sure that a lane lies behind the line (auto_overtake_line.py): the colour of one frame must not stop it."""
    if side.lane_line_info_raw in YELLOW_DASHES and (side.lane_available or side.edge_available):
      side.lane_change_available_geom = True
      side.lane_change_available = not side.side_object_detected and (side.bsd_hold_counter == 0 or self.laneChangeBsd < 0)

  def _right_atc_ready(self, side, opening, inputs_clear, dashed_ready):
    # Losing a marking (11 -> 0) can look like a dashed edge. Require an actual opening.
    # Tesla has its own signal handshake and no Hyundai TBT rear-input feed.
    if _dashed(side):
      return dashed_ready
    if not self.tesla_auto_signals and side.dist_to_edge < SHOULDER_MAX_M and not self._lane_beyond(side):
      return False
    return opening and (self.tesla_auto_signals or inputs_clear) if side.lane_line_info_raw == 0 else inputs_clear

  def _watch_shoulder(self, side):
    """How wide the road is beside our line while there is no lane."""
    edge = side.dist_to_edge
    if (self.lane_change_state in (LaneChangeState.laneChangeStarting, LaneChangeState.laneChangeFinishing) or
        edge >= SHOULDER_MAX_M or _dashed(side)):
      self.shoulder_m = None  # there may be a lane
    elif side.lane_exist_count.counter <= 0:
      self.shoulder_m = edge if self.shoulder_m is None else self.shoulder_m + (edge - self.shoulder_m) * DT_MDL / SHOULDER_TAU_S

  def _lane_beyond(self, side):
    """A lane, not the hard shoulder, which is wide enough for the 2.5 m of SideState. SideState also still remembers the lane
    that we have just left as "appeared", so its line has to be there now, and it must not be the edge of that shoulder."""
    line = side.lane_exist_count
    if line.counter <= 0 or line.false_count:  # the counter stays up for a moment after the line is gone and its position has jumped
      return False
    return (self.shoulder_m is None or side.dist_to_edge > self.shoulder_m + SHOULDER_GROWTH_M or
            side.dist_to_edge - side.lane_width_queue[-1] > SHOULDER_GROWTH_M)  # not the average, which lags behind

  def _route_blocked(self):
    """Early route check. A nudge can clear this wait, but not the final automatic lane veto."""
    if self.carrot_lane_change_count > 0 or self._auto_app_direction or self.beside is None:
      return False
    left = self.lane_change_direction == LaneChangeDirection.left
    return self.beside[0 if left else 1].hidden and not (self.nudge > 0 if left else self.nudge < 0)

  def _overtake_lamp_output(self):
    """AutoBlinkerControl=2 with an indicator output this car may use; read once per lane change."""
    kick = self.params.get_bool("CanfdBlinkerKick")
    supported = self.kick_supported if kick else self.external_indicator_supported
    return supported and self.params.get_int("AutoBlinkerControl") == 2

  def _overtake_veto(self, left):
    if not self.carrot_fresh or self.beside is None:
      return True
    return (self.beside[0 if left else 1].hidden or
            side_veto(self.overtake_car, self.overtake_radar, "left" if left else "right"))

  def _overtake_signalled(self, driver_enabled, carrotMan):
    """An admitted AutoOvertake change starts after three real flashes; admission is checked again on that frame.

    The lamp comes from the car (carState.blinkerLamp), so a request that never lights it never moves: AutoOvertake
    times out and shows it. AutoBlinkerControl other than 2 keeps the previous start without the indicator.
    """
    if self._overtake_requested(carrotMan):
      left = self.lane_change_direction == LaneChangeDirection.left
      # The request can outlive the dashed line during the indicator lead time.
      raw = getattr(self.overtake_car, "leftLaneLine" if left else "rightLaneLine", -1)
      if left != (carrotMan.carrotArg == "LEFT") or self._overtake_veto(left):
        self.overtake_signalling = False
        self.overtake_flashes = self.overtake_lit_frames = 0
        return False
      if raw not in (10, 15, *YELLOW_DASHES) or not marking_current(self.overtake_car, time.monotonic()):
        return False  # not on this frame. AutoOvertake withdraws when it lasts; the flashes seen so far still count
    if driver_enabled:
      return True
    if not self._overtake_requested(carrotMan):
      return not self._route_blocked()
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

  def _overtake_start(self, driver_enabled, carrotMan, route=False):
    self.overtake_lane_change = not driver_enabled and self._overtake_requested(carrotMan)
    self.route_lane_change = route and not self.overtake_lane_change
    passing = self.overtake_lane_change and self.lane_change_direction == LaneChangeDirection.left
    self.overtake_home = int(HOME_LANE_S / DT_MDL) if passing else 0

  def _overtake_cancel(self, carstate, carrotMan, since_crossing):
    """Cancel an AutoOvertake change before the car crosses the line: the target blind spot lights, or carrot_serv
    sends ABORT (a car close ahead in the target lane, or the driver brakes).

    Stop requesting the change on a veto until a crossing is observed. Do not command a reverse
    lane change when an obstacle appears after crossing.
    """
    if self.lane_change_state != LaneChangeState.laneChangeStarting or not (self.overtake_lane_change or self.route_lane_change):
      return False
    left = self.lane_change_direction == LaneChangeDirection.left
    torque = getattr(carstate, "steeringTorque", 0.0)
    # The common countersteer cancel follows the held request, which may be released during the change.
    countersteer = getattr(carstate, "steeringPressed", False) and (torque < 0 if left else torque > 0)
    # Cancelled right at the line the car may settle in either lane: AutoOvertake follows the lane lines to know which.
    if not countersteer and since_crossing >= 0.0:
      return False
    abort = (self.overtake_lane_change and self.carrot_fresh and getattr(carrotMan, "carrotCmd", "") == "OVERTAKE" and
             getattr(carrotMan, "carrotArg", "") == "ABORT")
    if not countersteer and not abort and not self._overtake_veto(left):
      return False
    self.lane_change_state = LaneChangeState.off
    self.lane_change_direction = LaneChangeDirection.none
    self.overtake_lane_change = self.route_lane_change = False
    self.desireLog = "OVERTAKE:COUNTERSTEER" if countersteer else "OVERTAKE:ABORT" if abort else "OVERTAKE:BSD_CANCEL"
    return True
