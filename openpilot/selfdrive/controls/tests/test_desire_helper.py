import time
from types import SimpleNamespace
import pytest

from openpilot.cereal import log
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper


def make_car_state(left_blinker=False):
  return SimpleNamespace(
    canValid=True,
    leftBlinker=left_blinker,
    rightBlinker=False,
    vEgo=20.0,
    aEgo=0.0,
    trailerConnected=False,
    steeringTorque=0.0,
    steeringPressed=False,
  )


class TestDesireHelperDriverIntent:
  def setup_method(self):
    self.helper = DesireHelper()
    self.helper._update_params_periodic = lambda: None
    self.helper._process_sides = lambda car, model, radar: None
    self.helper._check_desire_state = lambda model, car, maneuver: None
    self.helper.laneChangeNeedTorque = 0
    self.helper.laneChangeBsd = 0
    self.helper.laneLineCheck = 0

    side = self.helper.left
    side.lane_available = True
    side.edge_available = False
    side.dist_to_edge_far = 2.0
    side.lane_change_available_geom = True
    side.lane_change_available = True
    side.side_object_detected = False
    side.bsd_hold_counter = 0
    side.lane_line_info_mod = 0
    side.lane_line_info_edge_detect = False
    side.lane_change_available_released = False
    side.lane_available_trigger = False
    side.lane_appeared = False
    side.lane_exist_count.counter = 10

    self.carrot_man = SimpleNamespace(
      atcType="fork left",
      carrotCmdIndex=0,
      carrotCmd="",
      carrotArg="",
    )

  def update(self, left_blinker=False, lateral_active=True):
    self.helper.update(
      make_car_state(left_blinker),
      SimpleNamespace(),
      lateral_active,
      0.1,
      self.carrot_man,
      SimpleNamespace(),
    )

  def test_driver_blinker_rearms_lane_change_while_atc_desire_is_already_active(self):
    # The first ATC frame is intentionally ignored when its type changes.
    self.update()

    # ATC keeps the combined desire high while lateral control leaves the FSM off.
    self.update(lateral_active=False)
    assert self.helper.prev_desire_enabled
    assert self.helper.lane_change_state == log.LaneChangeState.off

    # A new physical blinker request must be treated as fresh driver intent even
    # though the combined ATC/driver desire has no rising edge.
    self.update(left_blinker=True)
    assert self.helper.lane_change_state == log.LaneChangeState.preLaneChange

    self.update(left_blinker=True)
    assert self.helper.lane_change_state == log.LaneChangeState.laneChangeStarting

  def test_atc_desire_alone_does_not_rearm_lane_change(self):
    self.update()
    self.update(lateral_active=False)

    self.update()

    assert self.helper.lane_change_state == log.LaneChangeState.off

  @pytest.mark.parametrize('block', ['inactive', 'can', 'speed', 'trailer'])
  def test_bluetooth_lane_request_rejected_by_existing_gates(self, block):
    state = make_car_state()
    state.canValid = block != 'can'
    state.vEgo = 0 if block == 'speed' else 20
    state.trailerConnected = block == 'trailer'
    self.carrot_man.atcType = ''
    seen = []
    self.helper.bluetooth_commands = SimpleNamespace(read=lambda allowed: seen.append(allowed))
    self.helper.update(state, SimpleNamespace(), block != 'inactive', .1, self.carrot_man, SimpleNamespace())
    assert seen == [False]
    assert self.helper.lane_change_state == log.LaneChangeState.off

  def test_bluetooth_lane_request_does_not_skip_blindspot(self):
    self.carrot_man.atcType = ''
    self.helper.laneChangeBsd = 1
    self.helper.left.bsd_hold_counter = 10
    self.helper.left.lane_change_available = False
    self.helper.bluetooth_commands = SimpleNamespace(read=lambda allowed: 'laneLeft' if allowed else None)
    self.update()
    self.update()
    assert self.helper.lane_change_state != log.LaneChangeState.laneChangeStarting


class TestAtcNoPreLaneMove:
  def setup_method(self):
    self.helper = DesireHelper()
    self.helper._update_params_periodic = lambda: None
    self.helper._process_sides = lambda car, model, radar: None
    self.helper._check_desire_state = lambda model, car, maneuver: None
    self.helper.laneChangeNeedTorque = 0
    self.helper.laneChangeBsd = 0
    self.helper.laneLineCheck = 0
    self.helper.laneChangeDelay = 0.0
    for side in (self.helper.left, self.helper.right):
      side.lane_available = True
      side.edge_available = False
      side.dist_to_edge_far = 2.0
      side.lane_change_available_geom = True
      side.lane_change_available = True
      side.side_object_detected = False
      side.bsd_hold_counter = 0
      side.lane_line_info_raw = 15
      side.lane_line_info_mod = 5
      side.lane_line_info_edge_detect = False
      side.lane_change_available_released = False
      side.lane_available_trigger = False
      side.lane_appeared = False
      side.lane_exist_count.counter = 10

  def run(self, atc_type, dist, *, highway=True, frames=10):
    car = make_car_state()
    car.vehicleNaviControlledAccessRoad = highway
    car.gearShifter = "drive"
    car.steerFaultTemporary = car.steerFaultPermanent = False
    car.leftBlindspot = car.rightBlindspot = car.tbtRightRearBlocked = False
    car.tbtRearInputsAvailable = True
    radar = SimpleNamespace(radarErrors=SimpleNamespace(canError=False, radarFault=False,
                            wrongConfig=False, radarUnavailableTemporary=False),
                            leadsLeft=[], leadsRight=[], leadLeft=SimpleNamespace(status=False),
                            leadRight=SimpleNamespace(status=False))
    carrot_man = SimpleNamespace(atcType=atc_type, xDistToTurn=dist, carrotCmdIndex=0, carrotCmd="", carrotArg="")
    for _ in range(frames):
      car.laneLineInfoMonoTime = int((time.monotonic() - 0.01) * 1e9)
      self.helper.update(car, SimpleNamespace(), True, 0.1, carrot_man, radar, atc_valid=True)
    return self.helper.lane_change_state, self.helper.lane_change_direction

  @pytest.mark.parametrize('atc_type,dist,highway', [
    ('fork right prepare', 1500, True),
    ('fork left prepare', 1500, True),
    ('turn right prepare', 400, False),
    ('turn left prepare', 400, False),
  ])
  def test_prepare_guidance_does_not_start_automatic_lane_change(self, atc_type, dist, highway):
    assert self.run(atc_type, dist, highway=highway)[0] == log.LaneChangeState.off

  def test_left_fork_remains_manual_only(self):
    assert self.run('fork left', 150, highway=True)[0] != log.LaneChangeState.laneChangeStarting


class TestDesireHelperAutoOvertake:
  """AutoOvertake holds OVERTAKE LEFT/RIGHT in the carrotMan slot; only fresh carrotMan may drive it."""

  def setup_method(self):
    TestDesireHelperDriverIntent.setup_method(self)
    self.carrot_man = SimpleNamespace(atcType="none", carrotCmdIndex=100, carrotCmd="OVERTAKE", carrotArg="NONE")
    self.update()  # settle atcType: its first change is ignored for one frame by design
    self.carrot_man.carrotArg = "LEFT"

  def update(self, fresh=True):
    self.helper.update(make_car_state(), SimpleNamespace(), True, 0.1, self.carrot_man, SimpleNamespace(), atc_valid=fresh)

  def test_held_request_starts_a_normal_lane_change(self):
    self.update()
    assert self.helper.lane_change_state == log.LaneChangeState.preLaneChange
    self.update()
    assert self.helper.lane_change_state == log.LaneChangeState.laneChangeStarting
    assert self.helper.lane_change_direction == log.LaneChangeDirection.left

  def test_stale_carrot_man_never_requests(self):
    for _ in range(10):
      self.update(fresh=False)
    assert self.helper.lane_change_state == log.LaneChangeState.off

  def test_blocked_side_waits_in_pre_lane_change(self):
    self.helper.left.lane_change_available = False
    self.helper.left.lane_change_available_geom = False
    for _ in range(10):
      self.update()
    assert self.helper.lane_change_state == log.LaneChangeState.preLaneChange

  def test_release_ends_the_request(self):
    self.helper.left.lane_change_available = False
    self.helper.left.lane_change_available_geom = False
    self.update()
    assert self.helper.lane_change_state == log.LaneChangeState.preLaneChange
    self.carrot_man.carrotArg = "NONE"
    for _ in range(6):
      self.update()
    assert self.helper.lane_change_state == log.LaneChangeState.off

  def _run(self, frames, lane_change_prob):
    for _ in range(frames):
      self.helper.update(make_car_state(), SimpleNamespace(), True, lane_change_prob, self.carrot_man, SimpleNamespace(),
                         atc_valid=True)

  def test_release_on_finishing_changes_exactly_one_lane(self):
    self._run(2, 0.1)
    assert self.helper.lane_change_state == log.LaneChangeState.laneChangeStarting
    while self.helper.lane_change_state == log.LaneChangeState.laneChangeStarting:
      self._run(1, 0.0)
    assert self.helper.lane_change_state == log.LaneChangeState.laneChangeFinishing
    self._run(2, 0.0)  # carrot_serv sees finishing and releases within a few frames
    self.carrot_man.carrotArg = "NONE"
    while self.helper.lane_change_state == log.LaneChangeState.laneChangeFinishing:
      self._run(1, 0.0)
    assert self.helper.lane_change_state == log.LaneChangeState.off

  def _step(self, left_line_y=None, bsd=False, lane_change_prob=0.1):
    car = make_car_state()
    car.leftBlindspot = bsd
    model = SimpleNamespace()
    if left_line_y is not None:
      line = SimpleNamespace(y=[left_line_y])
      model.laneLines = [line, line, SimpleNamespace(y=[1.8]), line]
    self.helper.update(car, model, True, lane_change_prob, self.carrot_man, SimpleNamespace(), atc_valid=True)

  def test_target_blind_spot_before_crossing_cancels_the_change(self):
    self._step(1.6)
    self._step(1.6)
    assert self.helper.lane_change_state == log.LaneChangeState.laneChangeStarting
    self._step(1.2)
    self._step(1.1, bsd=True)
    assert self.helper.lane_change_state == log.LaneChangeState.off
    self._step(1.1, bsd=True)  # still held for a frame: no restart without a new request edge
    assert self.helper.lane_change_state == log.LaneChangeState.off

  def test_blind_spot_after_crossing_does_not_cancel(self):
    self._step(1.6)
    self._step(1.6)
    self._step(0.8)
    self._step(2.6)  # line relabelled: the car centre crossed
    self._step(2.4, bsd=True)
    assert self.helper.lane_change_state == log.LaneChangeState.laneChangeStarting

  def test_without_lane_lines_the_change_continues(self):
    self._step()
    self._step()
    self._step(bsd=True)
    assert self.helper.lane_change_state == log.LaneChangeState.laneChangeStarting

  def test_driver_lane_change_keeps_existing_blind_spot_behavior(self):
    self.carrot_man.carrotArg = "NONE"
    self.helper.update(make_car_state(left_blinker=True), SimpleNamespace(), True, 0.1, self.carrot_man, SimpleNamespace(),
                       atc_valid=True)
    self.helper.update(make_car_state(left_blinker=True), SimpleNamespace(), True, 0.1, self.carrot_man, SimpleNamespace(),
                       atc_valid=True)
    assert self.helper.lane_change_state == log.LaneChangeState.laneChangeStarting
    assert not self.helper.overtake_lane_change
