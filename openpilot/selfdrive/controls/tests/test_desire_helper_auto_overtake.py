"""DesireHelper checks for the lfa2 AutoOvertake feature (kept apart from upstream test_desire_helper.py)."""
from types import SimpleNamespace

from openpilot.cereal import log
from openpilot.selfdrive.controls.tests import test_desire_helper as base

make_car_state = base.make_car_state


class TestDesireHelperAutoOvertake:
  """AutoOvertake holds OVERTAKE LEFT/RIGHT in the carrotMan slot; only fresh carrotMan may drive it."""

  def setup_method(self):
    base.TestDesireHelperDriverIntent.setup_method(self)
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
