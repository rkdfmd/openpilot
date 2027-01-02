"""DesireHelper checks for the lfa2 AutoOvertake feature (kept apart from upstream test_desire_helper.py)."""
from types import SimpleNamespace

from openpilot.cereal import log
from openpilot.selfdrive.controls.tests import test_desire_helper as base

def make_car_state(left_blinker=False):
  car = base.make_car_state(left_blinker)
  car.leftLaneLine = car.rightLaneLine = 10
  car.leftBlindspot = car.rightBlindspot = car.tbtRightRearBlocked = False
  car.tbtRearInputsAvailable = True
  car.brakePressed = False
  car.leftLongDist = car.rightLongDist = car.leftRearLongDist = car.rightRearLongDist = 0.
  return car


class TestDesireHelperAutoOvertake:
  """AutoOvertake holds OVERTAKE LEFT/RIGHT in the carrotMan slot; only fresh carrotMan may drive it."""

  def setup_method(self):
    base.TestDesireHelperDriverIntent.setup_method(self)
    self.carrot_man = SimpleNamespace(atcType="none", carrotCmdIndex=100, carrotCmd="OVERTAKE", carrotArg="NONE")
    self.update()  # settle atcType: its first change is ignored for one frame by design
    self.carrot_man.carrotArg = "LEFT"

  def update(self, fresh=True):
    self.helper.update(make_car_state(), SimpleNamespace(), True, 0.1, self.carrot_man, log.RadarState.new_message(), atc_valid=fresh)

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
      self.helper.update(make_car_state(), SimpleNamespace(), True, lane_change_prob, self.carrot_man, log.RadarState.new_message(),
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
    self.helper.update(car, model, True, lane_change_prob, self.carrot_man, log.RadarState.new_message(), atc_valid=True)

  def test_target_blind_spot_before_crossing_cancels_the_change(self):
    self._step(1.6)
    self._step(1.6)
    assert self.helper.lane_change_state == log.LaneChangeState.laneChangeStarting
    self._step(1.2)
    self._step(1.1, bsd=True)
    assert self.helper.lane_change_state == log.LaneChangeState.off
    self._step(1.1, bsd=True)  # still held for a frame: no restart without a new request edge
    assert self.helper.lane_change_state == log.LaneChangeState.off

  def test_abort_cancels_only_before_the_line_is_crossed(self):
    for crossed in (False, True):
      self.setup_method()
      self._step(1.6)
      self._step(1.6)
      self._step(0.8)
      if crossed:
        self._step(2.6)
      self.carrot_man.carrotArg = "ABORT"
      self._step(2.4 if crossed else 0.8)
      assert self.helper.lane_change_state == (log.LaneChangeState.laneChangeStarting if crossed else log.LaneChangeState.off)

  def test_blind_spot_after_crossing_does_not_cancel(self):
    self._step(1.6)
    self._step(1.6)
    self._step(0.8)
    self._step(2.6)  # line relabelled: the car centre crossed
    self._step(2.4, bsd=True)
    assert self.helper.lane_change_state == log.LaneChangeState.laneChangeStarting

  def test_without_lane_lines_a_blind_spot_still_vetoes_the_request(self):
    self._step()
    self._step()
    self._step(bsd=True)
    assert self.helper.lane_change_state == log.LaneChangeState.off

  def test_driver_lane_change_keeps_existing_blind_spot_behavior(self):
    self.carrot_man.carrotArg = "NONE"
    self.helper.update(make_car_state(left_blinker=True), SimpleNamespace(), True, 0.1, self.carrot_man, log.RadarState.new_message(),
                       atc_valid=True)
    self.helper.update(make_car_state(left_blinker=True), SimpleNamespace(), True, 0.1, self.carrot_man, log.RadarState.new_message(),
                       atc_valid=True)
    assert self.helper.lane_change_state == log.LaneChangeState.laneChangeStarting
    assert not self.helper.overtake_lane_change

  def _signal(self):
    return self.helper.auto_turn_signal if self.helper.auto_turn_signal_lane_change else log.LaneChangeDirection.none

  def _flash(self, frames, side, lane_change_prob=0.1):
    """Run with a real lamp phase: 0.35 s lit, 0.35 s dark."""
    for _ in range(frames):
      car = make_car_state()
      self.lamp_frame = getattr(self, "lamp_frame", -1) + 1
      car.blinkerLamp = side if self.lamp_frame % 14 < 7 else 0
      self.helper.update(car, SimpleNamespace(), True, lane_change_prob, self.carrot_man, log.RadarState.new_message(), atc_valid=True)

  def test_moves_after_three_flashes_and_stops_the_indicator_after_five(self):
    for arg, side, direction in (("LEFT", 1, log.LaneChangeDirection.left), ("RIGHT", 2, log.LaneChangeDirection.right)):
      self.setup_method()
      self.lamp_frame = -1
      self.helper.right.__dict__.update({k: v for k, v in self.helper.left.__dict__.items() if k != "name"})
      self.helper._overtake_lamp_output = lambda: True
      self.carrot_man.carrotArg = arg
      self._run(12, 0.1)  # the output needs about 0.6 s before the first flash
      frames = 0
      while self.helper.lane_change_state == log.LaneChangeState.preLaneChange:
        assert self._signal() == direction
        self._flash(1, side)
        frames += 1
      assert 14 * 2 + 7 < frames <= 14 * 2 + 10  # right after the third flash went dark
      assert self.helper.lane_change_state == log.LaneChangeState.laneChangeStarting
      lit = 0
      while self._signal() == direction:
        assert self.helper.lane_change_state == log.LaneChangeState.laneChangeStarting
        self._flash(1, side)
        lit += 1
      assert 24 <= lit <= 30  # two more flashes
      while self.helper.lane_change_state != log.LaneChangeState.off:
        assert self._signal() == log.LaneChangeDirection.none  # never lit again in this change
        if self.helper.lane_change_state == log.LaneChangeState.laneChangeFinishing:
          self.carrot_man.carrotArg = "NONE"
        self._flash(1, side, 0.0)
      assert self._signal() == log.LaneChangeDirection.none

  def test_no_lamp_or_the_wrong_lamp_never_moves(self):
    for side in (0, 2):
      self.setup_method()
      self.helper._overtake_lamp_output = lambda: True
      self._flash(200, side)
      assert self.helper.lane_change_state == log.LaneChangeState.preLaneChange

  def test_withdrawn_request_turns_the_indicator_off_without_moving(self):
    self.helper._overtake_lamp_output = lambda: True
    self._run(20, 0.1)
    assert self._signal() == log.LaneChangeDirection.left
    self.carrot_man.carrotArg = "NONE"
    self._run(1, 0.1)
    assert self._signal() == log.LaneChangeDirection.none
    self._run(80, 0.1)
    assert self.helper.lane_change_state == log.LaneChangeState.off

  def test_blocked_lane_at_the_end_of_the_lead_time_does_not_start(self):
    self.helper._overtake_lamp_output = lambda: True
    self._run(30, 0.1)
    self.helper.left.lane_change_available = self.helper.left.lane_change_available_geom = False
    self._flash(90, 1)
    assert self.helper.lane_change_state == log.LaneChangeState.preLaneChange
    assert self._signal() == log.LaneChangeDirection.none  # five flashes without a start
    self.helper.left.lane_change_available = self.helper.left.lane_change_available_geom = True
    self._flash(30, 1)
    assert self.helper.lane_change_state == log.LaneChangeState.preLaneChange  # never moves unsignalled

  def test_oncoming_return_does_not_wait_for_the_indicator(self):
    self.helper.right.__dict__.update({k: v for k, v in self.helper.left.__dict__.items() if k != "name"})
    self.helper._overtake_lamp_output = lambda: True
    self.carrot_man.carrotArg = "RIGHT_NOW"
    self._run(3, 0.1)
    assert self.helper.lane_change_state == log.LaneChangeState.laneChangeStarting
    assert self._signal() == log.LaneChangeDirection.right

  def test_our_own_lamp_is_not_read_as_a_driver_request(self):
    import time
    self.helper.kick_supported = self.helper.boundary_indicator_supported = True
    self.helper._overtake_lamp_output = lambda: True
    started = None
    for frame in range(75):
      car = make_car_state(left_blinker=frame > 10 and frame % 14 < 7)  # flashing lamp
      car.blinkerLamp = int(car.leftBlinker)
      car.turnSignalDriverValid, car.turnSignalDriverDirection = True, 0
      if frame > 5:
        self.helper.boundary_indicator.own(time.monotonic(), 1)
      self.helper.update(car, SimpleNamespace(), True, 0.1, self.carrot_man, log.RadarState.new_message(), atc_valid=True)
      if started is None and self.helper.lane_change_state == log.LaneChangeState.laneChangeStarting:
        started = frame
    assert started is not None and 35 <= started <= 60
    assert self.helper.overtake_lane_change

  def test_withdrawal_or_staleness_while_signalling_never_starts_the_change(self):
    """The 0.2 s request countdown must not outlive the request, at any point of its cycle."""
    for frames in range(18, 26):
      for arg, fresh in (("NONE", True), ("ABORT", True), ("LEFT", False)):
        self.setup_method()
        self.helper._overtake_lamp_output = lambda: True
        self._run(frames, 0.1)
        assert self.helper.lane_change_state == log.LaneChangeState.preLaneChange
        self.carrot_man.carrotArg = arg
        for _ in range(8):
          self.update(fresh=fresh)
          assert self.helper.lane_change_state in (log.LaneChangeState.preLaneChange, log.LaneChangeState.off)
        assert self.helper.lane_change_state == log.LaneChangeState.off

  def test_countersteer_cancels_after_the_request_was_released(self):
    self._run(2, 0.1)
    self.carrot_man.carrotArg = "NONE"
    self._run(6, 0.1)
    assert self.helper.lane_change_state == log.LaneChangeState.laneChangeStarting
    car = make_car_state()
    car.steeringPressed, car.steeringTorque = True, -100.0
    self.helper.update(car, SimpleNamespace(), True, 0.1, self.carrot_man, log.RadarState.new_message(), atc_valid=True)
    assert self.helper.lane_change_state == log.LaneChangeState.off

  def test_car_appearing_at_any_moment_before_the_crossing_ends_in_our_lane(self):
    """AutoOvertake and DesireHelper together, with two frames of message delay each way."""
    from dataclasses import replace
    from openpilot.selfdrive.carrot.auto_overtake import AutoOvertake, LC_OFF, LC_PRE, LC_STARTING, LC_FINISHING
    from openpilot.selfdrive.carrot.tests.test_auto_overtake import eligible
    names = {log.LaneChangeState.off: LC_OFF, log.LaneChangeState.preLaneChange: LC_PRE,
             log.LaneChangeState.laneChangeStarting: LC_STARTING, log.LaneChangeState.laneChangeFinishing: LC_FINISHING}
    car_ahead = {"left_leads": ((30.0, 1.0),), "left_near": ((12.0, 1.0),)}
    moved = 0
    for danger_frame in range(45, 120):
      self.setup_method()
      self.lamp_frame = -1
      self.helper._overtake_lamp_output = lambda: True
      ao = AutoOvertake()
      ao.set_params(True, 5, 2, 0, 3, 0)
      args, states, inp, y, started = ["NONE"] * 3, [(LC_OFF, "none")] * 3, eligible(), 1.8, None
      for frame in range(danger_frame + 25):
        state, direction = states[-3]
        inp = replace(inp, now=frame * 0.05, lc_state=state, lc_dir=direction, signalling=state == LC_PRE,
                      **(car_ahead if frame >= danger_frame else {}))
        args.append(ao.update(inp).lane)
        self.carrot_man.carrotArg = args[-3]
        car = make_car_state()
        requested = self._signal() == log.LaneChangeDirection.left
        self.lamp_frame = self.lamp_frame + 1 if requested else -1
        car.blinkerLamp = 1 if requested and self.lamp_frame % 14 < 7 else 0
        starting = self.helper.lane_change_state == log.LaneChangeState.laneChangeStarting
        y = max(1.05, y - 0.02) if starting else 1.8
        started = started or starting
        line = SimpleNamespace(y=[-y])
        model = SimpleNamespace(laneLines=[line, line, SimpleNamespace(y=[1.8]), line])
        self.helper.update(car, model, True, 0.1, self.carrot_man, log.RadarState.new_message(), atc_valid=True)
        left = self.helper.lane_change_direction == log.LaneChangeDirection.left
        states.append((names[self.helper.lane_change_state], "left" if left else "none"))
      assert self.helper.lane_change_state == log.LaneChangeState.off, danger_frame
      moved += bool(started)
    assert 0 < moved < 75  # both cases covered: still signalling and already moving

  def test_veto_on_the_transition_to_finishing(self):
    for veto in ('bsd', 'abort', 'countersteer', 'crossed', 'normal'):
      self.setup_method()
      self._step(1.6)
      self._step(1.6)
      for _ in range(10):
        self._step(0.8)
      assert self.helper.lane_change_state == log.LaneChangeState.laneChangeStarting
      if veto == 'countersteer':
        self.carrot_man.carrotArg = "NONE"
        car = make_car_state()
        car.steeringPressed, car.steeringTorque = True, -100.0
        self.helper.update(car, SimpleNamespace(), True, 0.0, self.carrot_man, log.RadarState.new_message(), atc_valid=True)
      else:
        if veto == 'abort':
          self.carrot_man.carrotArg = "ABORT"
        self._step(2.6 if veto == 'crossed' else 0.8, bsd=veto in ('bsd', 'crossed'), lane_change_prob=0.0)
      if veto in ('normal', 'crossed'):
        assert self.helper.lane_change_state == log.LaneChangeState.laneChangeFinishing
      else:
        assert self.helper.lane_change_state == log.LaneChangeState.off, veto
        assert self.helper.desire == log.Desire.none
        assert self._signal() == log.LaneChangeDirection.none


def test_one_solid_frame_does_not_restart_the_flashes():
  h = TestDesireHelperAutoOvertake()
  h.setup_method()
  h.helper.overtake_car, h.helper.overtake_radar = make_car_state(), log.RadarState.new_message()
  h.helper.beside, h.helper.carrot_fresh = [SimpleNamespace(hidden=False)] * 2, True
  h.helper.lane_change_direction = log.LaneChangeDirection.left
  h.helper.overtake_signalling, h.helper.overtake_flashes = True, 3
  for raw, start in ((10, True), (11, False), (21, False), (20, True)):
    h.helper.overtake_car.leftLaneLine = raw
    assert h.helper._overtake_signalled(False, h.carrot_man) is start
    assert h.helper.overtake_flashes == 3 and h.helper.overtake_signalling


def test_last_overtake_gate_rechecks_the_marking():
  import time
  for raw, age in ((11, .01), (21, .01), (0, .01), (10, 1.)):
    h = TestDesireHelperAutoOvertake()
    h.setup_method()
    cs = make_car_state()
    cs.leftLaneLine = raw
    cs.laneLineInfoMonoTime = int((time.monotonic() - age) * 1e9)
    for _ in range(4):
      h.helper.update(cs, SimpleNamespace(), True, .1, h.carrot_man, log.RadarState.new_message(), atc_valid=True)
    assert h.helper.lane_change_state != log.LaneChangeState.laneChangeStarting
