"""AutoOvertake: prompt start, number of lanes, raised speed on the right, return with a hidden lane line."""
from dataclasses import replace
from types import SimpleNamespace as NS

import pytest

from openpilot.selfdrive.carrot.auto_overtake import IDLE, CHANGE_LEFT, CHANGE_RIGHT, MOVE_RIGHT, PASSING, LC_PRE, LC_OFF, LC_STARTING
from openpilot.selfdrive.carrot.tests import test_auto_overtake as left
from openpilot.selfdrive.carrot.tests import test_auto_overtake_right as right
from openpilot.selfdrive.controls.lib.desire_lib.auto_overtake import HOME_LANE_S
from openpilot.selfdrive.controls.tests import test_desire_helper_auto_overtake as desire
from openpilot.common.realtime import DT_MDL

DT, KPH = left.DT, left.KPH


def request_time(ao, inp, limit=12.0):
  while inp.now < limit:
    out, _, inp = left.run(ao, inp, DT)
    if out.lane != "NONE":
      return out.lane, inp.now
  return None, inp.now


@pytest.mark.parametrize("lead_kph, radar, latest", [(60, True, 1.2), (80, True, 1.2), (92, True, 1.2), (60, False, 5.2)])
def test_a_clearly_slower_car_is_not_watched_for_long(lead_kph, radar, latest):
  side, seconds = request_time(left.make(), left.eligible(v_ego=95 * KPH, lead_v=lead_kph * KPH, lead_d=60.0, lead_radar=radar))
  assert side == "LEFT" and latest - 0.4 < seconds <= latest


@pytest.mark.parametrize("wobble", [-1.0, 1.0])
def test_following_at_sixty_does_not_restart_the_time_again_and_again(wobble):
  ao, inp, out = left.make(), left.eligible(v_ego=60 * KPH, lead_v=60 * KPH, lead_radar=True), None
  for i in range(80):
    inp = replace(inp, v_ego=(60 + wobble * (i % 2)) * KPH)
    out, _, inp = left.run(ao, inp, DT)
  assert out.lane == "LEFT"


@pytest.mark.parametrize("lane, count, allowed", [(0, 2, False), (0, 1, False), (0, 3, True), (3, 3, False), (0, 0, True), (2, 3, True), (0, 15, True)])
def test_right_is_looked_at_from_three_lanes_on(lane, count, allowed):
  ao = right.make()
  inp = replace(right.drive(ao, lane=lane, lane_count=count), **right.SLOW_LEAD)
  seen = set()
  for _ in range(int(5.2 / DT)):
    out, _, inp = right.run(ao, inp, DT)
    seen.add("오른쪽" in ao.block_reason or ao.side == "right")
  assert out.lane == ("RIGHT" if allowed else "LEFT")
  assert allowed or seen == {False}  # not a word about the right side


def on_the_right(ao, **kw):
  out, _, inp = right.run(ao, replace(right.drive(ao), **right.SLOW_LEAD), 5.2)
  assert ao.state == MOVE_RIGHT
  inp, boosts = replace(inp, lc_state=LC_STARTING, lc_dir="right"), []
  for i in range(1, 61):  # like right.cross, with the boost commands
    moved = 3.5 * i / 60
    lines = (1.75 + moved, 1.75 - moved) if moved < 1.75 else (moved - 1.75, 5.25 - moved)
    _, got, inp = right.run(ao, replace(inp, left_line_m=lines[0], right_line_m=lines[1], **(kw | right.FREE_ROAD if moved > 1.75 else {})), DT)
    boosts += got
  inp = replace(inp, lc_state=LC_OFF, lc_dir="none", right_line_raw=11, right_lane_prob=0.2, right_lane_width=())
  _, got, inp = right.run(ao, inp, 1.0)
  assert ao.state == IDLE
  return boosts + got, inp


def test_moving_right_passes_with_the_added_speed_and_gives_it_back():
  ao = right.make(boost=10)
  boosts, inp = on_the_right(ao, left_leads=((25.0, -4.0),))
  assert boosts == [10]
  _, boosts, inp = right.run(ao, replace(inp, v_cruise_kph=110.0), 5.0)
  assert boosts == []
  _, boosts, inp = right.run(ao, replace(inp, left_leads=(), left_bsd=True), 2.0)
  assert boosts == []                 # still beside us
  _, boosts, inp = right.run(ao, replace(inp, left_bsd=False), 2.5)
  assert boosts == [0]
  assert ao.right_boost is None


@pytest.mark.parametrize("change", [{"lead_status": True, "lead_d": 40.0, "lead_v": 85 * KPH}, {"active": False}, {"brake_pressed": True}])
def test_raised_speed_on_the_right_ends_when_it_no_longer_helps(change):
  ao = right.make(boost=10)
  boosts, inp = on_the_right(ao, left_leads=((25.0, -4.0),))
  assert boosts == [10]
  right.run(ao, replace(inp, v_cruise_kph=110.0, **change), 1.0)
  assert ao.right_boost is None


@pytest.mark.parametrize("boost, kw", [(0, {"left_leads": ((25.0, -4.0),)}), (10, {"enforcement": True, "left_leads": ((25.0, -4.0),)}), (10, {})])
def test_no_raised_speed_on_the_right_without_a_reason(boost, kw):
  ao = right.make(boost=boost)
  boosts, inp = on_the_right(ao, **kw)
  assert boosts + right.run(ao, inp, 25.0)[1] == []


def test_a_slower_car_beyond_the_corner_radar_is_not_an_empty_lane():
  """It was 75 m ahead when we crossed the line. The return was announced and then withdrawn when it came into view."""
  ao = left.make(boost=0)
  out, _, inp = left.run(ao, left.eligible(lead_d=85.0, lead_v=75 * KPH, lead_radar=True, v_ego=95 * KPH), 2.3)
  assert ao.state == CHANGE_LEFT
  out, inp = left.complete_change(ao, inp, "left")
  inp, gap, seen = replace(inp, lead_status=False), ao.target.gap, set()
  assert ao.state == PASSING and gap > 50.0
  while gap > 3.5:
    gap -= 20 * KPH * DT
    out, _, inp = left.run(ao, replace(inp, right_leads=((gap, -20 * KPH),) if gap < 45.0 else ()), DT)
    seen.add((ao.state, ao.return_reason == ""))
  assert seen == {(PASSING, False)}   # never announced too early
  _, inp = left.fall_back(ao, replace(inp, right_leads=()), v_rel=-20 * KPH, start=3.5)
  out, _, _ = left.run(ao, inp, 4.0)
  assert out.lane == "RIGHT"


def test_a_slower_car_that_never_comes_into_view_does_not_hold_the_return_for_good():
  ao = left.make(boost=0)
  _, _, inp = left.run(ao, left.eligible(lead_d=85.0, lead_v=75 * KPH, lead_radar=True, v_ego=95 * KPH), 2.3)
  _, inp = left.complete_change(ao, inp, "left")
  out, _, _ = left.run(ao, replace(inp, lead_status=False), 30.0)
  assert ao.state == CHANGE_RIGHT and out.lane == "RIGHT"


def test_a_change_that_does_not_begin_says_why():
  ao = left.make()
  _, _, inp = left.run(ao, left.eligible(), 5.2)
  assert ao.state == CHANGE_LEFT and ao.wait_note(inp) == ""
  _, _, inp = left.run(ao, inp, 1.6)
  assert ao.wait_note(inp) == "차로변경대기"
  inp = replace(inp, lc_state=LC_PRE, lc_dir="left")
  _, _, inp = left.run(ao, inp, 0.2)
  assert ao.wait_note(inp) == "차로·옆차확인"
  assert left.make().wait_note(replace(inp, lc_state=LC_OFF)) == ""


class TestReturnWithAHiddenLine:
  """The passed car hides the outer line of the lane we come from, and the model sees no lane there."""

  def setup_method(self):
    self.case = desire.TestDesireHelperAutoOvertake()
    self.case.setup_method()
    self.helper, self.carrot = self.case.helper, self.case.carrot_man
    self.carrot.carrotArg = "RIGHT"
    side = self.helper.right
    side.lane_line_info_raw, side.dist_to_edge = 10, 6.0
    side.lane_change_available = side.lane_change_available_geom = side.side_object_detected = False
    side.bsd_hold_counter, side.bsd_detected_now = 0, False
    self.helper.overtake_home = int(HOME_LANE_S / DT_MDL)
    self.model = NS(roadEdgeStds=[0.2, 0.2])

  def allowed(self):
    self.helper._overtake_geometry(self.model, self.carrot)
    return self.helper.right.lane_change_available

  def test_returns(self):
    assert self.allowed()

  @pytest.mark.parametrize("name, value", [("side_object_detected", True), ("lane_line_info_raw", 11),
                                           ("lane_line_info_raw", 21), ("lane_line_info_raw", 0), ("dist_to_edge", 1.5)])
  def test_never_past_a_car_a_line_or_the_edge(self, name, value):
    setattr(self.helper.right, name, value)
    assert not self.allowed()

  def test_yellow_dashes_do_not_stop_what_auto_overtake_asks_for(self):
    """The camera reports the same dashes in both colours; only a requested change looks past the colour."""
    self.helper.overtake_home = 0
    for side, arg in ((self.helper.left, "LEFT"), (self.helper.right, "RIGHT")):
      self.carrot.carrotArg = arg
      side.side_object_detected, side.bsd_hold_counter = False, 0
      for raw, lane, car, expected in ((20, True, False, True), (25, True, False, True), (21, True, False, False),
                                       (20, False, False, False), (20, True, True, False)):
        side.lane_line_info_raw, side.lane_available, side.edge_available, side.side_object_detected = raw, lane, False, car
        side.lane_change_available = side.lane_change_available_geom = False
        self.helper._overtake_geometry(self.model, self.carrot)
        assert side.lane_change_available is expected
    self.carrot.carrotArg = "NONE"
    side.side_object_detected = side.lane_change_available = False
    assert not self.allowed()

  @pytest.mark.parametrize("arg, lit, expected", [("RIGHT", False, True), ("RIGHT", True, False), ("RIGHT_NOW", False, False)])
  def test_only_the_memory_of_the_blind_spot_is_dropped(self, arg, lit, expected):
    side, self.carrot.carrotArg = self.helper.right, arg
    side.bsd_hold_counter, side.bsd_detected_now = 20, lit
    assert self.allowed() is expected

  @pytest.mark.parametrize("frames, arg", [(0, "RIGHT"), (1000, "LEFT"), (1000, "NONE")])
  def test_only_for_the_return_after_a_pass(self, frames, arg):
    self.helper.overtake_home, self.carrot.carrotArg = frames, arg
    assert not self.allowed()
