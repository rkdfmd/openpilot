"""AutoOvertake with right first: into a free lane on the right and stay there, else pass on the left as before."""
from dataclasses import replace

import pytest

from openpilot.selfdrive.carrot.auto_overtake import (
  AutoOvertake, OvertakeInput, IDLE, CHANGE_LEFT, PASSING, MOVE_RIGHT, CHANGE_RIGHT,
  LC_OFF, LC_PRE, LC_STARTING, LC_FINISHING,
)

DT = 0.05
KPH = 1 / 3.6
WITHDRAWN = ("NONE", "ABORT")
FREE_ROAD = {"lead_status": False, "v_ego": 100 * KPH}
SLOW_LEAD = {"lead_status": True, "lead_d": 35.0, "lead_v": 88 * KPH, "v_ego": 90 * KPH}


def make(boost=0, right_first=True):
  ao = AutoOvertake()
  ao.set_params(True, 5, 5, boost, 3, 0, right_first)
  return ao


def lane_two(**kw):
  """Motorway, lane 2 of 3 as the lane lines show it (no lane data), nobody around."""
  values = {
    "now": 0.0, "active": True, "v_cruise_kph": 100.0, "highway": True, "left_line_raw": 10, "right_line_raw": 10,
    "left_lane_prob": 0.9, "right_lane_prob": 0.9, "right_lane_width": (3.4, 3.7), "left_bsd": False, "right_bsd": False,
    "left_line_m": 1.75, "right_line_m": 1.75, "lines_sure": True, "radar_ok": True, "side_radar": True, "bsd_ok": True,
    "left_rear_d": 24.9, "right_rear_d": 24.9, **FREE_ROAD,
  }
  values.update(kw)
  return OvertakeInput(**values)


def run(ao, inp, seconds):
  boosts, out = [], None
  for _ in range(int(round(seconds / DT))):
    inp = replace(inp, now=inp.now + DT)
    out = ao.update(inp)
    if out.boost_kph is not None:
      boosts.append(out.boost_kph)
  return out, boosts, inp


def drive(ao, metres=3100.0, **kw):
  """Drive on in lane 2 without a slower lead, past other cars in lane 3."""
  _, _, inp = run(ao, lane_two(**kw), metres / (100 * KPH) - 10.0)
  _, _, inp = run(ao, replace(inp, right_leads=((60.0, -5.0),)), 6.0)
  _, _, inp = run(ao, replace(inp, right_leads=()), 4.0)
  return inp


def cross(ao, inp, side, seconds=3.0):
  """The lane change itself: the car centre moves over the line, the model then relabels the lines."""
  frames = int(seconds / DT)
  inp = replace(inp, lc_state=LC_STARTING, lc_dir=side)
  out = None
  for i in range(1, frames + 1):
    moved = 3.5 * i / frames
    near, far = (1.75 - moved, 1.75 + moved) if moved < 1.75 else (5.25 - moved, moved - 1.75)
    left, right = (near, far) if side == "left" else (far, near)
    out, _, inp = run(ao, replace(inp, left_line_m=left, right_line_m=right), DT)
  out, _, inp = run(ao, replace(inp, lc_state=LC_FINISHING), 1.0)
  return out, replace(inp, lc_state=LC_OFF, lc_dir="none")


def moved_right(ao):
  """Now in lane 3 of 3 with a free road; the car we went past is far behind."""
  out, _, inp = run(ao, replace(drive(ao), **SLOW_LEAD), 5.2)
  assert out.lane == "RIGHT" and ao.state == MOVE_RIGHT
  out, inp = cross(ao, inp, "right")
  assert out.lane == "NONE" and ao.state == IDLE
  return replace(inp, right_line_raw=11, right_lane_prob=0.2, right_lane_width=(), **FREE_ROAD)


def test_free_right_lane_takes_one_change_and_no_return():
  ao = make(boost=10)
  inp = moved_right(ao)
  assert ao.ended_reason == "오른쪽차로유지"
  seen = set()
  for _ in range(60):
    out, boosts, inp = run(ao, inp, 1.0)
    seen.add(out.lane)
    assert boosts == []  # no boost either
  assert seen == {"NONE"} and ao.state == IDLE


BLOCKED = {
  "slow car": {"right_cars": ((90.0, 0.0),)},
  "slow car far ahead": {"right_cars": ((160.0, -2.0),)},
  "car close ahead, however fast": {"right_cars": ((30.0, 8.0),)},
  "blind spot": {"right_bsd": True},
  "car behind": {"right_rear_d": 18.0},
}


@pytest.mark.parametrize("traffic", BLOCKED.values(), ids=BLOCKED.keys())
def test_occupied_right_lane_passes_on_the_left_as_before(traffic):
  ao = make()
  out, _, _ = run(ao, replace(drive(ao), **SLOW_LEAD, **traffic), 5.2)
  assert out.lane == "LEFT" and ao.state == CHANGE_LEFT


@pytest.mark.parametrize("traffic", BLOCKED.values(), ids=BLOCKED.keys())
def test_both_sides_occupied_keeps_the_lane_and_names_both(traffic):
  ao = make()
  out, _, _ = run(ao, replace(drive(ao), **SLOW_LEAD, **traffic, left_bsd=True), 20.0)
  assert out.lane == "NONE" and ao.block_reason.startswith("왼쪽BSD·오른쪽")


NO_LANE = {
  "switched off in the settings": ({}, {}, False),
  "leftmost lane or a two-lane road": ({"left_line_raw": 21}, {}, True),
  "solid line": ({}, {"right_line_raw": 11}, True),
  "outer line not seen": ({}, {"right_lane_prob": 0.3}, True),
  "lane narrows ahead": ({}, {"right_lane_width": (1.9, 3.6)}, True),
  "lane widens into an exit": ({}, {"right_lane_width": (3.5, 5.4)}, True),
  "lane data: two lanes": ({"lane": 2, "lane_count": 2}, {}, True),
  "lane data: rightmost lane": ({"lane": 3, "lane_count": 3}, {}, True),
}


@pytest.mark.parametrize("road, there, setting", NO_LANE.values(), ids=NO_LANE.keys())
def test_never_right_without_a_proper_lane_there(road, there, setting):
  ao = make(right_first=setting)
  out, _, _ = run(ao, replace(drive(ao, **road), **SLOW_LEAD, **there), 5.2)
  assert out.lane == ("NONE" if "left_line_raw" in road else "LEFT")


def test_exit_or_merging_lane_that_began_a_moment_ago_does_not_count():
  # First a solid line beside a lane, or lane 2 of 2 with nothing to the right: then the new lane is not one of the road's.
  for prob, metres, lane in ((0.9, 1300.0, "LEFT"), (0.9, 1800.0, "RIGHT"), (0.2, 3300.0, "LEFT"), (0.2, 5800.0, "LEFT"), (0.2, 6300.0, "RIGHT")):
    ao = make()
    inp = drive(ao, 1000.0, right_line_raw=11, right_lane_prob=prob)
    _, _, inp = run(ao, replace(inp, right_line_raw=10, right_lane_prob=0.9, right_leads=((60.0, -5.0),)), metres / (100 * KPH) - 7.0)
    out, _, _ = run(ao, replace(inp, right_leads=(), **SLOW_LEAD), 7.0)
    assert out.lane == lane, (prob, metres)


def test_outer_line_missing_for_a_moment_in_a_tunnel_makes_no_new_lane():
  ao = make()
  inp = drive(ao)
  for prob, cars, seconds in ((0.9, (), 1.0), (0.3, (), 1.8), (0.9, (), 1.0), (0.3, ((20.0, -2.0),), 8.0), (0.3, (), 1.8)):
    _, _, inp = run(ao, replace(inp, right_line_raw=11, right_lane_prob=prob, right_leads=cars), seconds)
  _, _, inp = run(ao, replace(inp, right_line_raw=10, right_lane_prob=0.9), 1.0)
  assert not ao.right_lane.lanes[0].added and 300.0 < ao.right_lane.remaining < 400.0


@pytest.mark.parametrize("prob, again", ((0.9, 400.0), (0.2, 1500.0)))
def test_known_lane_counts_again_soon_after_a_solid_line(prob, again):
  """Tunnels, bridges and junctions have solid lines every few kilometres; the outer line is not always seen there."""
  ao = make()
  inp = drive(ao)
  _, _, inp = run(ao, replace(inp, right_line_raw=11, right_lane_prob=prob), 40.0)
  _, _, inp = run(ao, replace(inp, right_line_raw=10, right_lane_prob=0.9), (again - 150.0) / (100 * KPH))
  assert 100.0 < ao.right_lane.remaining < 200.0 and not ao.right_lane.in_use
  _, _, inp = run(ao, replace(inp, right_leads=((60.0, -5.0),)), 8.0)
  out, _, _ = run(ao, replace(inp, right_leads=(), **SLOW_LEAD), 5.2)
  assert out.lane == "RIGHT"


def test_known_lane_is_forgotten_after_a_long_solid_line():
  ao = make()
  inp = drive(ao)
  _, _, inp = run(ao, replace(inp, right_line_raw=11, right_lane_prob=0.2), 70.0)
  _, _, inp = run(ao, replace(inp, right_line_raw=10, right_lane_prob=0.9), 1.0)
  assert ao.right_lane.remaining > 5900.0


def test_lane_nobody_uses_may_be_closed():
  """A shoulder lane is long as well, and always empty while it is closed."""
  ao = make()
  _, _, inp = run(ao, lane_two(right_edge_m=4.0), 200.0)  # the edge of the road is right behind it
  out, _, inp = run(ao, replace(inp, **SLOW_LEAD, left_bsd=True), 5.2)
  assert out.lane == "NONE" and ao.block_reason == "왼쪽BSD·오른쪽차로미사용"
  _, _, inp = run(ao, replace(inp, right_leads=((90.0, 0.0), (40.0, -25.0))), 1.0)  # a glimpse is not enough, 0 km/h no car
  assert not ao.right_lane.in_use
  _, _, inp = run(ao, replace(inp, right_leads=((40.0, -25.0),)), 20.0)
  assert not ao.right_lane.in_use
  _, _, inp = run(ao, replace(inp, right_leads=((90.0, 0.0),)), 5.0)
  out, _, inp = run(ao, replace(inp, right_leads=()), 3.0)
  assert ao.right_lane.in_use and out.lane == "RIGHT"
  ao = make()
  inp = drive(ao)
  assert ao.right_lane.in_use
  _, _, inp = run(ao, inp, 590.0)
  assert ao.right_lane.in_use
  run(ao, inp, 12.0)
  assert not ao.right_lane.in_use


def test_reason_for_not_using_the_right_lane_yet_is_shown():
  ao = make()
  _, _, inp = run(ao, lane_two(), 250.0 / (100 * KPH))
  _, _, inp = run(ao, replace(inp, **SLOW_LEAD, left_leads=((60.0, 0.0),)), 2.0)
  assert ao.block_reason == "왼쪽차로느림·오른쪽차로확인1.2km"
  run(ao, replace(inp, left_leads=()), 2.0)
  assert ao.side == "left" and ao.right_reason.startswith("오른쪽차로확인1.")


@pytest.mark.parametrize("road, metres, lane", [
  ({"right_edge_m": 6.0}, 1600.0, "RIGHT"),            # a hard shoulder beyond it: an ordinary lane, also when it is empty
  ({"right_edge_m": 4.0}, 9000.0, "LEFT"),             # it lies where the shoulder should be
  ({}, 1700.0, "LEFT"), ({}, 2300.0, "RIGHT"),         # no clear edge: after a longer way
  ({"lane": 2, "lane_count": 3}, 1600.0, "RIGHT"),     # the map knows it
])
def test_an_empty_right_lane_comes_first(road, metres, lane):
  ao = make()
  _, _, inp = run(ao, lane_two(**road), metres / (100 * KPH))
  out, _, _ = run(ao, replace(inp, **SLOW_LEAD), 5.2)
  assert out.lane == lane


@pytest.mark.parametrize("road, lane", [
  ({"right_edge_m": 9.5}, "RIGHT"), ({"right_edge_m": 6.5}, "NONE"), ({}, "NONE"),
  ({"lane": 1, "lane_count": 3}, "RIGHT"), ({"lane": 1, "lane_count": 2, "right_edge_m": 9.5}, "NONE"),
])
def test_from_the_leftmost_lane_only_with_two_more_on_the_right(road, lane):
  ao = make()
  _, _, inp = run(ao, lane_two(left_line_raw=21, **road), 60.0)
  out, _, _ = run(ao, replace(inp, **SLOW_LEAD), 5.2)
  assert out.lane == lane


def test_a_bridge_without_a_shoulder_does_not_close_a_known_lane():
  ao = make()
  _, _, inp = run(ao, lane_two(right_edge_m=6.0), 40.0)
  _, _, inp = run(ao, replace(inp, right_edge_m=4.0), 12.0)
  assert ao.right_lane.ordinary
  _, _, inp = run(ao, replace(inp, right_edge_m=4.0), 10.0)
  assert not ao.right_lane.ordinary


def test_bus_lane_on_the_left_leaves_only_the_right():
  ao = make()
  out, _, _ = run(ao, replace(drive(ao, left_line_raw=31), **SLOW_LEAD), 5.2)
  assert out.lane == "RIGHT"


def test_known_right_lane_is_remembered_through_a_pass_on_the_left():
  ao = make()
  inp = replace(drive(ao), **SLOW_LEAD, right_cars=((90.0, 0.0),))
  out, _, inp = run(ao, inp, 5.2)
  assert out.lane == "LEFT"
  _, inp = cross(ao, inp, "left")
  assert ao.state == PASSING and ao.right_lane.remaining == 0.0  # the lane that we came from
  inp = replace(inp, **FREE_ROAD, right_cars=(), right_leads=((20.0, -3.0),))
  _, _, inp = run(ao, inp, 1.0)
  for change, seconds in (({"right_leads": ((5.0, -3.0),)}, 1.0), ({"right_leads": (), "right_bsd": True}, 5.0),
                          ({"right_bsd": False, "right_rear_d": 8.0}, 0.5), ({"right_rear_d": 24.9}, 5.5)):
    out, _, inp = run(ao, replace(inp, **change), seconds)
  assert out.lane == "RIGHT" and ao.state == CHANGE_RIGHT
  _, inp = cross(ao, inp, "right")
  assert ao.state == IDLE and ao.right_lane.remaining == 0.0 and ao.right_lane.in_use


def test_held_up_again_goes_back_left_to_the_own_lane_and_stays():
  ao = make(boost=10)
  _, _, inp = run(ao, moved_right(ao), 25.0)
  out, _, inp = run(ao, replace(inp, **SLOW_LEAD), 5.2)
  assert out.lane == "LEFT"
  out, inp = cross(ao, inp, "left")
  assert ao.state == IDLE and ao.ended_reason == "원래차로"
  out, boosts, _ = run(ao, replace(inp, **FREE_ROAD, right_line_raw=10), 60.0)
  assert out.lane == "NONE" and boosts == [] and ao.state == IDLE


@pytest.mark.parametrize("why", ["driver changed lanes", "lines were unclear", "leftmost lane after all"])
def test_a_pass_on_the_left_returns_when_the_own_lane_is_not_certain(why):
  ao = make()
  _, _, inp = run(ao, moved_right(ao), 25.0)
  if why == "driver changed lanes":
    for side in ("left", "right"):
      frames = [(1.75 - 0.06 * i, 1.75 + 0.06 * i) for i in range(29)] + [(3.4 - 0.06 * i, 0.1 + 0.06 * i) for i in range(28)]
      for near, far in frames:
        left, right = (near, far) if side == "left" else (far, near)
        _, _, inp = run(ao, replace(inp, left_line_m=left, right_line_m=right), DT)
  elif why == "lines were unclear":
    _, _, inp = run(ao, replace(inp, lines_sure=False), 3.0)
  _, _, inp = run(ao, replace(inp, lines_sure=True, left_line_m=1.75, right_line_m=1.75), 1.0)
  out, _, inp = run(ao, replace(inp, **SLOW_LEAD), 5.2)
  assert out.lane == "LEFT"
  if why == "leftmost lane after all":
    inp = replace(inp, left_line_raw=10)
    for state in (LC_STARTING, LC_FINISHING):
      if state == LC_STARTING:
        for i in range(1, 61):
          moved = 3.5 * i / 60
          left = 1.75 - moved if moved < 1.75 else 5.25 - moved
          _, _, inp = run(ao, replace(inp, lc_state=state, lc_dir="left", left_line_m=left, right_line_m=3.5 - left,
                                      left_line_raw=10 if moved < 1.75 else 21), DT)
      else:
        _, _, inp = run(ao, replace(inp, lc_state=state), 0.5)
  else:
    _, inp = cross(ao, inp, "left")
  assert ao.state == PASSING


def test_never_left_right_in_front_of_a_car_passed_on_its_right():
  ao = make()
  inp = moved_right(ao)
  for d in (30.0, 20.0, 10.0, 4.0):  # the slower car in the lane to the left, 20 km/h slower than us
    _, _, inp = run(ao, replace(inp, left_leads=((d, -20 * KPH),)), 1.0)
  for change, seconds in (({"left_leads": (), "left_bsd": True}, 2.0), ({"left_bsd": False, "left_rear_d": 8.0}, 0.5), ({"left_rear_d": 24.9}, 5.5)):
    _, _, inp = run(ao, replace(inp, **change), seconds)
  assert 40.0 < ao.passed_car.gap < 50.0
  out, _, inp = run(ao, replace(inp, **SLOW_LEAD), 0.5)  # held up at 90 km/h: it is 10 km/h slower still
  assert out.lane == "NONE" and ao.block_reason.startswith("지나온차")
  out, _, inp = run(ao, inp, 8.0)
  assert out.lane == "LEFT" and ao.passed_car.gap >= 50.0


def test_a_passed_car_as_fast_as_we_are_now_keeps_the_longer_gap():
  ao = make()
  inp = moved_right(ao)
  _, _, inp = run(ao, replace(inp, left_leads=((4.0, -10 * KPH),)), 0.5)
  _, _, inp = run(ao, replace(inp, left_leads=()), 24.0)
  assert 60.0 < ao.passed_car.gap < 75.0
  out, _, _ = run(ao, replace(inp, **{**SLOW_LEAD, "v_ego": ao.passed_car.speed - 1.0}), 5.0)
  assert out.lane == "NONE" and ao.block_reason.startswith("지나온차")


def test_passed_car_that_catches_up_again_is_left_to_the_sensors():
  ao = make()
  inp = moved_right(ao)
  _, _, inp = run(ao, replace(inp, left_leads=((4.0, -10 * KPH),)), 0.5)
  _, _, inp = run(ao, replace(inp, left_leads=()), 10.0)
  assert 25.0 < ao.passed_car.gap < 30.0
  _, _, inp = run(ao, replace(inp, v_ego=80 * KPH), 12.0)
  assert ao.passed_car.gap is None


@pytest.mark.parametrize("change, reason", [
  ({"right_rear_d": 20.0}, "오른쪽뒤차접근"), ({"right_near": ((8.0, -1.0),)}, "옆차로앞차"),
])
def test_moving_right_stops_before_the_line(change, reason):
  ao = make()
  _, _, inp = run(ao, replace(drive(ao), **SLOW_LEAD), 5.2)
  _, _, inp = run(ao, replace(inp, lc_state=LC_STARTING, lc_dir="right"), 0.5)
  out, _, inp = run(ao, replace(inp, **change), 0.2)
  assert out.lane == "ABORT"
  _, _, inp = run(ao, replace(inp, lc_state=LC_OFF, lc_dir="none"), 0.1)
  assert ao.state == IDLE and ao.ended_reason == reason
  inp = replace(inp, right_rear_d=24.9, right_near=())
  # The lane itself was fine: with the left side no choice, tried again once the car is gone.
  inp = replace(inp, left_bsd=True)
  out, _, inp = run(ao, inp, 14.0)
  assert out.lane == "NONE" and "오른쪽재시도대기" in ao.block_reason
  out, _, _ = run(ao, inp, 4.0)
  assert out.lane == "RIGHT"


def give_up(ao, inp, side):
  """The change to that side has begun to move; then a car appears there and it goes back."""
  assert ao.state == (CHANGE_LEFT if side == "left" else MOVE_RIGHT)
  _, _, inp = run(ao, replace(inp, lc_state=LC_STARTING, lc_dir=side), 0.5)
  out, _, inp = run(ao, replace(inp, **{f"{side}_near": ((8.0, -1.0),)}), 0.2)
  assert out.lane == "ABORT"
  _, _, inp = run(ao, replace(inp, lc_state=LC_OFF, lc_dir="none"), 0.1)
  assert ao.state == IDLE
  return replace(inp, **{f"{side}_near": ()})


def until(ao, inp, lane, limit):
  start = inp.now
  while inp.now - start < limit:
    out, _, inp = run(ao, inp, DT)
    if out.lane == lane:
      return inp.now - start, inp
  raise AssertionError(f"no {lane} within {limit} s: {ao.block_reason}")


def test_right_then_left_then_right_again_each_soon():
  ao = make()
  _, _, inp = run(ao, replace(drive(ao), **SLOW_LEAD), 5.2)
  inp = give_up(ao, inp, "right")
  waited, inp = until(ao, inp, "LEFT", 10.0)
  assert waited > 4.0
  inp = give_up(ao, inp, "left")
  _, inp = until(ao, replace(inp, left_leads=((60.0, -1.0),)), "RIGHT", 16.0)
  inp = give_up(ao, inp, "right")  # three in a row: leave it for a while
  out, _, _ = run(ao, inp, 50.0)
  assert out.lane == "NONE" and ao.block_reason == "재시도대기"


@pytest.mark.parametrize("first, second", [("right", "left"), ("left", "right")])
def test_other_side_after_a_change_that_was_not_admitted(first, second):
  ao = make()
  cars = {} if first == "right" else {"right_cars": ((60.0, -1.0),)}
  _, _, inp = run(ao, replace(drive(ao), **SLOW_LEAD, **cars), 5.2)
  assert ao.state == (MOVE_RIGHT if first == "right" else CHANGE_LEFT)
  _, _, inp = run(ao, replace(inp, lc_state=LC_PRE, lc_dir=first, signalling=True, blinker_on=True), 8.2)
  assert ao.state == IDLE and ao.ended_reason == "차로변경시작안됨"
  until(ao, replace(inp, lc_state=LC_OFF, lc_dir="none", signalling=False, blinker_on=False, right_cars=()), second.upper(), 10.0)


def test_side_lost_while_the_indicator_flashes_looks_at_the_other_one_at_once():
  ao = make()
  _, _, inp = run(ao, replace(drive(ao), **SLOW_LEAD, right_cars=((60.0, -1.0),)), 5.2)
  assert ao.state == CHANGE_LEFT
  _, _, inp = run(ao, replace(inp, lc_state=LC_PRE, lc_dir="left", right_cars=()), 1.0)
  _, _, inp = run(ao, replace(inp, left_bsd=True), 0.1)
  assert ao.state == IDLE
  until(ao, replace(inp, lc_state=LC_OFF, lc_dir="none"), "RIGHT", 8.0)


def test_status_does_not_speak_of_a_right_side_that_cannot_be_used():
  ao = make()
  out, _, _ = run(ao, replace(drive(ao), **SLOW_LEAD, left_leads=((60.0, -1.0),), right_line_raw=11), 6.0)
  assert out.lane == "NONE" and ao.block_reason == "왼쪽차로느림"


def test_after_the_driver_braked_neither_side_is_tried_soon():
  ao = make()
  _, _, inp = run(ao, replace(drive(ao), **SLOW_LEAD), 5.2)
  _, _, inp = run(ao, replace(inp, lc_state=LC_STARTING, lc_dir="right"), 0.5)
  _, _, inp = run(ao, replace(inp, brake_pressed=True), 0.3)
  _, _, inp = run(ao, replace(inp, lc_state=LC_OFF, lc_dir="none", brake_pressed=False), 0.1)
  out, _, _ = run(ao, inp, 50.0)
  assert out.lane == "NONE" and ao.state == IDLE


@pytest.mark.parametrize("change", [{"right_bsd": True}, {"right_rear_d": 15.0}, {"right_cars": ((20.0, 2.0),)}, {"right_lane_prob": 0.2},
                                    {"right_lane_width": (3.5, 6.0)}, {"lead_status": False}, {"left_line_raw": 10, "right_line_raw": 11}])
def test_indicator_is_withdrawn_when_the_right_lane_is_no_longer_good(change):
  ao = make()
  _, _, inp = run(ao, replace(drive(ao), **SLOW_LEAD), 5.2)
  _, _, inp = run(ao, replace(inp, lc_state=LC_PRE, lc_dir="right"), 1.0)
  assert ao.state == MOVE_RIGHT
  out, _, _ = run(ao, replace(inp, **change), 0.6)
  assert ao.state == IDLE and out.lane in WITHDRAWN


def test_change_that_never_left_the_lane_is_no_success():
  ao = make()
  _, _, inp = run(ao, replace(drive(ao), **SLOW_LEAD), 5.2)
  _, _, inp = run(ao, replace(inp, lc_state=LC_STARTING, lc_dir="right"), 3.0)
  run(ao, replace(inp, lc_state=LC_FINISHING), 0.2)
  assert ao.state == IDLE and ao.ended_reason == "차로변경취소" and ao.right_of_home == 0


def test_another_side_is_announced_for_the_whole_time_as_well():
  ao = make()
  inp = replace(drive(ao), **SLOW_LEAD)
  out, _, inp = run(ao, inp, 4.5)
  assert ao.block_reason == "" and ao.side == "right"
  out, _, inp = run(ao, replace(inp, right_cars=((60.0, 0.0),)), 1.6)
  assert out.lane == "NONE" and ao.side == "left"
  out, _, inp = run(ao, replace(inp, right_cars=()), 0.3)  # free again: the driver already looks to the left
  assert out.lane == "LEFT"


@pytest.mark.parametrize("left_kph, right_kph, side", [
  (90.0, None, "RIGHT"), (None, 90.0, "LEFT"), (90.0, 90.0, "RIGHT"), (90.0, 82.0, "LEFT"), (82.0, 90.0, "RIGHT"), (100.0, 91.0, "LEFT"), (94.0, 91.0, "RIGHT"),
])
def test_side_with_the_faster_lane_right_first_when_alike(left_kph, right_kph, side):
  ao = make()
  cars = {name: () if kph is None else ((60.0, (kph - 80) * KPH),) for name, kph in (("left_leads", left_kph), ("right_cars", right_kph))}
  held = {**SLOW_LEAD, "v_ego": 80 * KPH, "lead_v": 80 * KPH}
  out, _, _ = run(ao, replace(drive(ao), **held, **cars), 6.0)
  assert out.lane == side


@pytest.mark.parametrize("fault", [{"right_bsd": True}, {"right_cars": ((60.0, -3.0),)}, {"right_lane_prob": 0.2}])
def test_one_odd_frame_on_the_right_does_not_send_us_to_the_left(fault):
  ao = make()
  inp = replace(drive(ao), **SLOW_LEAD)
  _, _, inp = run(ao, inp, 2.5)
  _, _, inp = run(ao, replace(inp, **fault), DT)
  back = {name: getattr(replace(drive(make()), **SLOW_LEAD), name) for name in fault}
  out, _, _ = run(ao, replace(inp, **back), 7.0)
  assert out.lane == "RIGHT"


def test_right_side_that_stays_unclear_is_not_waited_for_long():
  ao = make()
  inp = replace(drive(ao), **SLOW_LEAD)
  for i in range(12):
    out, _, inp = run(ao, replace(inp, right_bsd=i % 2 == 0), 0.8)
    if out.lane == "LEFT":
      break
  assert out.lane == "LEFT"


def test_race_with_the_withdrawal_is_cancelled_and_followed():
  ao = make()
  _, _, inp = run(ao, replace(drive(ao), **SLOW_LEAD), 5.2)
  _, _, inp = run(ao, replace(inp, lc_state=LC_PRE, lc_dir="right"), 1.0)
  out, _, inp = run(ao, replace(inp, right_bsd=True), DT)
  assert ao.state == IDLE and out.lane == "ABORT"
  out, _, inp = run(ao, replace(inp, lc_state=LC_STARTING), 1.0)
  assert ao.state == MOVE_RIGHT and out.lane == "ABORT"


def test_right_lane_that_ends_ahead_is_no_choice():
  ao = make()
  out, _, _ = run(ao, replace(drive(ao), **SLOW_LEAD, right_end_m=900.0, left_bsd=True), 20.0)
  assert out.lane == "NONE" and "오른쪽차로끝900m" in ao.block_reason
  ao = make()
  out, _, _ = run(ao, replace(drive(ao), **SLOW_LEAD, right_end_m=900.0), 5.2)
  assert out.lane == "LEFT" and ao.state == CHANGE_LEFT


def test_move_right_is_withdrawn_when_the_lane_turns_out_to_end():
  ao = make()
  out, _, inp = run(ao, replace(drive(ao), **SLOW_LEAD), 5.2)
  assert out.lane == "RIGHT" and ao.state == MOVE_RIGHT
  out, _, _ = run(ao, replace(inp, lc_state=LC_PRE, lc_dir="right", right_end_m=80.0), 0.2)
  assert out.lane in WITHDRAWN and ao.state == IDLE


@pytest.mark.parametrize("exit_near", [False, True])
def test_no_return_into_a_lane_about_to_end_unless_the_route_leaves_there(exit_near):
  ao = make()
  _, _, inp = run(ao, replace(drive(ao), **SLOW_LEAD, right_bsd=True), 5.2)
  assert ao.state == CHANGE_LEFT
  out, inp = cross(ao, replace(inp, right_bsd=False), "left")
  assert ao.state == PASSING
  free = replace(inp, **FREE_ROAD, right_line_raw=10, right_leads=(), home_end_m=300.0, exit_near=exit_near)
  _, _, inp = run(ao, replace(free, right_bsd=True), 2.0)
  states = set()
  for _ in range(25):
    _, _, inp = run(ao, replace(inp, right_bsd=False), 1.0)
    states.add(ao.state)
  assert (CHANGE_RIGHT in states) == exit_near, ao.return_reason
  if not exit_near:
    assert ao.return_reason == "오른쪽차로끝300m"
    run(ao, replace(inp, home_end_m=float("inf")), 5.0)
    assert ao.state != PASSING


@pytest.mark.parametrize('trace', [{'right_bsd': True}, {'right_rear_d': 15.}, {'right_near': ((-3., -3.),)}])
def test_recent_right_trace_waits_for_clearance(trace):
  ao = make()
  clear = replace(drive(ao, metres=1700.), **SLOW_LEAD, lead_radar=True)
  out, _, inp = run(ao, replace(clear, **trace), .9)
  assert out.lane == 'NONE'
  for _ in range(100):
    out, _, inp = run(ao, replace(clear, now=inp.now), DT)
    if out.lane != 'NONE':
      break
  assert out.lane == 'RIGHT' and inp.now - clear.now >= .9 + 1.5 + 1. - DT


@pytest.mark.parametrize('road', [{'lane_count': 2}, {'lane_count': 3, 'lane': 3}])
def test_recheck_right_map_before_moving(road):
  ao = make()
  out, _, inp = run(ao, replace(drive(ao, metres=1700.), **SLOW_LEAD), 5.2)
  assert out.lane == 'RIGHT'
  out, _, _ = run(ao, replace(inp, lc_state=LC_PRE, lc_dir='right', **road), DT)
  assert out.lane in WITHDRAWN
