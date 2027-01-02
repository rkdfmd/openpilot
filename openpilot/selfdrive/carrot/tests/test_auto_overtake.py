"""AutoOvertake decision logic: start gates, sequence, aborts and set-speed restoration."""
from dataclasses import replace
from types import SimpleNamespace

import pytest

from openpilot.selfdrive.carrot.auto_overtake import (
  AutoOvertake, OvertakeInput, IDLE, CHANGE_LEFT, PASSING, CHANGE_RIGHT, REASON_NO_SLOW_LEAD,
  LC_OFF, LC_PRE, LC_STARTING, LC_FINISHING, ONCOMING_LOCKOUT_S,
)
from openpilot.selfdrive.carrot.auto_overtake_tracks import TargetCar

DT = 0.05
KPH = 1 / 3.6
WITHDRAWN = ("NONE", "ABORT")  # neither requests a change; "ABORT" also cancels one that just started


def eligible(now=0.0, **kw):
  """Motorway, lane 2 of 3, white dashed lines, slow lead holding us 10 km/h below a 100 km/h set speed."""
  values = {
    "now": now, "active": True, "v_ego": 90 * KPH, "v_cruise_kph": 100.0, "highway": True, "lane": 2, "lane_count": 3,
    "left_line_raw": 10, "right_line_raw": 10, "left_lane_prob": 0.9, "left_bsd": False, "right_bsd": False,
    "lead_status": True, "lead_d": 35.0, "lead_v": 88 * KPH, "radar_ok": True, "side_radar": True, "bsd_ok": True,
  }
  values.update(kw)
  return OvertakeInput(**values)


def make(enforcement_mode=0, boost=10, diff=5):
  ao = AutoOvertake()
  ao.set_params(True, diff, 5, boost, 3, enforcement_mode)
  return ao


def run(ao, inp, seconds):
  """Step a constant input; returns the last output and every boost command issued (0 ends it)."""
  boosts, out = [], None
  for _ in range(int(round(seconds / DT))):
    inp = replace(inp, now=inp.now + DT)
    out = ao.update(inp)
    if out.boost_kph is not None:
      boosts.append(out.boost_kph)
  return out, boosts, inp


def run_cruise(ao, inp, seconds):
  """run(), with the set speed following every boost command as cruise.py makes it."""
  boosts, out, own = [], None, inp.v_cruise_kph
  for _ in range(int(round(seconds / DT))):
    out, more, inp = run(ao, inp, DT)
    boosts += more
    if more:
      inp = replace(inp, v_cruise_kph=own + more[-1])
  return out, boosts, inp


def start_overtake(ao):
  out, _, inp = run(ao, eligible(), 5.2)
  assert out.lane == "LEFT" and ao.state == CHANGE_LEFT
  return inp


def boost(ao, inp):
  """Run until the boost command, then reflect it in the set speed as cruise.py does."""
  out, boosts, inp = run(ao, inp, 0.5)
  assert boosts == [10]
  return replace(inp, v_cruise_kph=110.0)


def fall_back(ao, inp, v_rel=-4.0, start=12.0):
  """A slower car on the right runs alongside: out of the front radar's view, into the blind spot, out behind us."""
  d = start
  while d > -16.0:
    d += v_rel * DT
    out, _, inp = run(ao, replace(inp, right_leads=((d, v_rel),) if d > 3.5 else (), right_bsd=d < -1.5), DT)
  return out, replace(inp, right_leads=(), right_bsd=False)


def complete_change(ao, inp, direction):
  for state, seconds in ((LC_PRE, 0.5), (LC_STARTING, 2.0), (LC_FINISHING, 0.3)):
    out, _, inp = run(ao, replace(inp, lc_state=state, lc_dir=direction), seconds)
  return out, replace(inp, lc_state=LC_OFF, lc_dir="none")


def test_full_overtake_boosts_returns_and_restores():
  ao = make()
  inp = start_overtake(ao)
  out, inp = complete_change(ao, inp, "left")
  assert ao.state == PASSING and out.lane == "NONE"

  # Boost once, at least 0.5 s after releasing the lane request.
  inp = boost(ao, replace(inp, lead_status=False, right_leads=((30.0, -3.0),)))

  # The passed car runs alongside (right BSD on), then falls behind.
  out, inp = fall_back(ao, inp)
  assert ao.state == PASSING and out.lane == "NONE"
  out, _, inp = run(ao, inp, 2.8)
  assert out.lane == "NONE"  # return delay 3 s
  out, _, inp = run(ao, inp, 0.4)
  assert ao.state == CHANGE_RIGHT and out.lane == "RIGHT"

  out, inp = complete_change(ao, inp, "right")
  assert ao.state == IDLE and out.lane == "NONE"
  out, boosts, inp = run(ao, inp, 1.0)
  assert boosts == [0]


def test_yellow_blue_solid_or_unknown_left_line_never_starts():
  for raw in (20, 21, 25, 30, 35, 11, 14, 1, 0, -1):
    ao = make()
    out, _, _ = run(ao, eligible(left_line_raw=raw), 10.0)
    assert out.lane == "NONE" and ao.state == IDLE, raw


def test_white_and_inner_dashed_lines_start():
  for raw in (10, 15):
    ao = make()
    out, _, _ = run(ao, eligible(left_line_raw=raw), 5.2)
    assert out.lane == "LEFT", raw


def test_known_leftmost_lane_never_starts():
  for lane, count in ((1, 3), (1, 2), (1, 1)):
    ao = make()
    out, _, _ = run(ao, eligible(lane=lane, lane_count=count), 10.0)
    assert out.lane == "NONE", (lane, count)


def test_without_lane_data_the_white_dashed_left_line_decides():
  for lane, count in ((0, 0), (2, 0), (3, 2), (2, 15)):  # missing or invalid lane data
    ao = make()
    out, _, _ = run(ao, eligible(lane=lane, lane_count=count), 5.2)
    assert out.lane == "LEFT", (lane, count)
  ao = make()
  out, _, _ = run(ao, eligible(lane=0, lane_count=0, left_line_raw=21), 10.0)  # yellow centre line
  assert out.lane == "NONE"


def test_requires_motorway_speed_and_slow_lead():
  cases = (
    {"highway": False}, {"v_ego": 55 * KPH, "lead_v": 50 * KPH}, {"lead_status": False},
    {"v_ego": 97 * KPH}, {"lead_d": 150.0}, {"exit_near": True}, {"left_bsd": True},
    {"blinker_on": True}, {"active": False}, {"radar_ok": False}, {"left_lane_prob": 0.2},
    {"left_leads": ((60.0, -2.0),)},  # left lane equally slow ahead
    {"left_leads": ((80.0, 1.0),)},   # faster than the lead, but still well below the set speed
    {"left_leads": ((28.0, 1.5),)},   # about one second ahead
    {"left_leads": ((30.0, 8.0),)},   # faster than us, but there is no room behind it yet
    {"bsd_ok": False},                # no fresh blind-spot message
    {"side_radar": False},            # nothing could show a car in the left lane
    {"left_leads": ((10.0, 5.0),)},   # too close in the left lane
  )
  for kw in cases:
    ao = make()
    out, _, _ = run(ao, eligible(**kw), 10.0)
    assert out.lane == "NONE", kw


@pytest.mark.parametrize("other_kph, side", [(82.0, None), (86.0, None), (90.0, "LEFT"), (105.0, "LEFT")])
def test_next_lane_only_has_to_be_clearly_faster_than_the_car_ahead(other_kph, side):
  """The driver: set 100, held up at 80, and the cars in the next lane drive 90: that is worth it."""
  ao = make()
  inp = eligible(v_ego=80 * KPH, lead_v=80 * KPH, lead_d=35.0, left_leads=((60.0, (other_kph - 80) * KPH),))
  out, _, _ = run(ao, inp, 6.0)
  assert out.lane == (side or "NONE")
  if side is None:
    assert ao.block_reason == "왼쪽차로느림"


def test_speed_between_two_limits_does_not_switch_the_indicator_off():
  ao = make()
  inp = eligible(v_ego=80 * KPH, lead_v=80 * KPH, lead_d=35.0, left_leads=((60.0, 9 * KPH),))
  _, _, inp = run(ao, inp, 5.2)
  _, _, inp = run(ao, replace(inp, lc_state=LC_PRE, lc_dir="left"), 0.5)
  out, _, inp = run(ao, replace(inp, left_leads=((55.0, 6 * KPH),)), 0.5)
  assert out.lane == "LEFT"
  out, _, _ = run(ao, replace(inp, left_leads=((55.0, 3 * KPH),)), 0.5)
  assert out.lane != "LEFT"


def test_condition_must_hold_for_the_whole_sustain_time():
  ao = make()
  out, _, inp = run(ao, eligible(), 4.0)
  out, _, inp = run(ao, replace(inp, lead_status=False), 0.6)
  out, _, inp = run(ao, replace(inp, lead_status=True), 4.5)
  assert out.lane == "NONE"
  out, _, inp = run(ao, inp, 0.7)
  assert out.lane == "LEFT"


def test_oncoming_traffic_on_the_left_locks_out():
  ao = make()
  # A car approaching at 100 km/h absolute in the left lane.
  out, _, inp = run(ao, eligible(left_leads=((80.0, -(90 + 100) * KPH),)), 1.0)
  assert out.lane == "NONE"
  out, _, inp = run(ao, replace(inp, left_leads=()), ONCOMING_LOCKOUT_S - 5.0)
  assert out.lane == "NONE"
  out, _, inp = run(ao, inp, 10.5)
  assert out.lane == "LEFT"


def test_enforcement_modes():
  ao = make(enforcement_mode=0)
  out, _, _ = run(ao, eligible(enforcement=True), 10.0)
  assert out.lane == "NONE"

  for mode, expected in ((1, []), (2, [10])):
    ao = make(enforcement_mode=mode)
    out, _, inp = run(ao, eligible(enforcement=True), 5.2)
    assert out.lane == "LEFT", mode
    out, inp = complete_change(ao, inp, "left")
    out, boosts, inp = run(ao, inp, 1.0)
    assert boosts == expected, mode


def test_entering_enforcement_zone_drops_the_boost():
  ao = make(enforcement_mode=0)
  inp = start_overtake(ao)
  out, inp = complete_change(ao, inp, "left")
  inp = boost(ao, replace(inp, lead_status=False))
  out, boosts, inp = run(ao, replace(inp, enforcement=True), 1.5)
  assert boosts == [0] and ao.state == PASSING


def test_cancelled_left_change_aborts_without_boost():
  ao = make()
  inp = start_overtake(ao)
  out, _, inp = run(ao, replace(inp, lc_state=LC_STARTING, lc_dir="left"), 1.0)
  out, boosts, inp = run(ao, replace(inp, lc_state=LC_OFF, lc_dir="none"), 1.0)
  assert ao.state == IDLE and out.lane == "NONE" and boosts == []
  out, _, inp = run(ao, inp, 30.0)
  assert out.lane == "NONE"  # abort cooldown


def test_request_cancelled_before_start_and_start_timeout():
  ao = make()
  inp = start_overtake(ao)
  out, _, inp = run(ao, replace(inp, lc_state=LC_PRE, lc_dir="left"), 0.5)
  out, _, inp = run(ao, replace(inp, lc_state=LC_OFF, lc_dir="none"), 0.2)
  assert ao.state == IDLE and out.lane in WITHDRAWN

  ao = make()
  inp = start_overtake(ao)
  out, _, inp = run(ao, replace(inp, lc_state=LC_PRE, lc_dir="left"), 7.5)
  assert out.lane == "LEFT"
  out, _, inp = run(ao, inp, 1.0)
  assert ao.state == IDLE and out.lane == "NONE"


def test_left_line_turning_yellow_before_start_aborts():
  ao = make()
  inp = start_overtake(ao)
  out, _, inp = run(ao, replace(inp, lc_state=LC_PRE, lc_dir="left", left_line_raw=21), 0.35)
  assert ao.state == IDLE and out.lane in WITHDRAWN


def test_driver_brake_while_passing_restores_set_speed():
  ao = make()
  inp = start_overtake(ao)
  out, inp = complete_change(ao, inp, "left")
  inp = boost(ao, replace(inp, lead_status=False))
  inp = replace(inp, brake_pressed=True, active=False)
  out, boosts, inp = run(ao, inp, 1.5)
  assert ao.state == PASSING and boosts == [0] and ao.return_reason == "브레이크"
  out, _, _ = run(ao, inp, 9.0)
  assert ao.state == IDLE and ao.ended_reason


def test_driver_set_speed_is_the_one_to_come_back_to():
  """The raised speed is no measure for the traffic on the right; one that the driver lowers counts at once."""
  ao = make()
  inp = start_overtake(ao)
  out, inp = complete_change(ao, inp, "left")
  inp = boost(ao, replace(inp, lead_status=False, right_leads=((50.0, 5.0),)))
  out, _, inp = run(ao, inp, 0.1)
  assert ao.own_kph == ao.reference_kph == 100.0
  out, _, inp = run(ao, replace(inp, v_cruise_kph=120.0), 0.1)  # an accelerator tap: the boost stays on top of 110
  assert ao.own_kph == 110.0
  out, _, inp = run(ao, replace(inp, v_cruise_kph=90.0), 0.1)
  assert ao.own_kph == 90.0
  # ended exactly once, whatever the driver did: cruise.py knows whether there is anything to restore
  out, boosts, inp = run(ao, replace(inp, active=False), 11.0)
  assert ao.state == IDLE and boosts == [0]


def test_no_automatic_return_over_solid_line_however_long():
  ao = make()
  inp = start_overtake(ao)
  out, inp = complete_change(ao, inp, "left")
  inp = boost(ao, replace(inp, lead_status=False, right_line_raw=11))
  out, _, inp = run(ao, replace(inp, right_bsd=True), 2.0)
  out, boosts, inp = run(ao, replace(inp, right_bsd=False), 40.0)
  assert ao.state == PASSING and ao.return_reason == "오른쪽차선11"
  out, boosts, inp = run(ao, inp, 80.0)
  assert boosts[-1:] == [0]  # the raised set speed ends after two minutes, the return is never forgotten
  inp = replace(inp, v_cruise_kph=100.0)
  out, boosts, inp = run(ao, inp, 300.0)
  assert ao.state == PASSING and out.lane == "NONE" and boosts == [] and ao.return_reason == "오른쪽차선11"
  out, _, _ = run(ao, replace(inp, right_line_raw=10), 2.5)
  assert out.lane == "RIGHT"


def test_radar_track_alongside_counts_as_passed():
  ao = make(boost=0)
  inp = start_overtake(ao)
  out, inp = complete_change(ao, inp, "left")
  inp = replace(inp, lead_status=False)
  for d in (30.0, 20.0, 10.0, 6.0):
    out, _, inp = run(ao, replace(inp, right_leads=((d, -3.0),)), 0.5)
  assert ao.state == PASSING
  # The blind-spot sensor may never report a car that we overtake: it is behind us only once we had the time to pass it.
  out, _, inp = run(ao, replace(inp, right_leads=()), 7.0)
  assert ao.state == PASSING and ao.return_reason == "오른쪽옆차확인"
  out, _, inp = run(ao, inp, 3.5)
  assert ao.state == CHANGE_RIGHT and out.lane == "RIGHT"


@pytest.mark.parametrize("speed,reports", [(-0.3, 0.0), (0.0, 0.0), (0.3, 0.0), (-3.0, 4.0)])
def test_no_return_next_to_a_car_that_no_sensor_shows(speed, reports):
  """It is lost by the front radar and never reaches the blind spot: it drives beside our front half at our speed."""
  ao, inp = in_left_lane()
  ao.beside["right"].reports_mps = reports  # the blind-spot sensor of this car does report cars that we overtake this fast
  _, _, inp = run(ao, replace(inp, right_leads=((4.0, speed),)), 1.0)
  out, _, inp = run(ao, replace(inp, right_leads=()), 29.0)
  assert ao.state == PASSING and out.lane == "NONE" and ao.return_reason == "오른쪽옆차확인"
  out, _, _ = run(ao, replace(inp, right_bsd=True), 5.0)  # it falls back at last
  assert ao.return_reason == "오른쪽BSD"
  out, _, _ = run(ao, replace(inp, right_rear_d=8.0), 0.1)
  assert not ao.beside["right"].hidden and out.lane == "NONE"


@pytest.mark.parametrize("side", ["left", "right"])
def test_no_start_next_to_a_car_that_no_sensor_shows(side):
  ao = make()
  _, _, inp = run(ao, eligible(**{f"{side}_leads": ((5.0, 0.2),)}), 3.0)
  _, _, inp = run(ao, replace(inp, left_leads=(), right_leads=()), 4.0 if side == "right" else 15.0)
  if side == "left":
    assert ao.state == IDLE and ao.block_reason == "왼쪽옆차확인"
    out, _, _ = run(ao, replace(inp, left_leads=((9.0, 5.0),)), 0.1)
    assert ao.block_reason == "왼쪽차량" and out.lane == "NONE"  # there it is
  else:
    assert ao.beside["right"].hidden and ao.state == CHANGE_LEFT  # only the side we move to matters


def test_request_is_withdrawn_while_signalling_when_a_car_beside_us_goes_out_of_view():
  ao = make()
  inp = replace(start_overtake(ao), lc_state=LC_PRE, lc_dir="left")
  _, _, inp = run(ao, inp, 1.0)
  assert ao.lane == "LEFT"
  ao.beside["left"]._hide(inp.now, 2.0, inp.v_ego)
  out, _, _ = run(ao, inp, 0.1)
  assert out.lane in WITHDRAWN and ao.state == IDLE


def test_slow_car_ahead_on_the_right_holds_the_return():
  ao = make(boost=0)
  inp = start_overtake(ao)
  out, inp = complete_change(ao, inp, "left")
  inp = replace(inp, lead_status=False)
  out, _, inp = run(ao, replace(inp, right_bsd=True), 1.0)
  out, _, inp = run(ao, replace(inp, right_bsd=False, right_leads=((35.0, -4.0),)), 10.0)
  assert ao.state == PASSING and out.lane == "NONE"


def test_disabling_mid_maneuver_releases_the_request():
  ao = make()
  inp = start_overtake(ao)
  ao.set_params(False, 5, 5, 10, 3, 0)
  out = ao.update(replace(inp, now=inp.now + DT))
  assert ao.state == IDLE and out.lane in WITHDRAWN


def test_foreign_command_slot_write_aborts():
  ao = make()
  inp = start_overtake(ao)
  out, _, inp = run(ao, replace(inp, slot_owned=False, slot_quiet=False), 0.1)
  assert ao.state == IDLE and out.lane == "NONE"


def test_a_control_dropout_ends_the_boost_after_a_second():
  ao = make()
  inp = start_overtake(ao)
  out, inp = complete_change(ao, inp, "left")
  inp = boost(ao, replace(inp, lead_status=False))
  out, boosts, inp = run(ao, replace(inp, active=False), 0.8)
  assert boosts == []
  out, boosts, inp = run(ao, inp, 1.0)
  assert ao.state == PASSING and boosts == [0]


def test_a_lead_at_the_speed_limit_does_not_hold_us_up():
  """Section control at 90 km/h, set speed 110: there is nothing to gain behind a car that drives 88."""
  ao = make()
  inp = eligible(v_cruise_kph=110.0, limit_kph=90.0, v_ego=85 * KPH, lead_v=88 * KPH)
  out, _, inp = run(ao, inp, 20.0)
  assert ao.state == IDLE and out.lane == "NONE" and ao.block_reason == REASON_NO_SLOW_LEAD
  out, _, inp = run(ao, replace(inp, v_ego=75 * KPH, lead_v=74 * KPH), 5.2)  # one that is slower than the limit does
  assert ao.state == CHANGE_LEFT and out.lane == "LEFT"


def test_the_displayed_set_speed_is_not_the_real_speed():
  """A car that shows 4 % too much drives 105.6 at a set speed of 110: a lead at 104 does not hold it up."""
  for ratio, v, lead_v, expected in ((0.96, 104.0, 104.0, IDLE), (0.96, 101.0, 101.0, CHANGE_LEFT), (1.0, 104.0, 104.0, CHANGE_LEFT),
                                     (1.0, 105.4, 105.4, CHANGE_LEFT), (1.0, 106.0, 106.0, IDLE)):  # shows 105, 106
    ao = make()
    run(ao, eligible(v_cruise_kph=110.0, speed_ratio=ratio, v_ego=v * KPH, lead_v=lead_v * KPH), 5.2)
    assert ao.state == expected, (ratio, lead_v)


def test_a_car_on_the_right_as_fast_as_we_drive_does_not_hold_the_return():
  """Set speed 100 with a 4 % display offset is 96 km/h: a car there at 96 is no slower car still to be passed."""
  for ratio, state in ((1.0, PASSING), (0.96, CHANGE_RIGHT)):
    ao = make(boost=0)
    inp = start_overtake(ao)
    out, inp = complete_change(ao, inp, "left")
    inp = replace(inp, lead_status=False, speed_ratio=ratio, v_ego=96 * KPH, right_leads=((35.0, 0.0),))
    out, _, inp = run(ao, inp, 12.0)
    assert ao.state == state, ratio


def test_cars_at_the_speed_limit_on_the_right_do_not_hold_the_return():
  """They cannot be left behind while the limit lasts, so waiting for that kept the car in the passing lane."""
  for limit_kph, state in ((200.0, PASSING), (90.0, CHANGE_RIGHT)):
    ao = make(boost=0)
    inp = start_overtake(ao)
    out, inp = complete_change(ao, inp, "left")
    inp = replace(inp, lead_status=False, limit_kph=limit_kph, v_ego=89 * KPH, right_leads=((35.0, 0.0),))
    out, _, inp = run(ao, inp, 9.0)
    assert ao.state == PASSING and ao.return_reason == "느린차35m"  # a curve slows only us, and is over soon
    out, _, inp = run(ao, inp, 9.0)
    assert ao.state == state, limit_kph


def lane_requests(ao, inp, phases):
  """Run (state, direction, seconds, overrides) phases and record every change of the held lane request."""
  seen = []
  for lc_state, lc_dir, seconds, overrides in phases:
    inp = replace(inp, lc_state=lc_state, lc_dir=lc_dir, **overrides)
    for _ in range(int(round(seconds / DT))):
      inp = replace(inp, now=inp.now + DT)
      lane = ao.update(inp).lane
      if not seen or seen[-1] != lane:
        seen.append(lane)
  return seen, inp


def test_lane_three_passes_in_lane_two_and_returns_to_lane_three():
  for lane, count in ((3, 3), (0, 0)):  # with and without stock-navi lane data
    ao = make(boost=0)
    passing = {"lead_status": False}
    seen, inp = lane_requests(ao, eligible(lane=lane, lane_count=count), [
      (LC_OFF, "none", 5.2, {}),
      (LC_PRE, "left", 0.5, {}), (LC_STARTING, "left", 2.0, {}), (LC_FINISHING, "left", 1.0, {}),
      # now in lane 2: the passed car appears ahead right, runs alongside (BSD) and falls behind
      (LC_OFF, "none", 1.0, {**passing, "lane": lane and 2, "right_leads": ((25.0, -3.0),)}),
      (LC_OFF, "none", 1.0, {"right_leads": ((4.0, -3.0),)}),
      (LC_OFF, "none", 5.5, {"right_leads": (), "right_bsd": True}),
      (LC_OFF, "none", 3.2, {"right_bsd": False}),
      (LC_PRE, "right", 0.5, {}), (LC_STARTING, "right", 2.0, {}), (LC_FINISHING, "right", 1.0, {}),
      (LC_OFF, "none", 30.0, {"lane": lane and 3}),
    ])
    # Exactly one lane left, then exactly one lane right; never a second change either way.
    assert seen == ["NONE", "LEFT", "NONE", "RIGHT", "NONE"], (lane, seen)
    assert ao.state == IDLE


def test_held_request_is_released_while_the_change_is_still_finishing():
  ao = make()
  inp = start_overtake(ao)
  out, _, inp = run(ao, replace(inp, lc_state=LC_STARTING, lc_dir="left"), 2.0)
  assert out.lane == "LEFT"
  out = ao.update(replace(inp, now=inp.now + DT, lc_state=LC_FINISHING, lc_dir="left"))
  # Released on the first finishing frame, so DesireHelper's 0.2 s hold ends long before
  # finishing completes (~1 s) and cannot chain a second lane change.
  assert out.lane == "NONE" and ao.state == PASSING


def test_return_cancelled_by_blind_spot_waits_and_tries_again():
  ao = make()
  inp = start_overtake(ao)
  out, inp = complete_change(ao, inp, "left")
  inp = boost(ao, replace(inp, lead_status=False))
  _, inp = fall_back(ao, inp)
  out, _, inp = run(ao, inp, 3.2)
  assert ao.state == CHANGE_RIGHT
  out, _, inp = run(ao, replace(inp, lc_state=LC_STARTING, lc_dir="right"), 0.5)
  # DesireHelper cancels the return when the right blind spot lights before the crossing.
  out, boosts, inp = run(ao, replace(inp, lc_state=LC_OFF, lc_dir="none", right_bsd=True), 1.5)
  assert ao.state == PASSING and out.lane == "NONE" and boosts == [0]  # restore at the first cancellation
  out, boosts, inp = run(ao, replace(inp, right_bsd=False, v_cruise_kph=100.), 8.0)
  assert not boosts
  assert out.lane == "NONE" and ao.return_reason.startswith("재시도")
  out, _, inp = run(ao, inp, 3.0)
  assert out.lane == "RIGHT"
  # The driver steers against the return: the pass ends.
  out, _, inp = run(ao, replace(inp, lc_state=LC_STARTING, lc_dir="right"), 0.5)
  out, boosts, inp = run(ao, replace(inp, lc_state=LC_OFF, lc_dir="none", steering_pressed=True), 1.5)
  assert ao.state == IDLE and not boosts  # no second boost to undo


def test_left_request_is_withdrawn_while_signalling_when_a_car_appears():
  for change in ({"left_bsd": True}, {"left_leads": ((30.0, 0.0),)}):
    ao = make()
    inp = replace(start_overtake(ao), lc_state=LC_PRE, lc_dir="left")
    out, _, inp = run(ao, inp, 1.0)
    assert out.lane == "LEFT"
    out, _, inp = run(ao, replace(inp, **change), 0.1)
    assert out.lane in WITHDRAWN and ao.state == IDLE
    # No abort penalty: once clear, a new pass needs only the usual hold time.
    clear = replace(inp, left_bsd=False, left_leads=(), lc_state=LC_OFF, lc_dir="none")
    out, _, _ = run(ao, clear, 5.3)
    assert out.lane == "LEFT"


def test_return_waits_again_when_the_right_lane_closes_while_signalling():
  ao = make(boost=0)
  inp = start_overtake(ao)
  _, inp = complete_change(ao, inp, "left")
  _, inp = fall_back(ao, replace(inp, lead_status=False))
  out, _, inp = run(ao, inp, 3.3)
  assert out.lane == "RIGHT" and ao.state == CHANGE_RIGHT
  out, _, inp = run(ao, replace(inp, lc_state=LC_PRE, lc_dir="right"), 1.0)
  assert out.lane == "RIGHT"
  out, _, inp = run(ao, replace(inp, right_bsd=True), 0.1)
  assert out.lane in WITHDRAWN and ao.state == PASSING
  out, _, inp = run(ao, replace(inp, right_bsd=False, lc_state=LC_OFF, lc_dir="none"), 3.9)
  assert out.lane == "RIGHT"


def test_unlit_indicator_ends_the_attempt_and_is_named():
  for lamp, reason in ((False, "깜빡이안켜짐"), (True, "왼쪽재시도대기")):
    ao = make()
    inp = replace(start_overtake(ao), lc_state=LC_PRE, lc_dir="left", signalling=True, blinker_on=lamp)
    out, _, inp = run(ao, inp, 8.3)
    assert out.lane in WITHDRAWN and ao.state == IDLE
    run(ao, replace(inp, lc_state=LC_OFF, lc_dir="none", signalling=False, blinker_on=False), 0.2)
    assert ao.block_reason == reason


def test_green_status_starts_one_second_after_a_solid_line():
  ao = make()
  out, _, inp = run(ao, eligible(left_line_raw=11), 8.0)
  assert out.lane == "NONE" and ao.block_reason == "왼쪽실선"
  inp, frames = replace(inp, left_line_raw=10), 0
  while ao.lane == "NONE":
    out, _, inp = run(ao, inp, DT)
    assert ao.lane == "LEFT" or ao.block_reason == ""  # green until it starts
    frames += 1
  assert 0.95 <= frames * DT <= 1.2


def test_green_status_is_not_shown_while_the_lead_time_is_counting():
  ao = make()
  _, _, inp = run(ao, eligible(), 2.0)
  assert ao.block_reason.startswith("앞차확인")
  _, _, inp = run(ao, replace(inp, lead_status=False), 0.6)
  out, _, _ = run(ao, replace(inp, lead_status=True), 2.8)  # a lost lead counts again from zero
  assert out.lane == "NONE" and ao.block_reason == "앞차확인2초"


def drive_up(ao, lead_kph, v_kph=107.0, distance=200.0, until=("LEFT",), **kw):
  """Close in on a slower car with a free lane on the left. Returns its distance at the request, None: never requested."""
  inp = eligible(v_ego=v_kph * KPH, v_cruise_kph=110.0, speed_ratio=0.97, lead_v=lead_kph * KPH, lead_radar=True, lead_d=distance)
  inp = replace(inp, **kw)
  while distance > 5.0:
    distance -= (v_kph - lead_kph) * KPH * DT
    out, _, inp = run(ao, replace(inp, lead_d=distance), DT)
    if out.lane in until:
      return distance
  return None


@pytest.mark.parametrize("lead_kph,nearest,farthest", [(94.0, 185.0, 195.0), (85.0, 180.0, 195.0), (70.0, 175.0, 195.0)])
def test_clearly_slower_car_is_passed_from_far_away(lead_kph, nearest, farthest):
  """The driver: start right after the radar sees a slower car, from as far as it reaches."""
  assert nearest < drive_up(make(), lead_kph) < farthest


def test_four_kmh_slower_is_enough_and_less_is_not():
  def slower(shown_kph, **kw):  # the speeds of the cluster, 3 % above the real ones
    return drive_up(make(diff=4, **kw), shown_kph * 0.97, v_kph=97.0, v_cruise_kph=100.0)
  assert slower(96.0) is not None
  assert slower(98.0) is None
  assert slower(90.0, boost=10) > 150.0 > slower(90.0, boost=0) > 60.0  # without extra speed it takes too long from afar


@pytest.mark.parametrize("lead_kph,kw", [
  (103.0, {}),                      # only slightly slower: wait until it really holds us up
  (94.0, {"lead_radar": False}),    # the speed of a car that only the camera sees is a guess at this distance
  (94.0, {"v_cruise_kph": 100.0}),  # 97 km/h at that set speed: nothing to gain
  (94.0, {"limit_kph": 100.0}),
  (30.0, {}),                       # a jam or an obstacle
  (85.0, {"left_leads": ((30.0, 2.0),)}),
  (85.0, {"exit_near": True}),
])
def test_no_early_pass(lead_kph, kw):
  assert drive_up(make(), lead_kph, **kw) is None


def test_early_pass_waits_until_the_gap_matters():
  """Hardly closing in, or far beyond the range: the passing lane is not for driving along."""
  ao = make(boost=0)
  inp = eligible(v_ego=104 * KPH, v_cruise_kph=110.0, lead_v=104 * KPH, lead_d=120.0, lead_radar=True)
  out, _, _ = run(ao, inp, 10.0)
  assert out.lane == "NONE" and ao.block_reason == "느린앞차없음"
  out, _, _ = run(ao, replace(inp, v_ego=110 * KPH, lead_v=70 * KPH, lead_d=198.0), 10.0)
  assert out.lane == "NONE" and ao.block_reason == "느린앞차없음"


@pytest.mark.parametrize("closing_kph,wait", [(18.0, 45.0), (0.0, 20.0)])
def test_a_far_target_is_waited_for_while_we_come_up_to_it(closing_kph, wait):
  ao = make()
  ao.pass_start, ao.v_ego, ao.side_range = 0.0, 110 * KPH, 45.0
  ao.target = SimpleNamespace(gap=90.0, speed=(110 - closing_kph) * KPH)
  assert ao._target_beyond(wait - 1.0) and not ao._target_beyond(wait + 1.0)
  ao.target.gap = 20.0  # the radar of the next lane must show it here
  assert not ao._target_beyond(5.0)


def test_short_dropouts_of_a_far_car_do_not_start_the_check_again():
  ao = make()
  inp = eligible(v_ego=107 * KPH, v_cruise_kph=110.0, lead_v=90 * KPH, lead_d=120.0, lead_radar=True)
  for _ in range(5):
    _, _, inp = run(ao, inp, 0.7)
    out, _, inp = run(ao, replace(inp, lead_status=False, lead_d=0.0), 0.3)
    inp = replace(inp, lead_status=True, lead_d=118.0)
  out, _, inp = run(ao, inp, 0.2)
  assert out.lane == "LEFT" and ao.target.gap > 100.0
  _, _, inp = run(ao, replace(inp, lead_status=False), 0.4)
  assert ao.state == CHANGE_LEFT
  out, _, _ = run(ao, inp, 0.3)
  assert ao.state == IDLE and out.lane == "ABORT"


@pytest.mark.parametrize("lead_kph,wait", [(90.0, 10.0), (97.0, 10.0)])
def test_next_clearly_slower_car_is_passed_sooner_after_a_return(lead_kph, wait):
  ao = make(boost=0)
  _, inp = complete_change(ao, start_overtake(ao), "left")
  _, inp = fall_back(ao, replace(inp, lead_status=False))
  out, _, inp = run(ao, inp, 4.0)
  assert out.lane == "RIGHT"
  _, inp = complete_change(ao, inp, "right")
  assert ao.state == IDLE and ao.last_event == "returned"
  inp = replace(inp, v_cruise_kph=110.0, v_ego=100 * KPH, lead_status=True, lead_v=lead_kph * KPH, lead_d=40.0, lead_radar=True)
  out, _, inp = run(ao, inp, wait - 1.0)
  assert out.lane == "NONE" and ao.block_reason == "재시도대기"
  out, _, inp = run(ao, inp, 4.0)
  assert out.lane == "LEFT"


def in_left_lane(**kw):
  """Passing, with nothing recorded about the slower car yet."""
  ao = make(boost=0)
  inp = start_overtake(ao)
  _, inp = complete_change(ao, replace(inp, **kw), "left")
  assert ao.state == PASSING
  return ao, replace(inp, lead_status=False)


def test_returns_when_the_slower_car_leaves_for_an_exit():
  ao, inp = in_left_lane()
  out, _, inp = run(ao, replace(inp, right_leads=((35.0, -0.5),)), 3.0)
  assert out.lane == "NONE" and ao.return_reason == "느린차35m"
  out, _, inp = run(ao, replace(inp, right_leads=()), 3.8)  # it may only be hidden: wait 4 s
  assert out.lane == "NONE" and ao.return_reason == "옆차확인1초"
  out, _, inp = run(ao, inp, 2.4)
  assert out.lane == "RIGHT" and ao.state == CHANGE_RIGHT


def test_returns_when_the_slower_car_left_during_our_lane_change():
  ao, inp = in_left_lane(left_leads=((110.0, 3.0),))  # side radar works on this car
  out, _, inp = run(ao, inp, 5.0)
  assert out.lane == "NONE"
  out, _, _ = run(ao, inp, 3.3)
  assert out.lane == "RIGHT"


def test_empty_right_lane_means_nothing_without_side_radar_or_with_a_car_ahead():
  ao, inp = in_left_lane()
  ao.side_radar_seen, inp = False, replace(inp, side_radar=False)
  out, _, _ = run(ao, inp, 30.0)
  assert ao.state == PASSING and out.lane == "NONE"
  ao, inp = in_left_lane()
  out, _, _ = run(ao, replace(inp, right_leads=((35.0, -0.5),)), 30.0)
  assert ao.state == PASSING and out.lane == "NONE"
  ao, inp = in_left_lane()
  _, _, inp = run(ao, replace(inp, right_leads=((35.0, -0.5),)), 1.0)
  out, _, _ = run(ao, replace(inp, right_leads=(), radar_ok=False), 30.0)
  assert ao.state == PASSING and out.lane == "NONE"


def test_return_starts_one_second_after_a_solid_right_line():
  ao, inp = in_left_lane(right_line_raw=11)
  _, inp = fall_back(ao, inp)
  out, _, inp = run(ao, inp, 1.0)
  assert ao.return_reason == "오른쪽차선11"
  out, _, inp = run(ao, inp, 4.0)
  assert out.lane == "NONE"
  out, _, inp = run(ao, replace(inp, right_line_raw=10), 0.1)
  assert out.lane == "NONE" and ao.return_reason == ""  # green
  out, _, inp = run(ao, inp, 0.7)
  assert out.lane == "NONE"
  out, _, _ = run(ao, inp, 0.4)
  assert out.lane == "RIGHT"


def test_busy_right_lane_at_the_set_speed_does_not_hold_the_return():
  ao, inp = in_left_lane()
  _, _, inp = run(ao, replace(inp, right_leads=((35.0, -0.5),)), 1.0)
  # the slow car took the exit; the next one 50 m ahead drives at the original set speed, we are boosted to 110
  out, _, _ = run(ao, replace(inp, v_ego=110 * KPH, right_leads=((50.0, -10 * KPH),)), 6.2)
  assert out.lane == "RIGHT"


def test_unaccepted_return_is_tried_again():
  ao, inp = in_left_lane()
  _, inp = fall_back(ao, inp)
  out, _, inp = run(ao, inp, 3.2)
  assert out.lane == "RIGHT"
  lanes = []
  for _ in range(int(14 / DT)):
    out, _, inp = run(ao, inp, DT)
    lanes.append(out.lane)
  assert "NONE" in lanes and lanes[-1] == "RIGHT" and ao.state == CHANGE_RIGHT


@pytest.mark.parametrize("change", [
  {"active": False},                               # one unreadable or invalid input
  {"brake_pressed": True, "active": False},
  {"lc_state": LC_PRE, "lc_dir": "none"},          # our own left lamp is still lit after the change
])
def test_short_interruption_while_passing_still_returns(change):
  ao, inp = in_left_lane(right_leads=((35.0, -3.0),))
  _, _, inp = run(ao, inp, 1.0)
  _, _, inp = run(ao, replace(inp, right_leads=(), **change), 1.0)  # the slower car vanishes at the same time
  assert ao.state == PASSING and ao.return_reason
  out, _, _ = run(ao, replace(inp, active=True, brake_pressed=False, lc_state=LC_OFF, lc_dir="none"), 6.3)
  assert out.lane == "RIGHT"


def test_interruption_during_the_left_change_keeps_the_pass():
  ao = make(boost=0)
  inp = start_overtake(ao)
  _, _, inp = run(ao, replace(inp, lc_state=LC_STARTING, lc_dir="left"), 1.0)
  out, _, inp = run(ao, replace(inp, active=False, slot_owned=False), 0.2)
  assert ao.state == CHANGE_LEFT and out.lane == "NONE"
  _, _, inp = run(ao, replace(inp, active=True, lc_state=LC_FINISHING), 0.2)
  assert ao.state == PASSING


def test_driver_lane_change_ends_the_pass_and_is_named():
  ao, inp = in_left_lane()
  _, _, inp = run(ao, replace(inp, lc_state=LC_STARTING, lc_dir="right"), 0.1)
  assert ao.state == IDLE and ao.ended_reason == "운전자차로변경" and inp.now < ao.ended_until


def test_car_behind_on_the_left_cancels_the_indicator_before_moving():
  ao = make()
  inp = replace(start_overtake(ao), left_rear_d=24.9, lc_state=LC_PRE, lc_dir="left", signalling=True)
  out, _, inp = run(ao, inp, 1.0)
  assert out.lane == "LEFT"
  out, _, inp = run(ao, replace(inp, left_rear_d=12.0), 0.1)
  assert out.lane == "ABORT" and ao.state == IDLE
  out, _, inp = run(ao, replace(inp, lc_state=LC_OFF, lc_dir="none", signalling=False), 10.0)
  assert out.lane == "NONE" and ao.block_reason == "왼쪽뒤차"
  out, _, _ = run(ao, replace(inp, left_rear_d=0.0), 3.7)
  assert out.lane == "LEFT"


def test_close_rear_distance_blocks_even_without_a_previous_clear_sample():
  ao = make()
  out, _, _ = run(ao, eligible(left_rear_d=3.2), 5.2)
  assert out.lane == "NONE"


def test_slow_car_appearing_in_the_left_lane_stops_the_signalling_pass():
  ao = make()
  inp = replace(start_overtake(ao), lc_state=LC_PRE, lc_dir="left", signalling=True)
  out, _, _ = run(ao, replace(inp, left_leads=((70.0, -1.0),)), 0.1)
  assert out.lane in WITHDRAWN and ao.state == IDLE


def test_left_radar_dropout_does_not_open_the_lane():
  ao = make()
  inp = eligible()
  for _ in range(20):  # the slow car on the left is lost for a second again and again
    out, _, inp = run(ao, replace(inp, left_leads=((50.0, -1.0),)), 0.5)
    assert out.lane == "NONE"
    out, _, inp = run(ao, replace(inp, left_leads=()), 1.0)
    assert out.lane == "NONE"


def test_car_close_ahead_or_braking_aborts_a_moving_change():
  for change in ({"left_near": ((22.0, -5.0),)}, {"left_near": ((0.0, 6.0),)}, {"brake_pressed": True, "active": False}):
    ao = make()
    inp = replace(start_overtake(ao), lc_state=LC_STARTING, lc_dir="left")
    out, _, inp = run(ao, inp, 0.5)
    assert out.lane == "LEFT"
    out, _, inp = run(ao, replace(inp, **change), 0.1)
    assert out.lane == "ABORT"
    out, _, _ = run(ao, replace(inp, lc_state=LC_OFF, lc_dir="none"), 0.1)
    assert out.lane in WITHDRAWN and ao.state == IDLE and ao.ended_reason


def test_fast_car_from_behind_uses_the_whole_sensor_range():
  ao = make()
  run(ao, eligible(left_rear_d=24.9), 1.0)
  out, _, inp = run(ao, eligible(left_rear_d=23.0), 10.0)
  assert out.lane == "NONE" and ao.block_reason == "왼쪽뒤차"
  out, _, _ = run(ao, replace(inp, left_rear_d=24.9), 3.7)  # 24.9 is the "nothing there" value
  assert out.lane == "LEFT"


def test_car_coming_from_behind_aborts_a_moving_change():
  ao = make()
  run(ao, eligible(left_rear_d=24.9), 0.1)
  inp = replace(start_overtake(ao), left_rear_d=24.9, lc_state=LC_STARTING, lc_dir="left")
  out, _, inp = run(ao, inp, 0.5)
  assert out.lane == "LEFT"
  out, _, inp = run(ao, replace(inp, left_rear_d=22.0), 0.3)
  assert out.lane == "ABORT"
  out, _, _ = run(ao, replace(inp, lc_state=LC_OFF, lc_dir="none"), 0.1)
  assert out.lane in WITHDRAWN and ao.ended_reason == "왼쪽뒤차접근"


def moving_left(ao=None):
  ao = ao or make()
  _, _, inp = run(ao, replace(start_overtake(ao), lc_state=LC_STARTING, lc_dir="left"), 0.5)
  return ao, inp


def test_signalling_ends_when_the_view_is_lost_or_nothing_is_left_to_pass():
  for change, held in (({"radar_ok": False}, 0), ({"bsd_ok": False}, 0), ({"lead_status": False}, 0.4), ({"lead_v": 105 * KPH}, 0.4)):
    ao = make()
    inp = replace(start_overtake(ao), lc_state=LC_PRE, lc_dir="left", signalling=True)
    if held:  # a lead flickering for a moment does not matter
      out, _, _ = run(ao, replace(inp, **change), held)
      assert out.lane == "LEFT"
      inp = replace(inp, now=inp.now + held)
    out, _, inp = run(ao, replace(inp, **change), 0.2)
    assert out.lane == "ABORT" and ao.state == IDLE
    out, _, _ = run(ao, replace(inp, lc_state=LC_OFF, lc_dir="none"), 0.6)
    assert out.lane == "NONE" and ao.state == IDLE


def test_oncoming_or_switching_off_during_the_move_asks_to_go_back():
  ao, inp = moving_left()
  out, _, inp = run(ao, replace(inp, left_leads=((60.0, -(90 + 100) * KPH),)), 0.25)
  assert out.lane == "ABORT" and ao.state == CHANGE_LEFT
  run(ao, replace(inp, lc_state=LC_OFF, lc_dir="none"), 0.1)
  assert ao.ended_reason == "마주오는차"
  ao, inp = moving_left()
  ao.switched_on = False
  out, _, _ = run(ao, inp, 0.2)
  assert out.lane == "ABORT" and ao.state == IDLE


def test_a_foreign_command_is_not_overwritten_by_the_withdrawal():
  ao = make()
  inp = start_overtake(ao)
  out, _, _ = run(ao, replace(inp, slot_owned=False, slot_quiet=False), 0.1)
  assert out.lane == "NONE" and ao.state == IDLE


def test_return_waits_until_the_passed_car_is_far_enough_behind():
  ao, inp = in_left_lane()
  _, _, inp = run(ao, replace(inp, right_bsd=True, right_rear_d=24.9), 1.0)
  out, _, inp = run(ao, replace(inp, right_bsd=False, right_rear_d=9.0), 6.0)
  assert out.lane == "NONE" and ao.return_reason == "오른쪽뒤차"
  out, _, inp = run(ao, replace(inp, right_rear_d=16.0), 2.2)
  assert out.lane == "NONE"  # the full clear interval starts after the near-field veto
  out, _, inp = run(ao, inp, 1.)
  assert out.lane == "RIGHT"
  out, _, back = run(ao, replace(inp, right_rear_d=11.0), 0.3)  # closing again while signalling
  assert out.lane == "ABORT" and ao.state == PASSING
  out, _, back = run(ao, replace(back, right_rear_d=16.0), 3.5)
  assert out.lane == "RIGHT" and ao.state == CHANGE_RIGHT
  out, _, back = run(ao, replace(back, lc_state=LC_STARTING, lc_dir="right"), 0.3)
  out, _, _ = run(ao, replace(back, right_rear_d=8.0), 0.1)
  assert out.lane == "ABORT"


def slow_left_lane(**kw):
  """In lane 1 behind a car that is slower than the set speed as well; there is no lane to the left."""
  ao = make()
  _, inp = complete_change(ao, start_overtake(ao), "left")
  inp = boost(ao, replace(inp, right_leads=((35.0, 0.0),)))
  return ao, replace(inp, lead_status=True, lead_d=35.0, lead_v=90 * KPH, left_line_raw=21, lane=1, **kw)


def test_slow_left_lane_never_becomes_a_wait_for_another_pass():
  ao, inp = slow_left_lane(right_leads=((10.0, 0.0),))  # the car in the right lane stays beside us
  for _ in range(40):
    out, _, inp = run(ao, inp, 10.0)
    assert ao.state == PASSING and out.lane == "NONE" and ao.return_reason == "오른쪽차량"


def test_slow_left_lane_returns_behind_the_slower_car_when_there_is_room():
  ao, inp = slow_left_lane(right_leads=((35.0, 0.0),))
  out, _, inp = run(ao, inp, 4.0)
  assert out.lane == "NONE" and ao.return_reason == "느린차35m"
  out, _, inp = run(ao, inp, 3.5)
  assert out.lane == "RIGHT" and ao.state == CHANGE_RIGHT
  _, inp = complete_change(ao, inp, "right")
  assert ao.state == IDLE


def test_slow_left_lane_keeps_passing_while_it_gains_on_the_right_lane():
  ao, inp = slow_left_lane(right_leads=((35.0, -3.0),))
  out, _, inp = run(ao, inp, 30.0)
  assert ao.state == PASSING and out.lane == "NONE" and ao.return_reason == "느린차35m"


def test_leaving_the_motorway_ends_a_waiting_pass():
  ao, inp = slow_left_lane(right_leads=((10.0, 0.0),))
  _, _, inp = run(ao, replace(inp, highway=False), 59.0)  # a navigation dropout, for example in a tunnel
  assert ao.state == PASSING
  run(ao, inp, 2.0)
  assert ao.state == IDLE and ao.ended_reason == "도로조건변경"


def test_leftmost_lane_is_named():
  for kw in ({"left_line_raw": 21, "lane": 1}, {"left_line_raw": 10, "lane": 1}):
    ao = make()
    run(ao, eligible(**kw), 6.0)
    assert ao.block_reason == "1차로"


CENTRE = {"left_line_m": 1.75, "right_line_m": 1.75, "lines_sure": True}


def cross(ao, inp, direction, seconds=1.0):
  """Drive from one lane centre to the next; the model relabels the lines when the car centre crosses."""
  steps = int(seconds / DT)
  for i in range(1, steps + 1):
    near = 1.75 - 3.5 * i / steps
    near, far = (near, 3.5 - near) if near >= 0 else (near + 3.5, -near)
    left, right = (near, far) if direction == "left" else (far, near)
    out, _, inp = run(ao, replace(inp, left_line_m=left, right_line_m=right), DT)
  return out, inp


def passing_with_lines(right_leads=((10.0, -5.0),)):
  """Without right_leads the slower car is out of the front radar's view; at this speed it is behind us 5 s later."""
  ao = make(boost=0)
  out, _, inp = run(ao, eligible(**CENTRE), 5.2)
  assert out.lane == "LEFT"
  _, _, inp = run(ao, replace(inp, lc_state=LC_PRE, lc_dir="left"), 2.0)
  _, inp = cross(ao, replace(inp, lc_state=LC_STARTING), "left")
  ao.target.start(inp.now, right_leads[0][0], inp.v_ego + right_leads[0][1])  # we have come this close meanwhile
  _, _, inp = run(ao, replace(inp, lc_state=LC_FINISHING, lead_status=False, right_leads=right_leads), 1.0)
  assert ao.state == PASSING and ao.position.shift == -1
  return ao, replace(inp, lc_state=LC_OFF, lc_dir="none")


def test_change_that_never_left_the_lane_is_not_a_pass():
  """A return from the home lane would move one lane too far to the right."""
  ao = make(boost=0)
  _, _, inp = run(ao, eligible(**CENTRE), 5.2)
  _, _, inp = run(ao, replace(inp, lc_state=LC_STARTING, lc_dir="left"), 0.6)
  _, _, inp = run(ao, replace(inp, lc_state=LC_FINISHING), 1.0)
  assert ao.state == PASSING
  out, _, _ = run(ao, replace(inp, lc_state=LC_OFF, lc_dir="none"), 2.5)
  assert ao.state == IDLE and out.lane != "RIGHT" and ao.ended_reason == "차로변경취소"


def test_return_that_never_left_the_lane_is_repeated():
  ao, inp = passing_with_lines()
  out, _, inp = run(ao, replace(inp, right_leads=(), lane=1), 9.0)
  assert out.lane == "RIGHT"
  _, _, inp = run(ao, replace(inp, lc_state=LC_STARTING, lc_dir="right"), 0.6)
  _, _, inp = run(ao, replace(inp, lc_state=LC_FINISHING), 1.0)
  out, _, inp = run(ao, replace(inp, lc_state=LC_OFF, lc_dir="none"), 1.0)
  assert ao.state == PASSING and out.lane != "RIGHT"
  out, _, inp = run(ao, inp, 12.0)
  assert out.lane == "RIGHT"
  _, inp = cross(ao, replace(inp, lc_state=LC_STARTING, lc_dir="right"), "right")
  run(ao, replace(inp, lc_state=LC_FINISHING), 0.1)
  assert ao.state == IDLE and ao.last_event == "returned"


@pytest.mark.parametrize("signalling", [False, True])
def test_steering_back_by_hand_ends_the_pass_without_another_change(signalling):
  ao, inp = passing_with_lines()
  if signalling:
    out, _, inp = run(ao, replace(inp, right_leads=()), 9.0)
    assert out.lane == "RIGHT"
    inp = replace(inp, lc_state=LC_PRE, lc_dir="right")
  _, inp = cross(ao, inp, "right")
  out, _, inp = run(ao, replace(inp, right_leads=()), 0.6)
  assert ao.state == IDLE and out.lane in WITHDRAWN and ao.ended_reason == "운전자차로변경"


def test_left_change_cancelled_at_the_line_follows_where_the_car_ends():
  for crosses in (True, False):
    ao = make(boost=0)
    _, _, inp = run(ao, eligible(**CENTRE), 5.2)
    _, _, inp = run(ao, replace(inp, lc_state=LC_STARTING, lc_dir="left", left_line_m=0.3, right_line_m=3.2), 1.0)
    _, _, inp = run(ao, replace(inp, lc_state=LC_OFF, lc_dir="none", left_bsd=True), 0.2)
    assert ao.state == IDLE
    if crosses:
      inp = replace(inp, left_line_m=3.2, right_line_m=0.3)
    _, _, inp = run(ao, replace(inp, left_bsd=False), 0.2)
    assert ao.state == (PASSING if crosses else IDLE)
    if crosses:  # and drifts back into its own lane
      run(ao, replace(inp, left_line_m=0.3, right_line_m=3.2), 0.6)
      assert ao.state == IDLE and ao.ended_reason == "차로변경취소"


def test_brake_tap_or_foreign_command_while_signalling_the_return_is_not_forgotten():
  for change in ({"brake_pressed": True, "active": False}, {"slot_owned": False, "slot_quiet": False}):
    ao, inp = passing_with_lines()
    out, _, inp = run(ao, replace(inp, right_leads=()), 9.0)
    assert out.lane == "RIGHT"
    out, _, _ = run(ao, replace(inp, lc_state=LC_PRE, lc_dir="right", **change), 0.3)
    assert ao.state == PASSING and out.lane in WITHDRAWN
    out, _, _ = run(ao, replace(inp, now=inp.now + 0.3), 6.0)
    assert out.lane == "RIGHT"


def test_change_starting_in_the_moment_of_the_withdrawal_is_cancelled_and_followed():
  ao = make(boost=0)
  _, _, inp = run(ao, eligible(), 5.2)
  _, _, inp = run(ao, replace(inp, lc_state=LC_PRE, lc_dir="left"), 1.0)
  out, _, inp = run(ao, replace(inp, left_bsd=True), DT)
  assert ao.state == IDLE and out.lane == "ABORT"
  out, _, inp = run(ao, replace(inp, lc_state=LC_STARTING), 1.0)
  assert ao.state == CHANGE_LEFT and out.lane == "ABORT"  # longer than the usual 0.5 s
  run(ao, replace(inp, lc_state=LC_FINISHING), 0.1)
  assert ao.state == PASSING  # too late to cancel: we are in the left lane and still have to return


def test_radar_dropout_is_no_evidence_for_the_return():
  ao, inp = passing_with_lines()
  _, _, inp = run(ao, inp, 1.0)
  out, _, inp = run(ao, replace(inp, right_leads=(), radar_ok=False), 20.0)
  assert out.lane == "NONE" and not ao.passed and ao.return_reason == "레이더정보없음"


def test_lower_set_speed_of_the_driver_counts_for_the_return():
  ao, inp = passing_with_lines(right_leads=((35.0, 0.0),))  # 90 km/h there, set speed 100
  out, _, inp = run(ao, inp, 10.0)
  assert out.lane == "NONE" and ao.return_reason == "느린차35m"
  out, _, _ = run(ao, replace(inp, v_cruise_kph=90.0), 8.0)
  assert out.lane == "RIGHT"


def test_unclear_lane_lines_start_nothing():
  ao = make()
  out, _, _ = run(ao, eligible(**{**CENTRE, "lines_sure": False}), 10.0)
  assert out.lane == "NONE" and ao.block_reason == "차선인식"


def test_line_labels_jumping_back_and_forth_at_the_crossing_count_once():
  from openpilot.selfdrive.carrot.auto_overtake_lane import LanePosition
  for flicker in ([], [0.1], [0.1, 3.4, 0.1], [1.9]):  # left line distance on extra frames right at the crossing
    pos, now = LanePosition(), 0.0
    path = [1.75 - 0.06 * i for i in range(29)] + [3.4, *flicker] + [3.4 - 0.06 * i for i in range(29)]  # 1.2 m/s
    for left in path:
      now += DT
      pos.update(now, left, 3.5 - left, True)
    assert pos.shift == -1, flicker


def test_quick_swerve_counts_as_one_lane():
  ao, inp = passing_with_lines()
  _, inp = cross(ao, inp, "right", seconds=0.8)
  assert ao.position.shift == 0


def test_opposite_carriageway_beside_the_passing_lane_is_no_oncoming_car():
  ao, inp = passing_with_lines()
  opposite = ((60.0, -(90 + 100) * KPH),)
  _, _, inp = run(ao, replace(inp, left_leads=opposite), 3.0)
  assert ao.oncoming_until == 0.0
  out, _, _ = run(ao, replace(inp, right_leads=()), 9.0)
  assert out.lane == "RIGHT"


def test_radar_ghost_of_an_oncoming_car_starts_and_blocks_nothing():
  ao, inp = passing_with_lines(right_leads=((45., -5.),))
  ghost = replace(inp, lead_status=True, lead_d=50.0, lead_v=-20.0, right_leads=())
  out, _, inp = run(ao, ghost, 2 * DT)
  assert out.lane == "NONE" and ao.oncoming_until == 0.0
  out, _, _ = run(ao, ghost, 0.5)
  assert out.lane == "RIGHT_NOW"  # a real one stays in view
  ao = make()
  _, _, inp = run(ao, eligible(left_leads=((60.0, -(90 + 100) * KPH),)), 2 * DT)
  out, _, _ = run(ao, replace(inp, left_leads=()), 7.0)
  assert out.lane == "LEFT"


def approach(ao, inp, distance, v_rel, seconds):
  """The next car on the right comes nearer; also returns the reasons shown on the way."""
  reasons = []
  for _ in range(int(round(seconds / DT))):
    distance += v_rel * DT
    out, _, inp = run(ao, replace(inp, right_leads=((distance, v_rel),)), DT)
    reasons.append(ao.return_reason if ao.state == PASSING else ao.state)
  return out, inp, reasons


@pytest.mark.parametrize("distance,v_rel,returns", [
  (70.0, -15 * KPH, True),   # room to settle behind it: return, whatever its speed
  (45.0, -15 * KPH, False),  # we would have to brake: pass it as well
  (45.0, -5 * KPH, True),    # hardly slower than we are
  (90.0, -30 * KPH, False),
])
def test_next_slower_car_on_the_right_holds_the_return_only_without_room_behind_it(distance, v_rel, returns):
  ao, inp = passing_with_lines()
  _, inp = fall_back(ao, inp, v_rel=-5.0, start=10.0)
  out, inp, reasons = approach(ao, inp, distance, v_rel, 4.0)
  if returns:
    assert out.lane == "RIGHT" and not any(reason.startswith("느린차") for reason in reasons)
  else:
    assert out.lane == "NONE" and reasons[-1].startswith("느린차")


def test_exit_comes_before_a_relaxed_gap():
  ao, inp = passing_with_lines()
  _, inp = fall_back(ao, inp, v_rel=-5.0, start=10.0)
  out, _, inp = run(ao, replace(inp, right_leads=((50.0, -15 * KPH),)), 10.0)
  assert ao.passed and out.lane == "NONE" and ao.return_reason == "느린차50m"
  out, _, inp = run(ao, replace(inp, exit_near=True), 4.0)
  assert out.lane == "RIGHT"


@pytest.mark.parametrize("v_rel", [-10 * KPH, -15 * KPH, -20 * KPH])
def test_announced_return_is_not_taken_back_for_a_slower_car_coming_into_view(v_rel):
  """The driver saw "return ready", then "slow car" again and again, and the car stayed in the passing lane."""
  ao, inp = passing_with_lines()
  out, _, inp = run(ao, replace(inp, right_leads=()), 5.2)
  while ao.return_reason != "":
    out, _, inp = run(ao, inp, DT)
  seen = 100.0
  out, inp, reasons = approach(ao, inp, seen, v_rel, 2.1)
  assert out.lane == "RIGHT" and set(reasons) <= {"", CHANGE_RIGHT}
  out, inp, reasons = approach(ao, replace(inp, lc_state=LC_PRE, lc_dir="right"), seen + 2.1 * v_rel, v_rel, 2.3)
  assert out.lane == "RIGHT" and set(reasons) == {CHANGE_RIGHT}
  out, inp, _ = approach(ao, replace(inp, lc_state=LC_STARTING), seen + 4.4 * v_rel, v_rel, 2.0)
  assert out.lane == "RIGHT"


def test_raised_set_speed_ends_early_when_the_gap_behind_the_next_car_needs_it():
  for distance, ends in ((68.0, True), (110.0, False)):
    ao = make()
    _, inp = complete_change(ao, start_overtake(ao), "left")
    inp = boost(ao, replace(inp, lead_status=False, right_leads=((12.0, -3.0),)))
    _, inp = fall_back(ao, replace(inp, v_ego=110 * KPH))
    boosts, reasons, v_ego, d = [], [], 110 * KPH, distance
    for _ in range(int(6.0 / DT)):
      raised = not boosts
      v_ego = max(100 * KPH, v_ego - (0.0 if raised else 0.8 * DT))
      d += (90 * KPH - v_ego) * DT
      out, command, inp = run(ao, replace(inp, v_ego=v_ego, right_leads=((d, 90 * KPH - v_ego),)), DT)
      boosts += command
      inp = replace(inp, v_cruise_kph=110.0 if raised else 100.0)
      reasons.append(ao.return_reason)
      if out.lane == "RIGHT":
        break
    assert out.lane == "RIGHT" and boosts == ([0] if ends else []), distance
    first = reasons.index("")
    assert set(reasons[first:]) == {""}  # carState shows the end of the raised set speed a moment later


def test_target_is_told_apart_from_a_car_at_the_same_distance_by_its_speed():
  target, now, d = TargetCar(), 10.0, 50.0
  target.start(now, d, 24.0)
  for _ in range(20):
    now, d = now + DT, d - 6.0 * DT
    target.update(now, 30.0, ((d + 0.5, -1.0), (d + 2.0, -6.0)))
    assert target.ahead(now, 100.0) == d + 2.0
  now += DT
  target.update(now, 30.0, ((d + 2.0, -1.0),))
  assert target.ahead(now, 200.0) is None


def test_target_that_left_the_lane_is_not_replaced_by_the_next_slower_car():
  """It took an exit. The next slower car is far ahead: return, instead of following it in the passing lane."""
  ao, inp = in_left_lane()
  out, _, inp = run(ao, replace(inp, right_leads=((35.0, -3.0), (95.0, -3.0))), 2.0)
  assert ao.return_reason == "느린차35m"
  out, inp, reasons = approach(ao, inp, 89.0, -3.0, 3.8)
  assert out.lane == "NONE" and reasons[-1].startswith("옆차확인")
  out, inp, _ = approach(ao, inp, 77.6, -3.0, 2.5)
  assert out.lane == "RIGHT"


def test_another_car_in_the_blind_spot_is_not_the_one_to_pass():
  """The car that followed us stays behind in the lane we left. The slower one is still ahead."""
  ao, inp = in_left_lane()
  _, _, inp = run(ao, replace(inp, right_leads=((35.0, -1.0),), right_bsd=True), 1.0)
  out, _, inp = run(ao, replace(inp, right_bsd=False), 10.0)
  assert out.lane == "NONE" and not ao.passed and ao.return_reason == "느린차35m"


@pytest.mark.parametrize("moving", [False, True])
def test_car_catching_up_on_the_right_holds_or_cancels_the_return(moving):
  ao, inp = passing_with_lines()
  _, _, inp = run(ao, replace(inp, right_rear_d=24.9), 0.1)
  _, _, inp = run(ao, replace(inp, right_leads=()), 2.0)
  _, _, inp = run(ao, replace(inp, right_rear_d=8.0), 0.2)  # the passed car
  _, _, inp = run(ao, replace(inp, right_rear_d=24.9), 5.0 if not moving else 6.0)
  if moving:
    _, _, inp = run(ao, replace(inp, lc_state=LC_STARTING, lc_dir="right"), 0.5)
  for i in range(8):  # 8 m/s faster than us
    out, _, inp = run(ao, replace(inp, right_rear_d=round(24.4 - 0.4 * i, 1)), DT)
  assert out.lane in WITHDRAWN
  if not moving:
    assert ao.state == PASSING and ao.return_reason == "오른쪽뒤차"


def test_passed_car_falling_back_does_not_hold_the_return():
  ao, inp = passing_with_lines()
  _, _, inp = run(ao, replace(inp, right_rear_d=24.9), 0.1)
  _, _, inp = run(ao, replace(inp, right_leads=()), 2.0)
  for i in range(60):
    out, _, inp = run(ao, replace(inp, right_rear_d=round(min(24.9, 8.0 + 0.15 * i), 1)), DT)
    if out.lane == "RIGHT":
      break
  assert out.lane == "RIGHT" and 13.0 <= inp.right_rear_d < 16.0  # not the whole return delay on top


def test_a_car_that_stays_close_behind_gets_the_whole_return_delay():
  ao, inp = passing_with_lines()
  _, _, inp = run(ao, replace(inp, right_rear_d=24.9), 0.1)
  _, _, inp = run(ao, replace(inp, right_leads=()), 2.0)
  _, _, inp = run(ao, replace(inp, right_rear_d=10.0), 0.3)
  times = []
  for i in range(400):  # 0.4 m/s slower than us
    out, _, inp = run(ao, replace(inp, right_rear_d=round(10.0 + 0.02 * i, 2)), DT)
    if out.lane == "RIGHT":
      times.append(i * DT)
      break
    assert not ao.falling_back.sure
  assert times and inp.right_rear_d >= 15.0


def test_no_pull_out_far_below_the_set_speed():
  """Traffic on the left would arrive too fast for a rear radar that sees 25 m."""
  for v, lane in ((62, "NONE"), (75, "LEFT")):
    ao = make()
    out, _, inp = run(ao, eligible(v_cruise_kph=110.0, v_ego=v * KPH, lead_v=(v - 2) * KPH), 5.2)
    assert out.lane == lane and (lane == "LEFT" or ao.block_reason == "속도차큼")
  out, _, _ = run(ao, replace(inp, v_ego=62 * KPH, lead_v=60 * KPH, lc_state=LC_PRE, lc_dir="left"), 0.1)
  assert out.lane in WITHDRAWN and ao.state == IDLE  # the lead brakes hard while the indicator is flashing
