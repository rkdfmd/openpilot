"""The car's camera jumps between white and yellow on a dashed line: one steady text, no attempt lost."""
from dataclasses import replace

import pytest

from openpilot.selfdrive.carrot.auto_overtake import CHANGE_LEFT, IDLE, LC_PRE
from openpilot.selfdrive.carrot.auto_overtake_line import UNCLEAR, LineColour
from openpilot.selfdrive.carrot.tests.test_auto_overtake import DT, eligible, fall_back, make, run, start_overtake, complete_change

CAR = ((60.0, 5.0),)  # ahead in the next lane, drives our way


def play(ao, inp, pattern, seconds, other=21, **kw):
  """pattern: (white frames, other frames) in turn. Returns the texts in order without repetition."""
  texts, white, period = [], pattern[0], sum(pattern)
  for i in range(int(seconds / DT)):
    out, _, inp = run(ao, replace(inp, left_line_raw=10 if i % period < white else other, **kw), DT)
    text = ao.block_reason if ao.state == IDLE else ao.state
    if not texts or texts[-1] != text:
      texts.append(text)
    if out.lane != "NONE":
      break
  return texts, inp


@pytest.mark.parametrize("pattern", [(20, 2), (40, 4), (14, 6), (6, 1)])
def test_a_mostly_white_line_with_cars_behind_it_stays_ready_and_starts(pattern):
  ao = make()
  _, _, inp = run(ao, eligible(left_leads=CAR), 2.0)
  texts, _ = play(ao, inp, pattern, 15.0)
  assert ao.state == CHANGE_LEFT
  assert not any("차로" in t or "색확인" in t for t in texts)


@pytest.mark.parametrize("pattern", [(20, 20), (10, 10), (16, 8)])
def test_without_a_car_seen_there_it_waits_with_one_steady_text(pattern):
  ao = make()
  _, _, inp = run(ao, eligible(), 2.0)
  _, inp = play(ao, inp, pattern, 3.0)
  texts, _ = play(ao, inp, pattern, 20.0)
  assert ao.state == IDLE and not any(t == "" for t in texts)


def test_a_yellow_line_with_white_frames_stays_the_end_of_the_road():
  ao = make()
  _, _, inp = run(ao, eligible(lane=1, left_line_raw=21), 6.0)
  _, inp = play(ao, inp, (2, 30), 4.0)
  texts, _ = play(ao, inp, (2, 30), 20.0)
  assert texts == ["1차로"] and ao.state == IDLE


def test_lasting_yellow_counts_at_once_and_white_again_is_used_later():
  ao = make()
  _, _, inp = run(ao, eligible(left_leads=CAR), 1.0)
  out, _, inp = run(ao, replace(inp, left_line_raw=21), 1.0)
  assert ao.block_reason == "왼쪽실선"  # dashes a moment ago: the lane is still there
  out, _, _ = run(ao, replace(inp, left_line_raw=10), 7.0)
  assert out.lane == "LEFT"


def test_one_yellow_frame_while_the_indicator_flashes_does_not_end_the_attempt():
  ao = make()
  _, _, inp = run(ao, eligible(left_leads=CAR), 5.2)
  assert ao.state == CHANGE_LEFT
  _, _, inp = run(ao, replace(inp, lc_state=LC_PRE, lc_dir="left"), 1.0)
  _, _, inp = run(ao, replace(inp, left_line_raw=21), 0.3)
  out, _, inp = run(ao, replace(inp, left_line_raw=10), 0.5)
  assert ao.state == CHANGE_LEFT and out.lane == "LEFT"
  out, _, _ = run(ao, replace(inp, left_line_raw=21), 1.0)  # really yellow
  assert ao.state == IDLE and out.lane != "LEFT"


def test_an_unclear_line_withdraws_without_the_long_pause():
  ao = make()
  inp = replace(start_overtake(ao), lc_state=LC_PRE, lc_dir="left")
  _, _, inp = run(ao, replace(inp, left_line_raw=21), 0.35)
  assert ao.state == IDLE
  out, _, _ = run(ao, replace(inp, left_line_raw=10, lc_state="off", lc_dir="none"), 8.0)
  assert out.lane == "LEFT"


def test_return_over_a_line_with_yellow_frames():
  ao = make(boost=0)
  _, inp = complete_change(ao, start_overtake(ao), "left")
  _, inp = fall_back(ao, replace(inp, lead_status=False))
  for i in range(140):
    out, _, inp = run(ao, replace(inp, right_line_raw=21 if i % 20 == 0 else 10), DT)
    assert "차선2" not in (ao.return_reason or "")
  assert out.lane == "RIGHT"


def test_other_codes_are_reported_as_they_are():
  line = LineColour()
  for i, raw in enumerate((10, 21, 11, 0, 30, 15, -1)):
    line.update(i * DT, raw, 25.0, (), False)
    assert line.code == (raw if raw not in (21, 15) else UNCLEAR)
  line.update(1.0, 10, 25.0, (), True)  # another lane: nothing remembered
  assert line.code == 10


def test_an_oncoming_car_is_no_proof_of_a_lane():
  line = LineColour()
  for i in range(60):
    line.update(i * DT, 21 if i % 10 == 0 else 10, 25.0, ((50.0, -50.0),), False)
  assert line.code == UNCLEAR


# 2026-01-02 night drives: the camera reports the same dashes as white (10) and yellow (20), nobody is in the left lane.
@pytest.mark.parametrize("pattern", [(10, 10), (10, 30), (1, 1), (15, 50), (40, 3)])
def test_dashes_in_both_colours_on_an_empty_motorway_start_the_pass(pattern):
  ao = make()
  _, _, inp = run(ao, eligible(), 1.0)
  ao = make()
  texts, _ = play(ao, inp, pattern, 15.0, other=20)
  assert ao.state == CHANGE_LEFT
  assert len([t for t in texts if "앞차확인" not in t]) <= 5, texts


def test_solid_slips_do_not_end_the_wait_but_a_solid_line_is_never_crossed():
  ao = make()
  _, _, inp = run(ao, eligible(), 3.5)
  for raw, seconds in ((20, 0.3), (21, 0.05), (10, 0.3), (11, 0.05), (20, 0.5)):
    _, _, inp = run(ao, replace(inp, left_line_raw=raw), seconds)
  out, _, inp = run(ao, replace(inp, left_line_raw=10), 1.0)
  assert out.lane == "LEFT"
  out, _, inp = run(ao, replace(inp, left_line_raw=20), 3.0)
  assert out.lane == "LEFT"  # the camera in the car calls the same dashes yellow for up to 3 s
  out, _, inp = run(ao, inp, 1.2)
  assert out.lane != "LEFT"  # longer than that is no slip: withdrawn before the crossing
  for raw in (11, 21):
    ao = make()
    _, inp = play(ao, eligible(), (10, 10), 0.8, other=20)
    out, _, _ = run(ao, replace(inp, left_line_raw=raw), 20.0)
    assert out.lane == "NONE" and ao.block_reason == "왼쪽실선"


def test_only_yellow_is_the_end_of_the_road_also_dashed():
  ao = make()
  out, _, _ = run(ao, eligible(lane=1, left_line_raw=20), 30.0)
  assert out.lane == "NONE" and ao.block_reason == "1차로"


def test_off_the_motorway_both_colours_prove_nothing():
  line = LineColour()
  for i in range(200):
    line.update(i * DT, 20 if i % 20 < 10 else 10, 25.0, (), False)
  assert line.code == UNCLEAR


def test_the_attempt_survives_every_colour_while_the_indicator_flashes():
  ao = make()
  _, inp = play(ao, eligible(), (10, 10), 10.0, other=20)
  assert ao.state == CHANGE_LEFT
  inp = replace(inp, lc_state=LC_PRE, lc_dir="left")
  for i in range(60):
    out, _, inp = run(ao, replace(inp, left_line_raw=(20, 20, 10, 20, 21 if i % 30 == 4 else 20)[i % 5]), DT)
    assert ao.state == CHANGE_LEFT and out.lane == "LEFT"


def test_lane_count_ignores_the_yellow_slips():
  line = LineColour()
  for i in range(100):
    line.update(i * DT, 20 if i % 20 < 10 else 10, 25.0, (), False, motorway=True)
  now = 99 * DT
  assert line.steady(now, 20) == 10 and line.steady(now, 11) == 11 and line.steady(now + 1.0, 20) == 20


@pytest.mark.parametrize('gap', [0, 11, 21, None])
def test_no_old_dashes_after_a_break(gap):
  line = LineColour()
  for i in range(100):
    line.update(i * DT, 10, 25., (), False, motorway=True)
  if gap is not None:
    for i in range(100, 300):
      line.update(i * DT, gap, 25., (), False, motorway=True)
  for i in range(300, 350):
    line.update(i * DT, 20, 25., (), False, motorway=True)
    assert line.code != 10


@pytest.mark.parametrize("raw", [20, 21])
@pytest.mark.parametrize("lane,count,edge", [(2, 3, 1.), (0, 0, 4.4), (0, 3, float("nan")), (1, 3, 4.4)])
def test_conflicting_yellow_waits_without_granting_a_left_change(raw, lane, count, edge):
  ao = make()
  inp = eligible(left_line_raw=raw, lane=lane, lane_count=count, lines_sure=True, left_edge_m=edge)
  for _ in range(240):
    out, _, inp = run(ao, inp, DT)
    assert out.lane == "NONE" and ao.state == IDLE
    assert ao.block_reason == "왼쪽차선색확인"


def test_white_history_does_not_open_a_pass_after_a_switch_to_yellow():
  ao = make()
  _, _, inp = run(ao, eligible(lead_status=False), 10.)
  for _ in range(240):
    out, _, inp = run(ao, replace(inp, lead_status=True, left_line_raw=20), DT)
    assert out.lane == "NONE" and ao.state == IDLE


NO_LANE = ({"lane": 0, "lane_count": 0, "lines_sure": True, "left_edge_m": 1.0},
           {"lane": 0, "lane_count": 0, "left_lane_prob": 0.1})


@pytest.mark.parametrize("road", NO_LANE)
def test_dashes_that_turn_yellow_for_good_need_other_evidence_of_a_lane(road):
  asked = 0
  for white in range(0, 60, 4):  # the change comes before, while and after the request is made
    ao = make()
    _, _, inp = run(ao, eligible(lane=0, lane_count=0, lead_status=False), 10.0)
    _, _, inp = run(ao, replace(inp, lead_status=True), white * 0.1)
    asked += ao.lane == "LEFT"
    inp = replace(inp, left_line_raw=20, **road)
    changed = inp.now
    for _ in range(200):
      out, _, inp = run(ao, inp, DT)
      assert out.lane != "LEFT" or inp.now - changed <= 0.9
  assert asked


@pytest.mark.parametrize("road", [{"lane": 2, "lane_count": 3}, {"lane": 0, "lane_count": 0, "lines_sure": True, "left_edge_m": 4.4},
                                  {"lane": 0, "lane_count": 0}])
def test_a_lane_that_is_seen_is_used_through_three_yellow_seconds(road):
  ao = make()
  _, _, inp = run(ao, eligible(**road), 6.0)
  assert ao.lane == "LEFT"
  for frame in range(60):
    # One odd frame of the model does not matter either.
    out, _, inp = run(ao, replace(inp, left_line_raw=20, left_lane_prob=0.2 if frame % 20 == 10 else 0.9), DT)
    assert out.lane == "LEFT"
