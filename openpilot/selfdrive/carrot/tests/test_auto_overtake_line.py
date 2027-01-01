"""The car's camera jumps between white and yellow on a dashed line: one steady text, no attempt lost."""
from dataclasses import replace

import pytest

from openpilot.selfdrive.carrot.auto_overtake import CHANGE_LEFT, IDLE, LC_PRE
from openpilot.selfdrive.carrot.auto_overtake_line import UNCLEAR, LineColour
from openpilot.selfdrive.carrot.tests.test_auto_overtake import DT, eligible, fall_back, make, run, start_overtake, complete_change

CAR = ((60.0, 5.0),)  # ahead in the next lane, drives our way


def play(ao, inp, pattern, seconds, **kw):
  """pattern: (white frames, yellow frames) in turn. Returns the texts in order without repetition."""
  texts, white, period = [], pattern[0], sum(pattern)
  for i in range(int(seconds / DT)):
    out, _, inp = run(ao, replace(inp, left_line_raw=10 if i % period < white else 21, **kw), DT)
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


@pytest.mark.parametrize("pattern", [(20, 2), (10, 10), (30, 8)])
def test_without_a_car_seen_there_it_waits_with_one_steady_text(pattern):
  ao = make()
  _, _, inp = run(ao, eligible(), 2.0)
  _, inp = play(ao, inp, pattern, 3.0)
  texts, _ = play(ao, inp, pattern, 20.0)
  assert ao.state == IDLE and texts == ["왼쪽차선색확인"]


def test_a_yellow_line_with_white_frames_stays_the_end_of_the_road():
  ao = make()
  _, _, inp = run(ao, eligible(left_line_raw=21), 6.0)
  _, inp = play(ao, inp, (2, 30), 4.0)
  texts, _ = play(ao, inp, (2, 30), 20.0)
  assert texts == ["1차로"] and ao.state == IDLE


def test_lasting_yellow_counts_at_once_and_white_again_is_used_later():
  ao = make()
  _, _, inp = run(ao, eligible(left_leads=CAR), 1.0)
  out, _, inp = run(ao, replace(inp, left_line_raw=21), 1.0)
  assert ao.block_reason == "1차로"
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
  _, _, inp = run(ao, replace(inp, left_line_raw=21), 0.1)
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
