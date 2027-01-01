"""The return of a pass while one sensor value is wrong for a moment now and then."""
from dataclasses import replace

import pytest

from openpilot.selfdrive.carrot.auto_overtake import CHANGE_RIGHT, PASSING
from openpilot.selfdrive.carrot.auto_overtake_steady import Steady
from openpilot.selfdrive.carrot.tests.test_auto_overtake import DT, in_left_lane, run

BLIPS = {
  "radar point beside us": dict(right_leads=((6.0, -0.5),)),
  "radar point ahead": dict(right_leads=((25.0, -1.0),)),
  "radar": dict(radar_ok=False),
  "blind-spot message": dict(bsd_ok=False),
  "yellow line": dict(right_line_raw=20),
  "solid line": dict(right_line_raw=11),
  "rear distance": dict(right_rear_d=11.0),
  "front distance": dict(right_front_d=6.0),
}


def drive(blip, frames, every_s, seconds):
  """(time of the request, its end, texts while waiting)"""
  ao, inp = in_left_lane()
  start, asked, texts = inp.now, None, []
  for k in range(round(seconds / DT)):
    wrong = k % round(every_s / DT) < frames
    out, _, after = run(ao, replace(inp, **blip) if wrong else inp, DT)
    inp = replace(inp, now=after.now)
    if ao.state == PASSING and ao.return_reason not in texts[-1:]:
      texts.append(ao.return_reason)
    if asked is not None and out.lane != "RIGHT":
      return asked, inp.now - start, texts
    if out.lane == "RIGHT" and asked is None:
      asked = inp.now - start
    if asked is not None and inp.now - start - asked > 2.5:
      break
  return asked, None, texts


@pytest.mark.parametrize("frames,every_s,latest", [(1, 1.0, 10.0), (3, 1.5, 12.5)])
@pytest.mark.parametrize("name", BLIPS)
def test_a_value_that_is_wrong_for_a_moment_does_not_hold_the_return(name, frames, every_s, latest):
  """It started the wait again every time: the screen changed between its texts and the car stayed in the left lane."""
  asked, ended, texts = drive(BLIPS[name], frames, every_s, 20.0)
  assert asked is not None and asked < latest
  if name not in ("radar", "blind-spot message"):  # without these sensors the indicator goes off at once
    assert ended is None and texts.count("") <= 2  # not again and again


@pytest.mark.parametrize("name,frames,every_s", [
  ("radar point ahead", 10, 20.0),      # a car for half a second
  ("radar point ahead", 6, 1.0),        # or seen again and again
  ("radar point beside us", 6, 1.0),
  ("rear distance", 6, 1.0),
])
def test_a_real_car_still_holds_it(name, frames, every_s):
  asked, _, _ = drive(BLIPS[name], frames, every_s, 15.0)
  assert asked is None or every_s > 15.0 and asked > 4.5  # 4 s from where it was last seen


def test_the_blind_spot_counts_at_once():
  asked, _, _ = drive(dict(right_bsd=True), 1, 1.0, 20.0)
  assert asked is None
  ao, inp = in_left_lane()
  out, _, inp = run(ao, inp, 9.0)
  assert out.lane == "RIGHT" and ao.state == CHANGE_RIGHT
  out, _, _ = run(ao, replace(inp, right_bsd=True), DT)
  assert out.lane != "RIGHT" and ao.state == PASSING


def test_a_car_that_appears_while_the_indicator_flashes_cancels_the_return():
  ao, inp = in_left_lane()
  _, _, inp = run(ao, inp, 9.0)
  assert ao.state == CHANGE_RIGHT
  out, _, _ = run(ao, replace(inp, right_leads=((15.0, -1.0),)), 0.3)
  assert out.lane != "RIGHT" and ao.state == PASSING


def test_steady_time():
  steady = Steady()
  times = [steady.update(k * 0.1, k != 10) for k in range(21)]
  assert times[9] == pytest.approx(0.9) and times[10] == pytest.approx(0.6) and times[20] == pytest.approx(1.5)
  assert [steady.update(2.1 + k * 0.1, False) for k in range(4)][-1] == 0.0
  assert steady.update(2.5, True) == 0.0 and steady.update(2.6, True, firm=True) == pytest.approx(0.1)
  assert steady.update(2.7, False, firm=True) == 0.0
