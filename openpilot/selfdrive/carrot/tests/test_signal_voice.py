"""lfa2: the red and green light sentences with a car ahead."""
import pytest

from openpilot.selfdrive.carrot.signal_voice import SignalVoice

DT = 0.05


class Drive:
  def __init__(self):
    self.voice, self.t, self.said = SignalVoice(), 100.0, []

  def go(self, seconds, v, red=False, green=False, **kw):
    for _ in range(round(seconds / DT)):
      self.t += DT
      stop, start = self.voice.update(self.t, v, red, green, **{"held": False, "audible": True, **kw})
      self.said += ["stop"] * stop + ["go"] * start
    return self.said

  def sentences(self):
    return [w for i, w in enumerate(self.said) if i == 0 or self.said[i - 1] != w]


def test_stop_and_go_behind_a_lead():
  d = Drive()
  assert d.go(0.8, 12.0, red=True) == []
  d.go(3.0, 8.0, red=True)
  assert d.sentences() == ["stop"]
  d.go(20.0, 0.0, red=True)
  assert d.sentences() == ["stop"]
  d.go(1.0, 0.0, green=True)
  d.go(5.0, 4.0)
  assert d.sentences() == ["stop", "go"]


def test_departure_with_the_lead_before_the_plan_is_certain():
  d = Drive()
  d.go(3.0, 8.0, red=True)
  d.go(10.0, 0.0, red=True)
  d.go(1.0, 1.0)
  assert d.sentences() == ["stop", "go"]


def test_green_while_still_rolling():
  d = Drive()
  d.go(3.0, 8.0, red=True)
  d.go(1.0, 6.0, green=True)
  d.go(5.0, 9.0, green=True)
  assert d.sentences() == ["stop", "go"]


def test_queue_that_creeps_is_not_a_departure_each_time():
  d = Drive()
  for _ in range(10):
    d.go(1.5, 0.0, red=True)
    d.go(1.5, 1.5, green=True)
  assert d.said == []
  for _ in range(4):          # longer stops, but one sentence within ten seconds
    d.go(3.5, 0.0)
    d.go(1.5, 1.5, green=True)
  assert 1 <= d.sentences().count("go") + d.said.count("go") // 3 - 1 <= 3


def test_free_driving_and_short_misreadings_say_nothing():
  d = Drive()
  d.go(5.0, 15.0, green=True)
  for _ in range(5):
    d.go(0.4, 12.0, red=True)
    d.go(1.0, 12.0, green=True)
  assert d.said == []


@pytest.mark.parametrize("blocked", [{"held": True}, {"audible": False}])
def test_go_is_not_said_late(blocked):
  d = Drive()
  d.go(3.0, 8.0, red=True)
  d.go(5.0, 0.0, red=True)
  d.go(1.0, 0.0, green=True, **blocked)
  if "audible" in blocked:
    d.go(1.0, 2.0, green=True, **blocked)
  assert d.sentences() == ["stop"]
  d.go(3.0, 3.0, green=True)
  assert d.sentences() == (["stop", "go"] if "held" in blocked else ["stop"])


def test_sentences_of_the_planner_are_not_said_twice():
  d = Drive()
  d.go(DT, 10.0, red=True, stop_spoken=True)
  assert "stop" not in d.go(6.0, 5.0, red=True)
  d.go(3.0, 0.0, red=True)
  d.go(DT, 0.0, green=True, go_spoken=True)
  d.go(10.0, 6.0, green=True)
  assert d.sentences() == ["go"] and len(d.said) == 3


def test_stop_behind_a_standing_car_without_a_visible_light():
  d = Drive()
  d.go(5.0, 15.0)
  d.go(2.0, 6.0, stops_behind_lead=True)
  d.go(8.0, 0.0, red=True)
  d.go(3.0, 2.0)
  assert d.sentences() == ["stop", "go"]
  before = len(d.said)
  d.go(5.0, 3.0, stops_behind_lead=True)   # the next step in the queue
  assert "stop" not in d.said[before:]


def test_short_glimpse_of_a_standing_car_is_no_stop():
  d = Drive()
  d.go(5.0, 9.0)
  d.go(0.3, 9.0, stops_behind_lead=True)
  assert d.go(3.0, 12.0) == []


def test_reset_drops_unsent_departure_repeats():
  d = Drive()
  d.go(DT, 0., green=True, go_spoken=True)
  assert d.said == ["go"]
  d.voice.reset()
  d.go(.5, 0.)
  assert d.said == ["go"]


def test_pending_departure_cancelled_by_red_while_still_stopped():
  d = Drive()
  d.go(3.5, 0., red=True)
  d.go(.5, 0., green=True, audible=False)
  assert d.go(.5, 0., red=True) == []


def test_pending_departure_cancelled_while_lead_remains_stopped():
  d = Drive()
  d.go(4., 0., red=True)
  d.go(.5, 0., green=True, audible=False)
  assert d.go(.5, 0., green=True, stops_behind_lead=True) == []
