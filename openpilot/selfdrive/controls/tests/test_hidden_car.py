"""A neighbour between the view of the front radar and the blind-spot sensor is not forgotten."""
import pytest

from openpilot.selfdrive.controls.lib.desire_lib.hidden_car import LIMIT_S, REAR_INSIDE_M, STEADY_LIMIT_S, UNSURE_S, HiddenCar

DT = 0.05
V = 25.0
RADAR_M = 3.47     # the front radar loses a neighbour at this distance
BSD_M = -1.5       # the blind-spot sensor reports it from here on
BSD_END_M = -16.0


class Road:
  def __init__(self, bsd=True, rear=True, **kw):
    self.car, self.now, self.v, self.bsd, self.rear, self.kw = HiddenCar(), 100.0, V, bsd, rear, kw

  def step(self, position, speed, seconds=DT):
    """One neighbour with its rear end at `position`, `speed` relative to us (None: no car at all)."""
    for _ in range(round(seconds / DT)):
      self.now += DT
      ahead = [(position, speed)] if position is not None and position > RADAR_M else []
      bsd = self.bsd and position is not None and BSD_END_M < position < BSD_M
      rear = 0.0 if not self.rear else -position - 9.4 if position is not None and -34.0 < position < -9.4 else 24.9
      self.car.update(self.now, self.v, ahead, bsd, rear, **self.kw)
      if position is not None:
        position += speed * DT
    return position


@pytest.mark.parametrize("speed", [-0.3, -0.5, -1.0, -2.0])
@pytest.mark.parametrize("rear", [True, False])
def test_car_that_falls_back_slowly_is_remembered_until_the_blind_spot_reports_it(speed, rear):
  road = Road(rear=rear)
  position = road.step(6.0, speed, (6.0 - RADAR_M) / -speed + 2 * DT)
  while position > BSD_M:
    assert road.car.hidden, position
    position = road.step(position, speed)
  position = road.step(position, speed)
  assert not road.car.hidden  # from here on the blind-spot sensor itself
  while position > BSD_END_M - 1.0:
    position = road.step(position, speed)
  assert not road.car.hidden  # and behind us it is neither hidden nor beside us


@pytest.mark.parametrize("speed", [0.5, 1.0, 3.0, 8.0, 15.0])
@pytest.mark.parametrize("rear", [True, False])
def test_car_that_overtakes_us_is_remembered_until_the_radar_shows_it(speed, rear):
  road = Road(rear=rear)
  position = road.step(BSD_END_M, speed, (BSD_M - BSD_END_M) / speed + 2 * DT)
  while position < RADAR_M:
    assert road.car.hidden, position
    position = road.step(position, speed)
  road.step(position, speed, 2 * DT)
  assert not road.car.hidden


@pytest.mark.parametrize("speed,seconds", [(-3.5, 6.0), (-5.0, 4.0), (-8.0, 2.5)])
def test_overtaken_car_that_the_blind_spot_never_reports_is_behind_us_soon(speed, seconds):
  road = Road(bsd=False, rear=False)
  position = road.step(6.0, speed, 1.0)
  assert road.car.hidden
  road.step(position, speed, seconds)
  assert not road.car.hidden


@pytest.mark.parametrize("before,known", [((24.9,), True), ((0.0,), True), ((18.0,), True), ((11.0,), False), ((11.0, 24.9), False)])
def test_overtaken_car_that_turns_up_close_behind_is_not_beside_us(before, known):
  """Another car behind it changes nothing, unless it is as close itself; the sensor may lose that one for a moment."""
  car, now = HiddenCar(), 100.0
  car.reports_mps = 5.5
  for ahead, rear in [(((4.0, -4.0),), before[0])] * 30 + [((), before[0])] * 30 + [((), before[-1])] * 10:
    now += DT
    car.update(now, V, ahead, False, rear)
  assert car.hidden
  car.update(now + DT, V, [], False, 8.0)
  assert car.hidden != known


def test_much_slower_car_that_stops_or_turns_off_beside_us_is_forgotten_at_once():
  road = Road(bsd=False)
  road.step(6.0, -9.0, 5.0)  # the rear distance does show cars that we overtake this fast
  road.step(6.0, -9.0, 0.5)
  assert road.car.hidden
  road.step(None, 0.0, 3.0)
  assert not road.car.hidden


@pytest.mark.parametrize("speed,rear,hidden", [(-3.8, True, True), (-3.8, False, False), (-5.0, True, False)])
@pytest.mark.parametrize("steady_limit", [LIMIT_S, STEADY_LIMIT_S])
def test_overtaken_car_that_never_turns_up_behind_us_is_still_beside_us(speed, rear, hidden, steady_limit):
  """The rear distance has shown one before that we overtook as fast. The blind-spot sensor alone is not that reliable.
  One that is 18 km/h slower cannot take up our speed within the few metres beside us: it has left that lane."""
  road = Road(rear=rear)
  road.car = HiddenCar(steady_limit)
  road.step(6.0, speed, 8.0)
  road.step(6.0, speed, 1.0)
  road.step(None, 0.0, steady_limit - 1.0)
  assert road.car.hidden == hidden
  road.step(None, 0.0, 1.0)
  assert not road.car.hidden  # it may have left the lane beside us


@pytest.mark.parametrize("speed,hidden", [(-5.3, False), (-1.0, True)])
def test_blind_spot_that_goes_dark_beside_an_overtaken_car(speed, hidden):
  """The front corner lights it for a moment, then nothing shows the car: it did not take up our speed within a second."""
  car, now, position = HiddenCar(), 100.0, 9.0
  while position > -1.5:
    now, position = now + DT, position + speed * DT
    car.update(now, V, [(position, speed)] if position > RADAR_M else [], position < 4.0, 24.9)
  for _ in range(round(5.0 / DT)):
    now += DT
    car.update(now, V, [], False, 24.9)
  assert car.hidden == hidden


def test_car_followed_by_the_front_corner_may_have_taken_up_our_speed():
  """The corner reports no speed: the last one was measured farther ahead, with room left to speed up."""
  car, now, position = HiddenCar(), 100.0, 14.0
  car.reports_mps = 5.5
  while position > 1.0:
    now, position = now + DT, position - 5.0 * DT
    car.update(now, V, [(position, -5.0)] if position > 8.0 else [], False, 24.9, position if position < 9.0 else 0.0)
  for _ in range(round(10.0 / DT)):
    now += DT
    car.update(now, V, [], False, 24.9)
  assert car.hidden


def test_car_that_takes_up_our_speed_beside_us_is_not_behind_us():
  road = Road()
  road.step(6.0, -3.0, 9.0)  # the blind-spot sensor of this car does report a car that we overtake
  road.step(None, 0.0, 5.0)
  position = road.step(6.0, -3.0, 1.0)
  road.step(1.5, 0.0, 25.0)
  assert position < RADAR_M and road.car.hidden


@pytest.mark.parametrize("gain,forgotten", [(1.0, False), (0.7, False), (0.0, True)])
def test_overtaken_car_that_speeds_up_as_it_goes_out_of_view_may_stay_beside_us(gain, forgotten):
  road = Road(bsd=False, rear=False)
  position, speed = 10.0, -4.0
  while position > RADAR_M:
    position = road.step(position, speed)
    speed = min(speed + gain * DT, 0.0)
  road.step(-1.0, 0.0, 15.0)
  assert speed < -1.0 and road.car.hidden != forgotten


def test_car_from_behind_that_takes_up_our_speed_beside_us_is_not_ahead_of_us():
  road = Road()
  position = road.step(BSD_END_M, 2.5, (BSD_M - BSD_END_M) / 2.5 + 2 * DT)
  road.v -= 5.0  # we slow down as well, and it with us
  road.step(position + 1.0, 0.0, 25.0)
  assert road.car.hidden
  road = Road()
  position = road.step(BSD_END_M, 8.0, (BSD_M - BSD_END_M) / 8.0 + 2 * DT)
  road.step(None, 0.0, 3.0)  # a fast one is far ahead by now, whether the radar shows it or not
  assert not road.car.hidden


@pytest.mark.parametrize("change,steady,limit", [(0.0, STEADY_LIMIT_S, STEADY_LIMIT_S), (1.0, STEADY_LIMIT_S, STEADY_LIMIT_S), (2.5, STEADY_LIMIT_S, LIMIT_S), (0.0, LIMIT_S, LIMIT_S)])
def test_it_is_forgotten_in_the_end(change, steady, limit):
  """Two cars that hold their speed can stay side by side for minutes."""
  road = Road()
  road.car = HiddenCar(steady)
  road.step(4.0, 0.0, 1.0)
  road.step(1.0, 0.0, 2.0)
  road.v += change
  road.step(1.0, 0.0, 1.0)
  road.v -= change
  road.step(1.0, 0.0, limit - 4.0)
  assert road.car.hidden
  road.step(1.0, 0.0, 2.0)
  assert not road.car.hidden


@pytest.mark.parametrize("rear", [True, False])
def test_car_that_may_have_left_the_blind_spot_backwards_is_forgotten_sooner(rear):
  road = Road(rear=rear)
  road.step(BSD_M - 1.0, 0.0, 8.0)
  road.step(0.0, 0.0, UNSURE_S - 1.0)
  assert road.car.hidden
  road.step(0.0, 0.0, 2.0)
  assert road.car.hidden == rear  # the rear distance would have shown it


def test_car_that_changes_into_our_lane_or_away_from_far_ahead_is_not_beside_us():
  road = Road(lead=(8.0, V - 0.2))
  road.step(8.0, -0.2, 1.0)
  road.step(None, 0.0, DT)
  assert not road.car.hidden
  road = Road()
  road.step(20.0, -1.0, 1.0)
  road.step(None, 0.0, 10.0)
  assert not road.car.hidden


def test_car_that_leaves_for_the_lane_beyond_is_not_beside_us():
  """An exit, just when a route-guided change wants to go there as well."""
  car, now, side = HiddenCar(), 100.0, 3.4
  while side < 5.4:
    now += DT
    car.update(now, V, [(9.0, -1.0, -side)], False)
    side += 0.05
  car.update(now + DT, V, [], False)
  assert not car.hidden


@pytest.mark.parametrize("side,hidden", [(3.4, False), (5.3, True)])
def test_only_a_car_in_that_lane_has_come_out_from_beside_us(side, hidden):
  car, now = HiddenCar(), 100.0
  for cars in [[(4.0, 0.0, 3.3)]] * 5 + [[]] * 20 + [[(8.0, 0.0, side)]]:  # the last one may come from a merging lane
    now += DT
    car.update(now, V, cars, False)
  assert car.hidden == hidden


def test_front_corner_distance_shows_it():
  road = Road()
  road.step(4.0, 0.0, 1.0)
  road.kw["front"] = 2.0
  road.step(2.0, 0.0, 5.0)
  assert not road.car.hidden
  road.kw["front"] = 0.0
  road.step(-0.5, 0.0, 5.0)  # and here not even that one
  assert road.car.hidden
  road.kw["front"] = 0.3
  road.step(0.3, 0.0, DT)
  assert not road.car.hidden


@pytest.mark.parametrize("early", [0.0, 4.0])
@pytest.mark.parametrize("first_seen", [6.0, 11.0, 18.0, 30.0])
def test_radar_that_sees_the_next_lane_only_from_farther_ahead_on(first_seen, early):
  road = Road()
  road.step(BSD_END_M + 0.1, 0.0, early)  # some blind-spot sensors warn before a fast car is there: it seems slower
  position = road.step(BSD_END_M, 3.0, (BSD_M - BSD_END_M) / 3.0 + 2 * DT)
  for _ in range(round((first_seen - position) / 3.0 / DT)):
    road.now += DT
    road.car.update(road.now, V, [(45.0, 0.0)], False, 24.9)  # another one far ahead
    assert road.car.hidden
  road.car.update(road.now + DT, V, [(first_seen, 3.0), (45.0, 0.0)], False, 24.9)
  assert not road.car.hidden


def test_another_car_that_closes_in_from_ahead_is_not_the_hidden_one():
  road = Road()
  road.step(4.0, 0.0, 1.0)
  road.step(1.0, 0.0, 1.0)
  road.step(30.0, -2.0, 0.05)
  position = 30.0
  while position > 6.0:
    position = road.step(position, -2.0)
    assert road.car.hidden, position
  road = Road()
  road.step(4.0, 0.0, 1.0)
  position = road.step(30.0, -2.0, 7.0)
  road.step(None, 0.0, 0.5)  # the radar loses the other one for a moment
  road.step(position - 1.0, -2.0, 0.5)
  assert road.car.hidden
  road.step(3.6, 0.5, DT)
  assert not road.car.hidden


@pytest.mark.parametrize("nothing", [24.9, 0.0])
@pytest.mark.parametrize("behind,left_backwards", [(8.0, False), (11.0, False), (None, True)])
def test_next_car_behind_is_not_the_one_that_was_in_the_blind_spot(behind, left_backwards, nothing):
  car, now = HiddenCar(), 100.0
  distances = [nothing] * 5 + [24.0 - 0.2 * i for i in range(120)]  # comes up from behind into the blind spot
  distances += [behind] * 100 if behind else [0.2 * i for i in range(1, 36)]  # and goes on, or falls back again
  for rear in distances:
    now += DT
    car.update(now, V, [], 0.0 < rear < REAR_INSIDE_M or rear == behind, rear)
  car.update(now + DT, V, [], False, behind or 7.1)
  assert car.hidden != left_backwards


@pytest.mark.parametrize("rear", [True, False])
def test_car_that_goes_out_of_view_while_another_one_is_in_the_blind_spot(rear):
  """Both fall back slowly; the first one leaves the blind spot when the second is not there yet."""
  car, now, first, second = HiddenCar(), 100.0, -13.0, 5.0
  while second > BSD_M:
    now += DT
    first, second = first - 1.0 * DT, second - 1.0 * DT
    bsd = first > BSD_END_M
    car.update(now, V, [(second, -1.0, 3.4)] if second > RADAR_M else [], bsd, (-first - 9.4) if rear else 0.0)
    assert bsd or car.hidden, (first, second)
  car.update(now + DT, V, [], True, 0.2 if rear else 0.0)
  assert not car.hidden  # reported now


def test_car_that_we_overtook_drives_on_when_we_slow_down():
  road = Road()
  road.step(6.0, -2.0, 6.0)  # into the blind spot
  road.v -= 4.0
  road.step(-6.0, 2.0, 2.5)
  assert road.car.hidden


def test_car_that_changes_lanes_right_behind_us_is_not_beside_us():
  car, now = HiddenCar(), 100.0
  for rear in [7.0 - 0.05 * i for i in range(108)]:  # it comes as close as 1.6 m, then both sensors lose it
    now += DT
    car.update(now, V, [], True, rear)
  car.update(now + DT, V, [], False, 24.9)
  assert not car.hidden
  for rear in [7.0 - 0.05 * i for i in range(139)] + [24.9] * 40:  # this one drives on until it is beside us
    now += DT
    car.update(now, V, [], True, rear)
  car.update(now + DT, V, [], False, 24.9)
  assert car.hidden


def test_radar_dropout_guardrails_and_a_flickering_blind_spot():
  road = Road()
  road.step(4.0, 0.0, 1.0)
  road.kw["radar_ok"] = False
  road.step(None, 0.0, 1.0)
  assert not road.car.hidden  # no evidence of anything; whoever asks must not start without a radar
  road.kw["radar_ok"] = True
  road.step(None, 0.0, DT)
  assert road.car.hidden
  road = Road()
  road.step(6.0, -V, 0.1)  # a post beside the road
  road.step(None, 0.0, DT)
  assert not road.car.hidden
  road.step(-5.0, 0.0, 0.2)  # the blind spot lights for a moment and nothing comes out of it
  road.step(None, 0.0, 1.5)
  assert not road.car.hidden


def test_flicker_does_not_make_a_slow_car_from_behind_a_fast_one():
  road = Road()
  position = road.step(BSD_END_M, 1.0, 13.5)
  road.bsd = False
  position = road.step(position, 1.0, 0.3)
  road.bsd = True
  position = road.step(position, 1.0, 1.0)
  assert position > BSD_M and road.car.hidden
  road.step(1.0, 0.0, 20.0)
  assert road.car.hidden


def test_next_car_from_behind_is_hidden_although_the_first_one_is_still_close_ahead():
  road = Road()
  position = road.step(BSD_END_M, 3.0, (11.0 - BSD_END_M) / 3.0)
  assert not road.car.hidden
  for bsd in [True] * 100 + [False] * 100:
    road.now += DT
    road.car.update(road.now, V, [(position, 0.0)], bsd, 24.9)
    assert road.car.hidden != bsd


def test_another_lane_starts_all_over():
  road = Road()
  road.step(4.0, 0.0, 1.0)
  road.step(2.0, 0.0, 1.0)
  assert road.car.hidden
  road.car.reset()
  road.step(None, 0.0, 1.0)
  assert not road.car.hidden


def test_unreadable_values_change_nothing():
  car = HiddenCar()
  for k in range(5):
    car.update(0.8 + k * DT, V, [(4.0, 0.0)], False)
  car.update(1.05, float("nan"), [], False)
  car.update(1.1, V, [(float("nan"), 0.0), (3.0, float("inf"))], False, float("nan"), float("nan"))
  assert car.hidden


@pytest.mark.parametrize("seen_s,hidden", [(0.05, False), (0.1, False), (0.4, True)])
def test_a_radar_point_of_a_moment_is_no_hidden_car(seen_s, hidden):
  car, now = HiddenCar(), 0.0
  for k in range(40):
    now += 0.05
    car.update(now, 28.0, ((6.0, 0.0),) if 1.0 < now <= 1.0 + seen_s + 1e-6 else (), False)
  assert car.hidden is hidden
