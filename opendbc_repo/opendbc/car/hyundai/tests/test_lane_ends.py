"""lfa2: fewer lanes ahead, read from the lane counts of the stock navigation map."""
import math

import pytest

from opendbc.can import CANParser
from opendbc.car.hyundai.lane_ends import SOURCE, LaneEnds

DBC = "hyundai_canfd_generated"
SEGMENT, POSITION = ("NEW_MSG_4B9", 0x4B9), ("NEW_MSG_4B4", 0x4B4)
WRAPPED = ("CANFD_NAVI_SEGMENT_099", 0x099), ("CANFD_NAVI_POSITION_363", 0x363)
PADDING = b"\xff" * 8


def segment(offset, lanes, path=8, route=0):
  return (offset | path << 13 | route << 22 | 2 << 24 | 2 << 32 | lanes << 36).to_bytes(8, "little")


def position(lanes):
  return (3 | lanes << 50).to_bytes(8, "little")


class Car:
  def __init__(self, wrapped=False):
    self.names = WRAPPED if wrapped else (SEGMENT, POSITION)
    self.wrapped = wrapped
    self.parser = CANParser(DBC, [(self.names[0][0], math.nan), (self.names[1][0], math.nan)], 0)
    self.ends, self.t, self.odometer = LaneEnds(), 1_000_000_000, 0.0

  def pack(self, payload, tail):
    return bytes(8) + payload + bytes(tail) if self.wrapped else payload

  def step(self, *segments, lanes=3, metres=0.0):
    self.t += 100_000_000
    self.odometer += metres
    frames = [(self.names[0][1], self.pack(s, 8), 0) for s in segments]
    if lanes is not None:
      frames.append((self.names[1][1], self.pack(position(lanes), 0), 0))
    self.parser.update([(self.t, frames)])
    self.ends.update(self.parser, self.names[0][0], self.names[1][0], self.odometer)
    points = self.ends.points(self.odometer)
    assert all(p["source"] == SOURCE for p in points) and len(points) <= 1
    return points[0]["distance"] if points else None


@pytest.mark.parametrize("wrapped", [False, True])
def test_fewer_lanes_ahead(wrapped):
  car = Car(wrapped)
  assert car.step(segment(1998, 3)) is None
  assert car.step(segment(1994, 2), segment(1994, 2), segment(1994, 2), PADDING) == 1994
  assert car.step(PADDING, metres=1000.0) == 994
  assert car.step(metres=990.0) == 4
  assert car.step(lanes=2, metres=10.0) is None


def test_short_extra_lane_ahead_is_no_end_until_we_are_beside_it():
  car = Car()
  assert car.step(segment(500, 4), lanes=3) is None
  assert car.step(segment(900, 3), lanes=3) is None
  assert car.step(lanes=4, metres=510.0) == 390
  assert car.step(lanes=3, metres=400.0) is None


@pytest.mark.parametrize("payload", [PADDING, segment(800, 0), segment(800, 15), segment(8191, 2), segment(800, 2, path=63), segment(800, 2, route=3)])
def test_unknown_values_say_nothing(payload):
  assert Car().step(payload) is None


def test_other_road_or_route_forgets_what_lay_ahead():
  for payload in (segment(100, 3, path=12), segment(0, 3, route=2, path=0)):
    car = Car()
    assert car.step(segment(900, 2)) == 900
    assert car.step(payload) is None


def test_navigation_that_stops_forgets_it_too():
  car = Car()
  assert car.step(segment(900, 2)) == 900
  for _ in range(25):
    last = car.step(lanes=None, metres=2.0)
  assert last is None


def test_unknown_lane_count_here_says_nothing():
  assert Car().step(segment(900, 2), lanes=0) is None


def test_it_joins_the_exit_points_of_carstate():
  from opendbc.car import structs
  from opendbc.car.hyundai.tests.test_speed_camera import _car_state
  state, ret = _car_state(), structs.CarState()
  car = Car()
  car.step(segment(900, 2))
  state.totalDistance = 0.0
  state._update_vehicle_navi_junction_output(ret, 1, 0, True)
  ret.vehicleNaviExitPoints = list(ret.vehicleNaviExitPoints) + car.ends.points(0.0)
  assert [(p.source, p.distance) for p in ret.vehicleNaviExitPoints] == [(SOURCE, 900.0)]
