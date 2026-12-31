"""lfa2 AutoOvertake: no automatic move into a right lane that ends or becomes an exit ahead."""
import math
from types import SimpleNamespace as NS

import pytest

from openpilot.selfdrive.carrot.auto_overtake_road import RightLaneAhead, arrows_end, camera_end, map_end
from openpilot.selfdrive.carrot.lane_guide import LanePoint

XS = [float(x) for x in range(0, 200, 5)]
STRAIGHT, RIGHT = 0x08, 0x20


def model(width=lambda x: 3.5, edge=lambda x: 9.0, prob=0.9, std=0.2):
  inner = [1.75 + x * x / 4000.0 for x in XS]  # a bend must not matter
  line = lambda gap: NS(x=XS, y=[y + gap(x) for x, y in zip(XS, inner, strict=True)])
  own = NS(x=XS, y=inner)
  return NS(laneLines=[own, own, own, line(width)], laneLineProbs=[0.9, 0.9, 0.9, prob], roadEdges=[own, line(edge)], roadEdgeStds=[0.2, std])


def taper(start, length=60.0, full=3.5):
  return lambda x: full if x < start else max(0.0, full * (1.0 - (x - start) / length))


def point(source, distance, side=0):
  return NS(source=source, side=side, distance=distance)


def test_camera_sees_the_lane_close():
  assert camera_end(model()) == math.inf
  assert 60 <= camera_end(model(taper(40))) <= 70
  assert camera_end(model(taper(120))) == math.inf            # too far to be sure
  assert camera_end(model(taper(40), prob=0.2)) == math.inf   # an uncertain line proves nothing


def test_camera_sees_the_road_close():
  assert 60 <= camera_end(model(edge=taper(40), prob=0.2)) <= 70
  assert camera_end(model(edge=taper(40), prob=0.2, std=1.0)) == math.inf


def test_one_odd_frame_is_ignored_and_a_seen_end_is_remembered():
  ahead = RightLaneAhead()
  ahead.update(0.0, (), model())
  assert ahead.update(0.05, (), model(taper(40))).end_m == math.inf
  assert ahead.update(0.10, (), model()).end_m == math.inf
  for i in range(12):
    road = ahead.update(1.0 + i * 0.05, (), model(taper(40)))
  assert road.end_m < 100
  assert ahead.update(3.0, (), model()).end_m < 100
  assert ahead.update(6.0, (), model()).end_m == math.inf


@pytest.mark.parametrize("points,expected", [
  ((), (math.inf, math.inf)),
  ((point(3, 1200),), (1200, math.inf)),
  ((point(3, 1900),), (math.inf, math.inf)),      # far enough to pass before it
  ((point(1, 500, side=2),), (math.inf, 500)),
  ((point(1, 500, side=1),), (math.inf, math.inf)),
  ((point(1, 1500, side=2),), (math.inf, math.inf)),
  ((point(3, -5),), (math.inf, math.inf)),
])
def test_stock_map(points, expected):
  assert map_end(points) == expected


@pytest.mark.parametrize("turns,right,ends", [
  ((STRAIGHT, STRAIGHT, STRAIGHT), 0, False),
  ((STRAIGHT, STRAIGHT, RIGHT), 0, True),
  ((STRAIGHT, STRAIGHT, RIGHT), 1, True),
  ((STRAIGHT, STRAIGHT, RIGHT), 2, False),          # one more lane goes straight on beside us
  ((STRAIGHT, STRAIGHT, STRAIGHT | RIGHT), 0, False),
  ((STRAIGHT, RIGHT, RIGHT), 2, True),
  ((0, 0, 0), 0, False),
])
def test_app_arrows(turns, right, ends):
  points = ((LanePoint(600.0, len(turns), (0,), turns, turns), 1600.0),)
  assert math.isfinite(arrows_end(points, 1000.0, right)) == ends
  assert arrows_end(points, 100.0, right) == math.inf   # too far ahead
  assert arrows_end(points, 1700.0, right) == math.inf  # passed


def test_return_minds_only_what_is_about_to_happen():
  road = RightLaneAhead().update(0.0, (point(3, 1200), point(1, 300, side=2)), model())
  assert road.end_m == 300 and road.home_end_m == math.inf
  assert RightLaneAhead().update(0.0, (point(3, 400),), model()).home_end_m == 400
