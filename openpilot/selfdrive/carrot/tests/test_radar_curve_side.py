"""lfa2: a car of the next lane on a curve is not our lead, one in our lane always is."""
import math
from types import SimpleNamespace as NS

import pytest

from openpilot.selfdrive.carrot.radar_motion.curve_side import beside_curve

V = 25.0


def road(curve, prob=0.9, std=0.1, half=1.75):
  xs = [float(x) for x in range(0, 120, 4)]
  lines = [NS(x=xs, y=[y + curve * x * x / 2 for x in xs]) for y in (-half - 3.5, -half, half, half + 3.5)]  # right positive
  return NS(laneLines=lines, laneLineProbs=[prob] * 4, laneLineStds=[std] * 4)


def asked(curve, lane, d, *, drives=True, lines=True, off=0.0, **kw):
  """A car at distance d in lane 0 (ours) or 1 (the right one) or -1. curve > 0 bends to the right."""
  y_right = curve * d * d / 2 + lane * 3.5 + off
  d_path = -(lane * 3.5 + off)
  return beside_curve(road(curve, 0.9 if lines else 0.2), d_path, d, -y_right, V, -curve * V if drives else 0.0, **kw)


@pytest.mark.parametrize("radius", [-150, -250, -400])
@pytest.mark.parametrize("lines", [True, False])
def test_right_lane_car_straight_ahead_in_a_left_curve(radius, lines):
  d = math.sqrt(7.0 * abs(radius))  # there the curve has moved one lane width to the left
  assert asked(1 / radius, 1, d, lines=lines)
  assert asked(-1 / radius, -1, d, lines=lines)   # and mirrored


@pytest.mark.parametrize("radius", [-150, -400, 250, 1e9])
@pytest.mark.parametrize("off", [-1.0, 0.0, 1.0])
def test_a_car_in_our_lane_is_never_refused(radius, off):
  for d in range(12, 90, 6):
    assert not asked(1 / radius, 0, float(d), off=off)


def test_inside_our_lines_even_when_the_path_is_wrong():
  assert not beside_curve(road(0.0), 3.0, 40.0, 0.2, V, 0.0)
  assert not beside_curve(road(0.0), 3.0, 40.0, 0.2, V, -0.1)


def test_a_path_that_bends_alone_is_no_proof():
  """No visible lines and we do not drive a curve: the model path may be wrong."""
  assert not asked(-1 / 250, 1, 42.0, drives=False, lines=False)
  assert asked(-1 / 250, 1, 42.0, drives=False)
  assert not asked(-1 / 250, 1, 42.0, drives=False, lines_alone=False)


@pytest.mark.parametrize("d, d_path", [(8.0, -3.5), (40.0, -2.0)])
def test_near_cars_and_small_offsets_stay_with_the_other_rules(d, d_path):
  assert not beside_curve(road(-1 / 250), d_path, d, 0.0, V, 0.1)


def test_unreadable_lines():
  assert not beside_curve(NS(), -3.5, 40.0, 0.0, V, 0.0)
  assert not beside_curve(NS(), -3.5, 40.0, 0.0, V, float("nan"))
