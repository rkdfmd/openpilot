"""lfa2: a car of the next lane on a curve.

In a left curve a car 40 m ahead in the right lane is straight ahead of us. The stock SCC takes it for our lead, and
EnableRadarTracks 3 kept it although the radar put it beside our path, because the raw lateral was near zero.
"""
from bisect import bisect_left
import math

CONFIRMED_M = 2.5        # beside the model path
ARC_M = 2.0              # beside the arc that the car is driving
ARC_MIN_SPEED = 8.0      # m/s, the steering angle of a slow car says little about the road
LINE_MIN_PROB = 0.6
LINE_MAX_STD = 0.35      # m
LINE_OUTSIDE_M = 0.7     # the centre of the car is beyond our lane line
LINE_RANGE_M = 70.0
MIN_RANGE_M = 10.0       # so close, the raw lateral tells the lane


def _at(xs, ys, x):
  i = bisect_left(xs, x)
  if not 0 < i < len(xs) or len(xs) != len(ys):
    return None
  return ys[i - 1] + (ys[i] - ys[i - 1]) * (x - xs[i - 1]) / (xs[i] - xs[i - 1])


def _line_gap(model, x, y, left):
  """How far the car is beyond our own lane line there, negative inside our lane. None: the line is not well visible."""
  try:
    index = 1 if left else 2
    if not (model.laneLineProbs[index] >= LINE_MIN_PROB and model.laneLineStds[index] <= LINE_MAX_STD):
      return None
    line = _at(list(model.laneLines[index].x), list(model.laneLines[index].y), x)
  except (AttributeError, IndexError, TypeError):
    return None
  if line is None or not math.isfinite(line):
    return None
  return y + line if left else -line - y  # model lateral is right positive


def beside_curve(model, d_path, d_rel, y_rel, v_ego, yaw_rate, lines_alone=True) -> bool:
  """The path bends away from a car that is straight ahead, and it is no error of the path: we really drive this curve,
  or the lane line separates us. A car inside our lane lines never counts. Left is positive."""
  if abs(d_path) < CONFIRMED_M or d_rel < MIN_RANGE_M:
    return False
  left = d_path > 0.0
  gap = _line_gap(model, d_rel, y_rel, left)
  if gap is not None and gap < LINE_OUTSIDE_M:
    return False
  if v_ego >= ARC_MIN_SPEED and math.isfinite(yaw_rate):
    arc = y_rel - yaw_rate / v_ego * d_rel * d_rel / 2.0
    if (arc if left else -arc) >= ARC_M:
      return True
  return lines_alone and gap is not None and d_rel <= LINE_RANGE_M
