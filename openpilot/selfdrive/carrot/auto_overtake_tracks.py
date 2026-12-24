"""Neighbouring-lane cars for lfa2 AutoOvertake, straight from the raw radar tracks (liveTracks).

radarState's side lists serve cut-in detection: with the corner radar on they leave out every front-radar car that is
more than 18 km/h slower or faster than us, exactly the slow car a pass must not pull out behind.
"""
import math

MAX_RANGE_M = 120.0
ONCOMING_RANGE_M = 70.0         # farther ones may only look adjacent on a curve
ONCOMING_SPEED = -8.0
STATIONARY_MPS = 3.0            # signs, bridges and guardrails: count only well inside the lane and at close range
STATIONARY_RANGE_M = (15.0, 60.0)
STATIONARY_OFFSET_M = (2.2, 4.6)
LEFT_MIN_M = 1.0                # a car hugging the line, or a slightly wrong path
RIGHT_MIN_M = 1.8
MAX_OFFSET_M = 5.5


def _path_left(path_x, path_y, d):
  """Lateral position (left positive) of the model path at distance d."""
  if d <= path_x[0]:
    return -path_y[0]
  for i in range(1, len(path_x)):
    if d <= path_x[i]:
      ratio = (d - path_x[i - 1]) / max(path_x[i] - path_x[i - 1], 1e-3)
      return -(path_y[i - 1] + ratio * (path_y[i] - path_y[i - 1]))
  return -path_y[-1]


def side_cars(points, path_x, path_y, v_ego, lead_d=None, lead_v=0.0):
  """(left, right, seen): (dRel, vRel) of cars in the next lanes, and whether any real side track exists."""
  left, right, seen = [], [], False
  if len(path_x) < 2 or len(path_x) != len(path_y):
    return (), (), False
  for p in points:  # a car beside us has d = 0
    d, y, v_rel = float(p.dRel), float(p.yRel), float(p.vRel)
    if not p.measured or str(p.radarSource) == "scc" or not all(map(math.isfinite, (d, y, v_rel))) or not 0.0 <= d <= MAX_RANGE_M:
      continue
    offset, v = y - _path_left(path_x, path_y, d), v_ego + v_rel
    seen |= abs(offset) > RIGHT_MIN_M
    if not (LEFT_MIN_M < offset <= MAX_OFFSET_M or -MAX_OFFSET_M <= offset < -RIGHT_MIN_M):
      continue
    if abs(v) < STATIONARY_MPS and not (STATIONARY_RANGE_M[0] <= d <= STATIONARY_RANGE_M[1] and
                                        STATIONARY_OFFSET_M[0] <= abs(offset) <= STATIONARY_OFFSET_M[1]):
      continue
    if v < ONCOMING_SPEED and d > ONCOMING_RANGE_M:
      continue
    if 0 < offset <= RIGHT_MIN_M and lead_d is not None and abs(d - lead_d) < 6.0 and abs(v - lead_v) < 3.0:
      continue  # the car being passed
    (left if offset > 0 else right).append((d, v_rel))
  return tuple(left), tuple(right), seen
