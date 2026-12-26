"""Neighbouring-lane cars for lfa2 AutoOvertake, straight from the raw radar tracks (liveTracks).

radarState's side lists serve cut-in detection: with the corner radar on they leave out every front-radar car that is
more than 18 km/h slower or faster than us, exactly the slow car a pass must not pull out behind.
"""
import math

MAX_RANGE_M = 120.0
RIGHT_FAR_M = 170.0             # before a move right look farther: the car will stay in that lane
ONCOMING_RANGE_M = 70.0         # farther ones may only look adjacent on a curve
ONCOMING_MAX_OFFSET_M = 4.6     # farther to the side it is on the other carriageway, behind the median
ONCOMING_SPEED = -8.0
STATIONARY_MPS = 3.0            # signs, bridges and guardrails: count only well inside the lane and at close range
STATIONARY_RANGE_M = (15.0, 60.0)
STATIONARY_OFFSET_M = (2.2, 4.6)
HUGGING_M = 1.0                 # a car hugging the line, or a slightly wrong path: counts before moving into its lane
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
  """(left, right, right_more, seen): (dRel, vRel, offset) of cars in the next lanes, more of them on the right (on the
  line or far ahead) that matter only before moving there, and whether any real side track exists."""
  left, right, more, seen = [], [], [], False
  if len(path_x) < 2 or len(path_x) != len(path_y):
    return (), (), (), False
  for p in points:  # a car beside us has d = 0
    d, y, v_rel = float(p.dRel), float(p.yRel), float(p.vRel)
    if not p.measured or str(p.radarSource) == "scc" or not all(map(math.isfinite, (d, y, v_rel))) or not 0.0 <= d <= RIGHT_FAR_M:
      continue
    offset, v = y - _path_left(path_x, path_y, d), v_ego + v_rel
    if d > MAX_RANGE_M:
      if -MAX_OFFSET_M <= offset < -RIGHT_MIN_M and v > STATIONARY_MPS:
        more.append((d, v_rel, offset))
      continue
    seen |= abs(offset) > RIGHT_MIN_M
    if not HUGGING_M < abs(offset) <= MAX_OFFSET_M:
      continue
    if abs(v) < STATIONARY_MPS and not (STATIONARY_RANGE_M[0] <= d <= STATIONARY_RANGE_M[1] and
                                        STATIONARY_OFFSET_M[0] <= abs(offset) <= STATIONARY_OFFSET_M[1]):
      continue
    if v < ONCOMING_SPEED and (d > ONCOMING_RANGE_M or abs(offset) > ONCOMING_MAX_OFFSET_M):
      continue
    if abs(offset) <= RIGHT_MIN_M and lead_d is not None and abs(d - lead_d) < 6.0 and abs(v - lead_v) < 3.0:
      continue  # the car being passed
    (left if offset > 0 else right if offset < -RIGHT_MIN_M else more).append((d, v_rel, offset))
  return tuple(left), tuple(right), tuple(more), seen


class PassedCar:
  """The last car in the left lane that we went past on its right, followed by its speed once no sensor shows it.

  Moving in front of it soon after would complete a pass on the right, and it may still catch up with us.
  """
  RANGE_M = 60.0
  BESIDE_M = 12.0       # the corner radar loses a car at our front bumper
  JUMP_M = 15.0
  FORGET_M = 200.0

  def __init__(self):
    self.gap = None     # metres behind us
    self.speed = 0.0
    self.nearest = None
    self.last = -math.inf

  def update(self, now, v_ego, left_leads, radar_ok, moved):
    elapsed, self.last = now - self.last, now
    if moved or not math.isfinite(v_ego):
      self.gap = self.nearest = None
      return
    if self.gap is not None:
      self.gap += (v_ego - self.speed) * min(elapsed, 0.5)
      if not 0.0 <= self.gap <= self.FORGET_M:
        self.gap = None  # far behind, or beside us again where the sensors see it
    if not radar_ok:
      self.nearest = None  # a dropout is no evidence
      return
    before = self.nearest
    self.nearest = min(((d, v) for d, v in left_leads if math.isfinite(d) and math.isfinite(v) and 0.0 <= d < self.RANGE_M), default=None)
    if before and before[0] < self.BESIDE_M and before[1] < 0.0 and (self.nearest is None or self.nearest[0] > before[0] + self.JUMP_M):
      self.gap, self.speed = 0.0, v_ego + before[1]
