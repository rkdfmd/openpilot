"""Lane guidance of the navigation app, joined with what the camera sees of the road (lfa2 LaneGuideMode).

The app tells how many lanes there are at the next point and which of them the route may use, not which lane we are in
(its currentLane has no documented meaning, so it is never used). Our lane comes from the edges of the road: beside the
yellow line or the median we are in the first lane, beside the right edge in the last one, and every line that the car
crosses from there on moves it by one. Both are kept as ranges, because a lane may still be added before the junction.
A decision counts only if it holds for every lane of the range: otherwise nothing changes for the car.

Lanes are counted from 0 on the left in the code and from 1 on screen.
"""
import math
from collections import deque
from dataclasses import dataclass

MANY = 99                 # no upper limit known
DASHED_LINES = (10, 15)   # white dashed or inner-dashed: a lane of our own direction lies behind it

# Directions in the app's turnInfo and available bits
LEFT_BITS = 0x01 | 0x02 | 0x04     # U-turn, left, toward left
RIGHT_BITS = 0x10 | 0x20           # toward right, right
ALL_BITS = 0x3f
RECOMMENDED = 0x80                 # etcInfo
MAX_LANES = 10

OBSERVE_S = 0.7           # an edge or a line must look the same this long
OBSERVE_GAP_S = 0.25
BESIDE_GAP_S = 0.5        # the lane next to ours may be hidden this long, e.g. by a dirty line
KEEP_HIGHWAY_M = 1500.0   # without a new sight of the edge the road may have gained or lost a lane by then
KEEP_CITY_M = 300.0
SHOULDER_LEFT_M = 2.0     # from the outermost line to the edge that the model sees
SHOULDER_RIGHT_M = 3.8    # motorway shoulders are nearly as wide as a lane
EDGE_ERROR_M = 0.4
EDGE_ERROR_RATIO = 0.1    # farther edges are less certain
EDGE_RANGE_M = 8.5        # and not used at all beyond this
EDGE_STD_MAX = 0.4
OUTER_SEEN = 0.5
OUTER_UNSEEN = 0.3
WIDTH_M = (2.6, 4.4)
OPENED_KEEP_M = 2000.0    # a lane that began beside us counts as new this long
ESTABLISHED_M = 500.0     # an exit lane is shorter than that

POCKET_CITY = (1, 1)      # lanes that may still begin on the left / right before the junction
POCKET_HIGHWAY = (0, 1)
TRUST_HIGHWAY_M = 2000.0  # farther ahead the road will have changed
TRUST_CITY_M = 700.0
SAME_POINT_M = 100.0      # the distances of the turn and of its lanes may differ


@dataclass(frozen=True)
class LanePoint:
  """One group of lane arrows ahead."""
  distance: float
  count: int
  recommended: tuple      # lanes that the route may use, the recommended ones only if the app marks some
  arrows: tuple           # direction bits of the route in every lane
  turns: tuple = ()       # every direction painted on the lane


def _ints(values, count):
  values = tuple(int(v) for v in values)
  return values if len(values) == count else None


def _plausible(turns):
  """Nobody turns right across the lanes on the right. Left of a left-turn lane there may be a lane for buses."""
  right = any(t & RIGHT_BITS and not t & ~RIGHT_BITS and any(0 < u and not u & RIGHT_BITS for u in turns[i + 1:]) for i, t in enumerate(turns))
  left = any(t & LEFT_BITS and not t & ~LEFT_BITS and sum(0 < u and not u & LEFT_BITS for u in turns[:i]) > 1 for i, t in enumerate(turns))
  return not right and not left


def lane_point(lane):
  """A usable LanePoint from a carrotNavi Lane, or None."""
  try:
    if not lane.meta.present or not lane.visible:
      return None
    count, distance = int(lane.count), float(lane.distanceM)
    turns, usable, extra = _ints(lane.turnInfo, count), _ints(lane.available, count), _ints(lane.etcInfo, count)
  except (AttributeError, TypeError, ValueError):
    return None
  if not 1 <= count <= MAX_LANES or distance <= 0 or turns is None or usable is None:
    return None
  if any(not 0 <= u <= ALL_BITS or not 0 <= t <= ALL_BITS or u & ~t for t, u in zip(turns, usable, strict=True)):
    return None
  if not _plausible(turns):
    return None
  lanes = tuple(i for i, u in enumerate(usable) if u)
  marked = tuple(i for i in lanes if extra is not None and 0 <= extra[i] <= 0xff and extra[i] & RECOMMENDED)
  return LanePoint(distance, count, marked or lanes, usable, turns) if lanes else None


def lane_points(navi):
  """All usable groups of a carrotNavi message, the nearest first."""
  try:
    status = navi.navigationStatus
    if not navi.connected or (status.meta.present and status.offRoute):
      return ()
    found = [lane_point(lane) for lane in (navi.laneCurrent, *navi.laneAhead)]
  except (AttributeError, TypeError, ValueError):
    return ()
  points = []
  for point in sorted((p for p in found if p is not None), key=lambda p: p.distance):
    if not points or point.distance - points[-1].distance > 1.0:  # the same group can be sent as current and ahead
      points.append(point)
  return tuple(points)


class _Side:
  """How many lanes lie on one side of ours: a range."""
  def __init__(self):
    self.forget()

  def forget(self):
    self.low, self.high = 0, MANY
    self.low_m = self.high_m = 0.0      # driven since they were last seen to hold
    self.opened_m = math.inf            # driven since a lane began beside us where the road had ended
    self.beside_m = 0.0                 # driven beside the lane next to ours
    self.beside_at = -math.inf          # when it was last seen
    self.window = deque()

  def crossed(self, step, now):
    """We are in another lane: `step` lanes more on this side."""
    self.low = max(0, self.low + step)
    self.high = self.high if self.high >= MANY else max(0, self.high + step)
    self.opened_m = math.inf
    # The lane that we have just left is no new one. On the other side it is one that we have not seen yet.
    self.beside_m, self.beside_at = (math.inf, now) if step > 0 else (0.0, -math.inf)
    self.window.clear()

  def update(self, now, metres, seen, keep_m):
    self.low_m += metres
    self.high_m += metres
    self.opened_m += metres
    if seen is not None and seen[0] >= 1:
      self.beside_at = now
    self.beside_m = self.beside_m + metres if now - self.beside_at <= BESIDE_GAP_S else 0.0
    if self.low_m > keep_m:
      self.low = 0
    if self.high_m > keep_m:
      self.high = MANY
    window = self.window
    if seen is not None:
      if window and now - window[-1][0] > OBSERVE_GAP_S:
        window.clear()
      window.append((now, *seen))
    while window and now - window[0][0] > OBSERVE_S + 0.1:
      window.popleft()
    if seen is None or window[-1][0] - window[0][0] < OBSERVE_S:
      return
    low, high = min(s[1] for s in window), max(s[2] for s in window)
    if low > self.high or high < self.low:  # not what we had remembered: believe the eyes
      if self.high == 0 and low >= 1:
        self.opened_m = 0.0
      self.low, self.high = low, high
      self.low_m = self.high_m = 0.0
      return
    if low >= self.low:
      self.low, self.low_m = low, 0.0
    if high <= self.high:
      self.high, self.high_m = high, 0.0


def _lanes_seen(line_raw, outer_prob, edge_m, width, shoulder_m):
  """(fewest, most) lanes beyond the line on one side of us as the camera sees them now, or None.

  The edge only limits them: bays, parked cars or the opposite direction may take up a part of the way to it.
  """
  colour, kind = divmod(line_raw, 10) if line_raw > 0 else (0, -1)
  if colour == 2:
    return 0, 0         # yellow: the centre line, the median or the kerb
  if colour == 3:
    return 0, 1         # blue: only a bus lane lies behind it, which the app may or may not count
  most = max(0, math.floor((edge_m * (1.0 + EDGE_ERROR_RATIO) + EDGE_ERROR_M) / width)) if edge_m is not None and 0.0 <= edge_m <= EDGE_RANGE_M else MANY
  if outer_prob >= OUTER_SEEN or line_raw in DASHED_LINES and most < MANY:
    return 1, max(1, most)
  if kind == 1 and outer_prob < OUTER_UNSEEN and edge_m is not None and edge_m <= shoulder_m + EDGE_ERROR_M:
    return 0, 0         # solid, no line beyond it and the edge of the road close by
  return (0, most) if most < MANY else None


@dataclass
class RoadView:
  """What the camera shows of our lane in this frame. Left and right alike."""
  now: float
  v_ego: float = 0.0
  highway: bool = False
  valid: bool = False
  line_raw: tuple = (-1, -1)
  outer_prob: tuple = (0.0, 0.0)
  edge_m: tuple = (None, None)      # from our line to the edge of the road
  width: float = 3.5
  step: int = 0                     # lanes crossed in this frame, negative = left
  lost: bool = False                # we may have changed lanes unseen
  left_conflict: bool = False       # yellow contradicts the lane number or road shape


class EgoLane:
  def __init__(self):
    self.left, self.right = _Side(), _Side()
    self.last = -math.inf

  def forget(self):
    self.left.forget()
    self.right.forget()

  def update(self, view: RoadView):
    elapsed, self.last = view.now - self.last, view.now
    if view.lost or elapsed > 1.0:
      self.forget()
    if view.step:
      self.left.crossed(view.step, view.now)
      self.right.crossed(-view.step, view.now)
    metres = max(0.0, view.v_ego) * elapsed if 0.0 < elapsed <= 1.0 and math.isfinite(view.v_ego) else 0.0
    keep_m = KEEP_HIGHWAY_M if view.highway else KEEP_CITY_M
    width = min(max(view.width, WIDTH_M[0]), WIDTH_M[1])
    for i, (side, shoulder) in enumerate(((self.left, SHOULDER_LEFT_M), (self.right, SHOULDER_RIGHT_M))):
      observe = view.valid and not view.step and not (i == 0 and view.left_conflict)
      seen = _lanes_seen(view.line_raw[i], view.outer_prob[i], view.edge_m[i], width, shoulder) if observe else None
      side.update(view.now, metres, seen, keep_m)

  def index(self, count, highway):
    """(lowest, highest) lane of ours at a point ahead with `count` lanes, or None if it does not fit the road."""
    pockets = POCKET_HIGHWAY if highway else POCKET_CITY
    left, right = self.left, self.right
    # A lane that has just begun may be an earlier exit or turning lane: gone at the point, or not counted there.
    left_low, right_low = (side.low - (side.low > 0 and side.opened_m <= OPENED_KEEP_M) for side in (left, right))
    low = max(left_low, count - 1 - right.high - pockets[1] if right.high < MANY else 0)
    high = min(left.high + pockets[0] if left.high < MANY else count - 1, count - 1 - right_low)
    return (max(0, low), high) if low <= high else None

  def right_goes_on(self):
    """There is a lane on our right that is not just an exit lane."""
    return self.right.low >= 2 or self.right.beside_m >= ESTABLISHED_M

  def surely_not_last(self, count, highway):
    """The app counts at least one more lane on our right."""
    return self.left.high + (POCKET_HIGHWAY if highway else POCKET_CITY)[0] < count - 1


@dataclass(frozen=True)
class Guide:
  """The decision for the nearest point that matters. `need`: lanes to move, negative = left, 0 = none or unknown."""
  point: LanePoint | None = None
  lane: tuple | None = None   # our lane there, a range
  need: int = 0
  stay: bool = False          # surely in a lane that the route may use
  by_turn: bool = False       # no lane data: a left turn ahead needs the leftmost lane

  @property
  def distance(self):
    return self.point.distance if self.point else math.inf


def _judge(point, lane):
  """(need, stay) for a point, only as far as it holds for every lane that may be ours."""
  low, high = lane
  if low > max(point.recommended):
    return max(point.recommended) - low, False
  if high < min(point.recommended):
    return min(point.recommended) - high, False
  if all(i in point.recommended for i in range(low, high + 1)):
    return 0, True
  if low == high:  # between two recommended lanes: the nearer one, the left one on a draw
    target = min(point.recommended, key=lambda i: (abs(i - low), i))
    return target - low, False
  return 0, False


def _against_turn(point, turn_info, turn_distance):
  """The lanes lead to the other side than the turn at the same place: one of both is wrong."""
  if abs(point.distance - turn_distance) > SAME_POINT_M or turn_info not in (1, 2, 3, 4):
    return False
  against = LEFT_BITS if turn_info in (2, 4) else RIGHT_BITS
  return all(not point.arrows[i] & ~against for i in point.recommended)


def decide(points, ego: EgoLane, highway, turn_info=-1, turn_distance=0.0):
  """What the lane guidance means for us now."""
  reach = TRUST_HIGHWAY_M if highway else TRUST_CITY_M
  first = None
  for point in points:
    if point.distance > reach or _against_turn(point, turn_info, turn_distance):
      break
    lane = ego.index(point.count, highway)
    if lane is None:
      return first or Guide(point)
    need, stay = _judge(point, lane)
    guide = Guide(point, lane, need, stay)
    if first is None:
      first = guide
      if need or not stay:
        return guide
    elif need:
      # Prepare for the next point only if the way there does not leave the lanes of the first one.
      step = 1 if need > 0 else -1
      nearest = first.lane[0] + step, first.lane[1] + step
      return guide if all(i in first.point.recommended for i in nearest) else first
    else:
      return first
  if first is not None:
    return first
  if not points and turn_info == 1 and not highway and 0 < turn_distance <= TRUST_CITY_M:
    # A left turn starts from the leftmost lane; which other lanes may turn as well is not known.
    point = LanePoint(turn_distance, 0, (0,), ())
    left = ego.left
    return Guide(point, (left.low, left.high), -left.low if left.low > 0 else 0, left.high == 0, by_turn=True)
  return Guide()


def keeps_right_change_away(guide: Guide, ego: EgoLane, highway):
  """An automatic change to the right would only leave a lane that leads there already."""
  if guide.point is None or guide.by_turn or guide.lane is None:
    return False
  if guide.need < 0:
    return True   # our lanes are farther left
  low, high = guide.lane
  count, lanes = guide.point.count, range(low, high + 1)
  if not guide.stay or high >= count - 1 or not all(guide.point.arrows[i] & RIGHT_BITS for i in lanes):
    return False
  # In the last lane it is needed for the exit lane that begins beside us, which the app may not count. And if our lane also
  # goes straight on, its arrow may only stand for that exit lane, which we cannot always see from here.
  if not guide.point.turns or any(guide.point.turns[i] & ~RIGHT_BITS for i in lanes):
    return False
  return ego.right_goes_on() or ego.surely_not_last(count, highway)


def lanes_text(lanes):
  """1 / 1·2 / 2~4, as counted on the road."""
  numbers = [i + 1 for i in lanes]
  if len(numbers) > 2 and numbers == list(range(numbers[0], numbers[-1] + 1)):
    return f"{numbers[0]}~{numbers[-1]}"
  return "·".join(map(str, numbers))


def guide_text(guide: Guide):
  """The line on screen, "" without lane guidance."""
  point = guide.point
  if point is None:
    return ""
  if guide.by_turn:
    return "" if guide.stay else "좌회전: 왼쪽 끝 차로로" if guide.need else ""
  wanted = lanes_text(point.recommended)
  if len(point.recommended) == point.count:
    wanted = "모두"
  if guide.lane is None or guide.lane[1] - guide.lane[0] >= point.count - 1 and point.count > 1:
    return f"권장 {wanted}/{point.count}차로 (현재 차로 모름)"
  low, high = guide.lane
  ours = f"{low + 1}" if low == high else f"{low + 1}~{high + 1}"
  if guide.stay:
    return f"현재 {ours}/{point.count}차로 (권장 차로)"
  way = f" ({'왼쪽' if guide.need < 0 else '오른쪽'} {abs(guide.need)}칸)" if guide.need else ""
  return f"현재 {ours}/{point.count}차로, 권장 {wanted}차로{way}"
