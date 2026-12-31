"""Does the lane on the right go on? For lfa2 AutoOvertake: never move into a lane that ends or becomes an exit ahead.

Three sources, each of which can only advise against the lane:
- the stock navigation map: fewer lanes from there on (opendbc lane_ends.py), and exits that leave to the right
- the lane arrows of the navigation app: the rightmost lanes do not go straight on
- the camera: the lane or the road beside it gets too narrow
"""
import math
from dataclasses import dataclass

from openpilot.selfdrive.carrot.lane_guide import EDGE_STD_MAX

MAP_M = 1500.0            # a move right is for longer than a moment
EXIT_M = 800.0            # the exit lane has begun by then, or is about to
ARROWS_M = 1000.0
HOME_M = 500.0            # returning to the lane we came from: only when it is about to end
STUB, FEWER_LANES, TO_THE_RIGHT = 1, 3, 2   # vehicleNaviExitPoints
CAMERA_M = (30.0, 90.0)   # nearer is checked with the width of the lane, farther the lines are a guess
NARROW_M = 2.0            # the outer line is not certain that far: only what can be no lane any more
LINE_PROB = 0.5
STRAIGHT_BIT = 0x08       # in the app's lane arrows
CAMERA_S = 0.5            # seen for so long
CAMERA_KEEP_S = 3.0       # and remembered for so long


@dataclass(frozen=True)
class RightRoad:
  end_m: float = math.inf        # the next place where the lane beside us may end or leave the road
  home_end_m: float = math.inf   # the same for returning to it


def map_end(points):
  """(fewer lanes, exit to the right) ahead in metres."""
  def nearest(limit, wanted):
    return min((float(p.distance) for p in points if wanted(p) and 0.0 < float(p.distance) <= limit), default=math.inf)
  return nearest(MAP_M, lambda p: p.source == FEWER_LANES), nearest(EXIT_M, lambda p: p.source == STUB and p.side == TO_THE_RIGHT)


def arrows_end(points, driven, lanes_right):
  """The lanes on the far right that do not go straight on. `lanes_right`: the fewest lanes there may be to our right."""
  for point, end in points:
    if 0.0 < end - driven <= ARROWS_M:
      straight = [i for i, turns in enumerate(point.turns) if turns & STRAIGHT_BIT]
      if straight and max(1, lanes_right) <= point.count - 1 - straight[-1]:
        return end - driven
  return math.inf


def camera_end(model):
  """Where the camera sees no room for a lane beside ours any more."""
  lines, edges = model.laneLines, model.roadEdges
  probs, stds = list(model.laneLineProbs), list(model.roadEdgeStds)
  if len(lines) < 4 or len(probs) < 4 or probs[2] < LINE_PROB:
    return math.inf
  xs, inner = list(lines[2].x), list(lines[2].y)
  borders = [lines[3].y] if probs[3] >= LINE_PROB else []
  if len(edges) == 2 and len(stds) == 2 and stds[1] <= EDGE_STD_MAX:
    borders.append(edges[1].y)
  return min((x for border in borders if len(border) == len(xs) for x, a, b in zip(xs, inner, border, strict=True)
              if CAMERA_M[0] <= x <= CAMERA_M[1] and b - a < NARROW_M), default=math.inf)


class RightLaneAhead:
  def __init__(self):
    self.since = None
    self.until = -math.inf
    self.seen_m = math.inf

  def update(self, now, exit_points, model, arrow_points=(), driven=0.0, lanes_right=0):
    seen = camera_end(model)
    if not math.isfinite(seen):
      self.since = None
    elif self.since is None:
      self.since = now
    if self.since is not None and now - self.since >= CAMERA_S:
      self.until, self.seen_m = now + CAMERA_KEEP_S, seen
    camera = self.seen_m if now < self.until else math.inf
    fewer, leaving = map_end(exit_points)
    arrows = arrows_end(arrow_points, driven, lanes_right)
    home = min(fewer, arrows, camera)
    return RightRoad(min(home, leaving), home if home <= HOME_M else math.inf)
