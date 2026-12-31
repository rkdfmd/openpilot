"""Which lane are we in? For lfa2 AutoOvertake, from the model's own lane lines.

The lane change state machine only tells that a change ran, not that the car really changed lanes: the model may not
follow the request, a change cancelled close to the line may still end up across it, and the driver can steer back by
hand without the indicator. AutoOvertake must know, or it forgets to return or returns from the wrong lane.
"""
import math
from collections import deque
from dataclasses import dataclass

NEAR_M = 1.0      # the car centre came this close to the line, then the model relabelled it
JUMP_M = 1.5      # and the next line further out took its place (same rule as DesireHelper's LaneCrossing)
OTHER_JUMP_M = 1.0  # while the line on the other side came closer
WINDOW_S = 0.3         # the relabel is spread over 2-3 frames; the car itself cannot move JUMP_M in this time
UNCLEAR_MAX_S = 1.0   # too short to cross unseen from NEAR_M on one side to NEAR_M on the other


class LanePosition:
  def __init__(self):
    self.samples = deque()
    self.start(0)

  def start(self, shift):
    """A new change begins; `shift` lanes from the home lane, negative = left."""
    self.shift = shift
    self.sure = True              # no longer stretch without clear lane lines since then
    self.unclear_since = None
    self.unclear = False
    self.closest = [math.inf, math.inf]
    self.seen = False

  def update(self, now, left, right, sure):
    """Distances from the car centre to the left and right line of the current lane."""
    if not all(isinstance(v, (int, float)) and math.isfinite(v) for v in (left, right)):
      self.sure = False
      self.unclear = True
      self.samples.clear()
      return
    if sure:
      self.unclear_since = None
    elif self.unclear_since is None:
      self.unclear_since = now
    self.unclear = self.unclear_since is not None and now - self.unclear_since > UNCLEAR_MAX_S
    if self.unclear:
      self.sure = False
    self.seen = True
    self.closest = [min(self.closest[0], left), min(self.closest[1], right)]
    while len(self.samples) > 1 and now - self.samples[1][0] > WINDOW_S:  # always keep one earlier frame
      self.samples.popleft()
    self.samples.append((now, left, right))
    lefts, rights = [s[1] for s in self.samples], [s[2] for s in self.samples]
    if min(lefts) < NEAR_M and left - min(lefts) > JUMP_M and max(rights) - right > OTHER_JUMP_M:
      self._crossed(-1)
    elif min(rights) < NEAR_M and right - min(rights) > JUMP_M and max(lefts) - left > OTHER_JUMP_M:
      self._crossed(1)

  def _crossed(self, step):
    """Keep this frame: the labels may jump straight back, which has to count as a crossing back."""
    self.shift += step
    self.samples = deque([self.samples[-1]])

  def stayed(self, direction):
    """True only with clear lines all along that never came near: the car did not leave its lane."""
    return self.seen and self.sure and self.closest[0 if direction == "left" else 1] >= NEAR_M


@dataclass
class _Lane:
  added: bool = False             # it began beside us
  metres: float = 0.0
  seen: float = -math.inf         # its line was dashed at this time
  used: float = 0.0               # seconds with a car driving there
  used_at: float = -math.inf
  need: float = 0.0               # metres to drive beside it
  known: bool = False             # it has counted as a lane of the road before


class RightLane:
  """Is the lane on the right an ordinary, open lane of the road?

  An exit, merging, climbing or shoulder lane looks like any other empty lane behind a dashed line, but it began a short
  while ago, often where nothing had been to the right of us before. A shoulder lane may go on for long, but nobody uses
  it while it is closed. Remembered per lane, so that a pass on the left does not start it all over again.
  """
  SEEN_M = 1500.0   # driven beside it: longer than most of them
  ADDED_M = 10000.0 # the same for a lane that began beside us: climbing lanes
  AGAIN_M = 800.0   # a known lane that stayed in view beside a solid line (bridge, tunnel, junction): longer than an exit
  ABSENT_S = 2.0    # neither a lane nor a car to be seen beyond the solid line
  GAP_S = 2.0       # a worn line or a single wrong reading
  AWAY_S = 60.0     # in another lane this long: the road may have changed
  USED_S = 3.0
  UNUSED_S = 600.0  # nobody there for this long: it may be closed by now

  def __init__(self):
    self.lanes = {}               # 0: the lane beside us where we began, +1: one further to the right
    self.index = 0
    self.arrived = self.last = -math.inf
    self.absent_since = None
    self.absent = False

  @property
  def remaining(self):
    """Metres still to drive beside it until it counts as a lane of the road."""
    lane = self.lanes.get(self.index, _Lane())
    return max(0.0, (lane.need or self.SEEN_M) - lane.metres)

  def _own_lane(self, now, elapsed, v_ego, moving):
    """The lane that we drive in is a lane of the road as well: remember it for the time after a move to the left."""
    if moving or not (0.0 < elapsed < 0.5 and math.isfinite(v_ego)):
      return
    lane = self.lanes.get(self.index - 1)
    if lane is None or now - lane.seen > self.AWAY_S:
      lane = self.lanes[self.index - 1] = _Lane(need=self.SEEN_M)
    lane.seen = lane.used_at = now
    lane.metres += max(0.0, v_ego) * elapsed
    lane.known |= lane.metres >= lane.need
    lane.used += elapsed

  @property
  def in_use(self):
    return self.lanes.get(self.index, _Lane()).used >= self.USED_S

  def update(self, now, v_ego, dashed, visible, traffic, step=0, changing=False, lost=False):
    """`step`: lanes crossed in this frame. `lost`: no clear lines for so long that we may be in another lane."""
    elapsed, self.last = now - self.last, now
    if lost:
      self.lanes.clear()
    if step:
      self.index += step
      self.arrived = now
    if step or lost or changing:
      self.absent_since, self.absent = None, False
    self._own_lane(now, elapsed, v_ego, changing or lost)
    if not dashed:
      if visible or traffic or changing:  # a truck may hide the outer line
        self.absent_since = None
      elif self.absent_since is None:
        self.absent_since = now
      self.absent |= self.absent_since is not None and now - self.absent_since >= self.ABSENT_S
      return
    lane = self.lanes.get(self.index)
    if lane is None or now - lane.seen > self.AWAY_S or now - max(lane.seen, self.arrived) > self.GAP_S:
      known = lane is not None and lane.known and now - lane.seen <= self.AWAY_S
      if known:
        need = self.SEEN_M if self.absent else self.AGAIN_M
      else:
        need = self.ADDED_M if self.absent else self.SEEN_M
      lane = self.lanes[self.index] = _Lane(added=self.absent and not known, need=need, known=known)
    self.absent_since, self.absent = None, False
    lane.seen = now
    if changing or not (0.0 < elapsed < 0.5 and math.isfinite(v_ego)):
      return
    lane.metres += max(0.0, v_ego) * elapsed
    lane.known |= lane.metres >= lane.need
    if traffic:
      lane.used += elapsed
      lane.used_at = now
    elif now - lane.used_at > self.UNUSED_S:
      lane.used = 0.0
