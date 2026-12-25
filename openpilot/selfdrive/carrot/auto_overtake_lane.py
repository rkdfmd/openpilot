"""Which lane are we in? For lfa2 AutoOvertake, from the model's own lane lines.

The lane change state machine only tells that a change ran, not that the car really changed lanes: the model may not
follow the request, a change cancelled close to the line may still end up across it, and the driver can steer back by
hand without the indicator. AutoOvertake must know, or it forgets to return or returns from the wrong lane.
"""
import math
from collections import deque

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
    self.closest = [math.inf, math.inf]
    self.seen = False

  def update(self, now, left, right, sure):
    """Distances from the car centre to the left and right line of the current lane."""
    if not all(isinstance(v, (int, float)) and math.isfinite(v) for v in (left, right)):
      self.sure = False
      self.samples.clear()
      return
    if sure:
      self.unclear_since = None
    elif self.unclear_since is None:
      self.unclear_since = now
    elif now - self.unclear_since > UNCLEAR_MAX_S:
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
