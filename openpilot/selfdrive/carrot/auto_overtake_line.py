"""lfa2 AutoOvertake: the colour that the car's camera reports for one lane line, when it changes its mind.

On a white dashed line the code can jump between white and yellow. "Ready" and "no lane on the left" then took turns on the
screen, and a single yellow frame while the indicator flashed ended the attempt for a minute. A line that is reported in both
colours is unclear for WINDOW_S: one steady text and no start. It counts as white only when it mostly is and cars of our own
direction were seen in the lane behind it.

On a motorway the median and the edge are never dashed: a dashed line that is reported in both colours has a lane behind it,
also at night when nobody is there to be seen. Solid is solid in every colour, and a line that is only ever yellow is the end.
"""
import math
from collections import deque

DASHED = (10, 15)        # white dashed or inner-dashed
YELLOW = 20
UNCLEAR = -2
WINDOW_S = 4.0
WHITE_SHARE = 0.7
YELLOW_RUN_S = 0.8       # yellow without interruption is no slip any more
LANE_SEEN_S = 60.0       # since a car drove our way in that lane
OWN_WAY_MPS = 8.0
SOLID = 11
MEMORY_S = 30.0          # how long the colours of the dashes are remembered
WHITE_MIN_S = 1.0        # seen white for so long in all
WHITE_MIN_SHARE = 0.2
SOLID_SHARE = 0.1
SOLID_RUN_S = 0.3
LANE_KEPT_S = 60.0       # a solid yellow line soon after the dashes: no crossing here, but not the end of the road either


def dashed(raw):
  """White or yellow dashes."""
  return raw // 10 in (1, 2) and raw % 10 in (0, 5)


class LineColour:
  def __init__(self):
    self.raw = self.code = -1
    self.reset()

  def reset(self):
    """Another lane: other lines."""
    self.seen = deque()          # (time, is it yellow)
    self.lane_seen = float("-inf")
    self.yellow_since = None
    self.marks = deque()         # (time, is it solid)
    self.solid_since = None
    self.solids = 0
    self.white_s = self.yellow_s = 0.0
    self.last = self.lane_at = self.last_mark = self.last_white = float("-inf")

  def update(self, now, raw, v_ego, cars, changing, ours=False, motorway=False):
    """ours: we came from the lane behind this line ourselves."""
    # Lost markings or a gap in updates must not carry another road's colours forward.
    if not 0. <= now - self.last_mark <= WINDOW_S:
      self.reset()
    if raw // 10 in (1, 2):
      self.last_mark = now
    self._update_colour(now, raw, v_ego, cars, changing, ours)
    if raw in DASHED:
      self.last_white = now
    if self._lane_behind(now, raw) and motorway:
      self.code = DASHED[0]
    if self.code in DASHED:
      self.lane_at = now
    elif motorway and raw // 10 == 2 and raw % 10 == 1 and now - self.lane_at <= LANE_KEPT_S:
      self.code = SOLID

  def sustained_yellow(self, now):
    return self.yellow_since is not None and now - self.yellow_since >= YELLOW_RUN_S

  def steady(self, now, raw):
    """For the lane count: yellow only where it is not a slip of the camera."""
    if self.sustained_yellow(now):
      return raw
    return self.code if raw // 10 == 2 and self.code in (DASHED[0], SOLID) and 0.0 <= now - self.last <= 0.5 else raw

  def _lane_behind(self, now, raw):
    """Dashes in both colours, or yellow ones with a car driving our way beyond them."""
    elapsed, self.last = min(max(now - self.last, 0.0), 0.2), now
    if raw // 10 not in (1, 2):
      self.solid_since = None
      return False
    solid = not dashed(raw)
    self.marks.append((now, solid))
    self.solids += solid
    while not 0.0 <= now - self.marks[0][0] <= WINDOW_S:
      self.solids -= self.marks.popleft()[1]
    self.solid_since = (self.solid_since if self.solid_since is not None else now) if solid else None
    if not solid:
      keep = math.exp(-elapsed / MEMORY_S)
      self.white_s = self.white_s * keep + elapsed * (raw // 10 == 1)
      self.yellow_s = self.yellow_s * keep + elapsed * (raw // 10 == 2)
    elif now - self.solid_since >= SOLID_RUN_S - 1e-6:
      return False
    both = self.white_s >= WHITE_MIN_S and self.white_s >= WHITE_MIN_SHARE * (self.white_s + self.yellow_s)
    return (now - self.last_white <= WINDOW_S and (both or now - self.lane_seen <= LANE_SEEN_S)
            and self.solids <= SOLID_SHARE * len(self.marks))

  def _update_colour(self, now, raw, v_ego, cars, changing, ours):
    if changing:
      self.reset()
    self.raw = self.code = raw
    if ours or any(v_ego + v_rel >= OWN_WAY_MPS for _, v_rel in cars):
      self.lane_seen = now
    yellow = raw // 10 == 2
    self.yellow_since = (self.yellow_since if self.yellow_since is not None else now) if yellow else None
    if yellow or raw in DASHED:
      self.seen.append((now, yellow))
    while self.seen and not 0.0 <= now - self.seen[0][0] <= WINDOW_S:
      self.seen.popleft()
    if not (yellow or raw in DASHED):
      return  # solid, blue or unknown: as reported
    colours = [c for _, c in self.seen]
    flips = sum(a != b for a, b in zip(colours, colours[1:], strict=False))
    if flips == 0 or self.sustained_yellow(now):
      return
    white = colours.count(False) / len(colours)
    if now - self.lane_seen <= LANE_SEEN_S and white >= WHITE_SHARE:
      self.code = DASHED[0]
    elif white <= 1.0 - WHITE_SHARE:
      self.code = YELLOW         # a yellow line with a white frame now and then
    else:
      self.code = UNCLEAR
