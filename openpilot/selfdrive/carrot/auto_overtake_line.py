"""lfa2 AutoOvertake: the colour that the car's camera reports for one lane line, when it changes its mind.

On a white dashed line the code can jump between white and yellow. "Ready" and "no lane on the left" then took turns on the
screen, and a single yellow frame while the indicator flashed ended the attempt for a minute. A line that is reported in both
colours is unclear for WINDOW_S: one steady text and no start. It counts as white only when it mostly is and cars of our own
direction were seen in the lane behind it. The change itself never begins on a yellow frame: DesireHelper checks the line too.
"""
from collections import deque

DASHED = (10, 15)        # white dashed or inner-dashed
YELLOW = 20
UNCLEAR = -2
WINDOW_S = 4.0
WHITE_SHARE = 0.7
YELLOW_RUN_S = 0.8       # yellow without interruption is no slip any more
LANE_SEEN_S = 60.0       # since a car drove our way in that lane
OWN_WAY_MPS = 8.0


class LineColour:
  def __init__(self):
    self.raw = self.code = -1
    self.reset()

  def reset(self):
    """Another lane: other lines."""
    self.seen = deque()          # (time, is it yellow)
    self.lane_seen = float("-inf")
    self.yellow_since = None

  def update(self, now, raw, v_ego, cars, changing, ours=False):
    """ours: we came from the lane behind this line ourselves."""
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
    lasting = yellow and now - self.yellow_since >= YELLOW_RUN_S
    if flips == 0 or lasting:
      return
    white = colours.count(False) / len(colours)
    if now - self.lane_seen <= LANE_SEEN_S and white >= WHITE_SHARE:
      self.code = DASHED[0]
    elif white <= 1.0 - WHITE_SHARE:
      self.code = YELLOW         # a yellow line with a white frame now and then
    else:
      self.code = UNCLEAR
