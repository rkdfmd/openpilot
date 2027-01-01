"""How long a condition has held, for the return of lfa2 AutoOvertake.

A radar track, a line colour or a corner distance that is wrong for a frame or two must not start the whole wait again:
with one every second the return would never come, while the screen changes between its texts. A short interruption only
pauses the time and costs a multiple of itself, so a car that is seen again and again still holds the return.
"""
import math

SHORT_S = 0.3
COST = 3.0
MAX_STEP_S = 0.2


class Steady:
  def __init__(self):
    self.last = -math.inf
    self.reset()

  def reset(self):
    self.time = 0.0
    self.good = False
    self.bad_since = None

  @property
  def interrupted(self):
    """Only for a moment so far."""
    return self.bad_since is not None and self.time > 0.0

  def update(self, now, ok, firm=False):
    """firm: what is wrong is certain, like a lit blind spot."""
    elapsed, self.last = min(max(now - self.last, 0.0), MAX_STEP_S), now
    if ok:
      self.time += elapsed if self.good else 0.0  # from the first good frame on, as a time stamp would count
      self.good, self.bad_since = True, None
      return self.time
    self.good = False
    if self.bad_since is None:
      self.bad_since = now
    self.time = 0.0 if firm or now - self.bad_since >= SHORT_S - 1e-6 else max(0.0, self.time - COST * elapsed)
    return self.time
