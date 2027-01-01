"""lfa2: "정지합니다" and "출발합니다" also with a car ahead, where the planner's own signal notices stay silent.

This only speaks. What the car does for the light or behind the lead is decided elsewhere.
"""
import math

RED_FRAMES = 18            # 0.9 s, as long as a stop without a lead has to last before it is announced
OWN_STOP_FRAMES = 30       # the planner stops for the light itself and announces that; this only fills in
GAP_FRAMES = 10
LEAD_FRAMES = 10
LEAD_STOPPED = 1.0         # m/s
LEAD_NEAR_SPEED = 10.0     # we are about to stop as well
DROVE = 7.0                # a stop after driving, not the next step in a queue
MOVING = 1.0
STANDING = 0.1
DEPARTED = 0.5
STAND_S = 3.0              # behind a lead every creep in a queue would be a departure
GREEN_FRAMES = 6
WAIT_S = 1.5               # for another sound to end; later the words are no longer true
REPEAT = 3                 # tolerate lost plans
STOP_AGAIN_S = 5.0
GO_AGAIN_S = 10.0


class SignalVoice:
  def __init__(self):
    self.stop_at = self.go_at = -math.inf
    self.reset()

  def reset(self):
    self.repeat = 0
    self.red = self.lost = self.green = 0
    self.said = False            # the stop for this light was announced
    self.stood_at = None
    self.stood = False           # long enough
    self.wait_until = -math.inf  # "go" is due
    self.drove = False
    self.behind = 0

  # Behind a car the model plans for that car and does not tell whether there is a light. "정지합니다" is true all the same.
  def update(self, now, v_ego, red, green, *, held, audible, own_stop=False, stops_behind_lead=False, stop_spoken=False, go_spoken=False):
    """Return (say stop, say go) for this frame. held: the car will not move off by itself."""
    self.red, self.lost = (self.red + 1, 0) if red else (self.red, self.lost + 1)
    if self.lost > GAP_FRAMES:
      self.red = 0
    self.green = self.green + 1 if green else 0
    self.drove |= v_ego > DROVE
    self.behind = self.behind + 1 if stops_behind_lead and self.drove and v_ego < LEAD_NEAR_SPEED else 0
    if stop_spoken:
      self.said, self.stop_at = True, now

    say_stop = False
    certain = red and self.red >= (OWN_STOP_FRAMES if own_stop else RED_FRAMES) or self.behind >= LEAD_FRAMES
    if (not self.said and certain and v_ego > MOVING and audible and now - self.stop_at >= STOP_AGAIN_S):
      self.said, self.stop_at, say_stop = True, now, True

    if v_ego < STANDING:
      self.stood_at = now if self.stood_at is None else self.stood_at
      self.stood |= now - self.stood_at >= STAND_S
    light = self.said or self.stood
    leaving = not held and (v_ego > DEPARTED and self.stood_at is not None or self.green >= GREEN_FRAMES and (self.stood_at is None or self.stood))
    if go_spoken:
      self.reset()
      self.wait_until = now + WAIT_S
    elif light and leaving:
      due = self.said or now - self.go_at >= GO_AGAIN_S
      self.reset()
      self.wait_until = now + WAIT_S if due else -math.inf
    elif v_ego > DEPARTED:
      self.stood_at, self.stood = None, False
      if self.said and self.lost > 60 and v_ego > DROVE:
        self.said = False        # the light went out of sight without a stop

    if held or red or stops_behind_lead:
      self.wait_until, self.repeat = -math.inf, 0
    elif audible and now <= self.wait_until:
      self.wait_until, self.repeat, self.go_at = -math.inf, REPEAT, now
    say_go = self.repeat > 0
    self.repeat = max(0, self.repeat - 1)
    return say_stop, say_go
