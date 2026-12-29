"""lfa2: notice a red light sooner and brake for it evenly. Extends the model based stop of CarrotPlanner."""
import math

import numpy as np

from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL

CONFIRM_FRAMES = 6         # 0.3 s
MIN_SPEED = 20 * CV.KPH_TO_MS
MAX_KPH = 92.0             # check_model_stopping sees no red light above 82
MAX_SIDE_M = 5.0
SPEED_BP_KPH, RANGE_M = [60., 80., 90.], [120., 150., 175.]

FULL_STOP_RATIO = 0.5      # the plan loses more than half of the speed within its 10 s
LEAD_MIN_SPEED = 5.0       # a lead that drives on, rather than one that stops for the same light
LEAD_BRAKING = -0.7
LEAD_KEEP_SPEED = 3.0
LEAD_KEEP_BRAKING = -1.2

SEEN_BP, GAP_FRAMES = [18, 28], [0, 10]  # a red light seen for 1.4 s may be lost for 0.5 s. A shorter one can be a false plan.
KNOWN_MAX = 60             # after a longer loss a light that comes back within 1.6 s continues the same stop
SETTLE_FRAMES = 18         # and the distance filters of CarrotPlanner need 0.9 s to forget the plan to go on

EASY_DECEL = 0.5           # less than this needs no brake yet
EARLY_MAX_DECEL = 2.0
STOP_MARGIN_M = 2.0
MIN_DISTANCE = 15.0
JERK_BP, JERK = [1.2, 2.0], [1.0, 2.0]  # faster when the light was noticed late


class RedLightWatch:
  """The model's plan to stop where check_model_stopping looks away: a lead that drives on through the light, 82-92 km/h,
  and a car that already slows down for something else."""

  def __init__(self):
    self.frames = 0
    self.lead_goes_on = False
    self.seen = self.lost = self.known = 0
    self.since_lost = SETTLE_FRAMES
    self.holding = self.resumed = False

  def update(self, stop_sign, v0, v_end, stop_x, side, a_ego, lead, stopping=False):
    """Return whether the plan stops for a red light. stop_sign is the answer of check_model_stopping."""
    kph = v0 * CV.MS_TO_KPH
    slow, end = (1., max(v0 * FULL_STOP_RATIO, 3.)) if stopping else (MIN_SPEED, v0 * FULL_STOP_RATIO)
    stops = (v0 > slow and kph < MAX_KPH and v_end < end and abs(side) < MAX_SIDE_M
             and 0. < stop_x < np.interp(kph, SPEED_BP_KPH, RANGE_M))
    self.frames = self.frames + 1 if stops else 0
    firm = self.frames >= CONFIRM_FRAMES

    if not lead.status:
      self.lead_goes_on = False
    elif self.lead_goes_on:
      self.lead_goes_on = lead.vLead > LEAD_KEEP_SPEED and lead.aLeadK > LEAD_KEEP_BRAKING
    else:
      self.lead_goes_on = bool(firm and lead.vLead > max(LEAD_MIN_SPEED, 2. * v_end) and lead.aLeadK > LEAD_BRAKING)

    if stop_sign or not firm:
      return bool(stop_sign)
    # While we already brake the model tends to continue that braking. Only a plan that needs more of it is a red light.
    if not stopping and a_ego < -1. and v0 * v0 / (2. * stop_x) < -a_ego + 0.3:
      return False
    return not lead.status or self.lead_goes_on

  def hold(self, stopping, red):
    """Keep the stop, and its last distance, while the model loses the light for a moment."""
    self.resumed = bool(stopping and red and not self.seen and self.known >= SEEN_BP[1])
    if red and stopping:
      self.seen, self.lost = SEEN_BP[1] if self.resumed else self.seen + 1, 0
      self.since_lost = 0 if self.resumed else self.since_lost + 1
      self.known = min(max(self.known, self.seen), KNOWN_MAX)
    else:
      # Only a stop that has been held all the time still has a distance to hold.
      held = stopping and self.lost < int(np.interp(self.seen, SEEN_BP, GAP_FRAMES))
      self.seen, self.lost = (self.seen, self.lost + 1) if held else (0, 0)
      self.since_lost = 0 if held else SETTLE_FRAMES
      self.known = self.known if held else max(0, self.known - 1)
    self.holding = self.since_lost < SETTLE_FRAMES
    return self.holding


class EvenStop:
  """The MPC waits until its own braking distance is reached and then brakes hardest at the start. Begin at once with the even
  deceleration that the stop needs. This only adds braking."""

  def __init__(self):
    self.floor = None

  def reset(self):
    self.floor = None

  def apply(self, a_target, a_ego, v_ego, distance, lost=False):
    if not all(map(math.isfinite, (a_target, a_ego, v_ego, distance))) or distance < MIN_DISTANCE:
      self.floor = None
      return a_target
    even = v_ego * v_ego / (2. * (distance - STOP_MARGIN_M))
    if even < EASY_DECEL and self.floor is None:
      return a_target
    start = min(a_ego, 0.) if self.floor is None else self.floor
    if lost:  # Not braking harder for a light that the model does not see at this moment.
      return a_target if self.floor is None else min(a_target, self.floor)
    step = float(np.interp(even, JERK_BP, JERK)) * DT_MDL
    self.floor = float(max(start - step, -min(even, EARLY_MAX_DECEL)))
    return min(a_target, self.floor)
