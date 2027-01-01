"""lfa2: notice a red light sooner and brake for it evenly. Extends the model based stop of CarrotPlanner."""
import math

import numpy as np

from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.modeld.constants import ModelConstants

END_IDX = 28               # the last 2.3 s of the plan
END_TIME = ModelConstants.T_IDXS[-1] - ModelConstants.T_IDXS[END_IDX]

CONFIRM_FRAMES = 6         # 0.3 s
MIN_SPEED = 20 * CV.KPH_TO_MS
MAX_KPH = 92.0             # check_model_stopping sees no red light above 82
MAX_SIDE_M = 5.0
MAX_SPEED = float(np.float32(MAX_KPH * CV.KPH_TO_MS))  # Compare in the same precision as modelV2.velocity.x.
# As far as a 10 s plan can show a stop. check_model_stopping ends at 120 m up to 60 km/h and 150 m from 80 km/h.
SPEED_BP_KPH, RANGE_M = [47., 60., 80., 90.], [120., 150., 190., 210.]
# trafficStopAdjustRatio shortens the distance to brake in time. There is room for less of that far away.
RATIO_BP_M, RATIO_SHARE = [0., 50., 120., 170.], [0., 1., 1., 0.4]
BEYOND_MAX_M = 40.0        # a stop that the plan does not reach within its 10 s, at the braking it ends with
BEYOND_BRAKING = [1.0, 3.0]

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

# A light that flashes, yellow or red. The model does not tell the colour, but its plan does tell what a driver would do there.
GO_MIN_SPEED = 3.0         # a plan that still drives this fast after 10 s, and no longer brakes there, only slows down
GO_END_BRAKING = -0.35
GO_FRAMES = 3
LIT_FRAMES = (4, 26)       # lit and dark time of a lamp that flashes 40 to 80 times a minute
PERIOD_FRAMES = (14, 52)
DARK_SHARE = 0.25          # a real red light is often lost too, but shorter and not evenly
EVEN_FRAMES = 3
SHORT_DARK_FRAMES = 4      # shorter ones are noise
STEADY_FRAMES = 30         # longer than any flash: this is a red light, also if it gets lost later
FORGET_FRAMES = 60
SAY_FRAMES = 18            # "stopping" is said once the stop is certain
TUNNEL_FRAMES = 30         # rows of red tail lights and lane lamps in a tunnel look like a light for a moment
MOTORWAY_LIMIT_KPH = 100   # no road with this speed limit has traffic lights
MOTORWAY_MPS = 60 / 3.6    # slower than this we may have left it before the navigation tells
TUNNEL_NAMES = ("터널", "지하차도", "tunnel", "Tunnel")


def in_tunnel(sm):
  """In a tunnel, as the car's navigation or the phone tells: by its flag, the road name or a position without satellites."""
  try:
    if sm.valid['carState'] and sm['carState'].naviTunnel:
      return True
    if sm.alive['carrotMan'] and sm.valid['carrotMan'] and any(name in sm['carrotMan'].szPosRoadName for name in TUNNEL_NAMES):
      return True
    return bool(sm.alive['carrotNavi'] and sm.valid['carrotNavi'] and sm['carrotNavi'].connected and sm['carrotNavi'].vehicle.virtualGps)
  except (AttributeError, KeyError, TypeError):
    return False


def fast_road(sm):
  """On a motorway by the speed limit of the running navigation app, which may not send a road class. Red tail lights and
  signs look like a red light there."""
  try:
    return bool(sm.alive['carrotMan'] and sm.valid['carrotMan'] and sm['carrotMan'].activeCarrot >= 1 and
                sm['carrotMan'].nRoadLimitSpeed >= MOTORWAY_LIMIT_KPH and sm['carState'].vEgo >= MOTORWAY_MPS)
  except (AttributeError, KeyError, TypeError):
    return False


class FlashWatch:
  """A plan to stop that comes and goes with a flashing lamp, or that only slows down for the crossing, is not a red light."""

  def __init__(self):
    self.lit = self.dark = self.slow = 0
    self.through = False
    self.planned = 0   # like lit, but going on over interruptions that do not count
    self.flashing = False
    self.last = None   # period and dark time of the last interruption, if it could be a flash
    self.steady = False

  def interrupted(self):
    """Two interruptions that could be a flash and are equally long mean that the light flashes."""
    period = self.lit + self.dark
    last, self.last = self.last, None
    if LIT_FRAMES[0] <= self.lit <= LIT_FRAMES[1] and PERIOD_FRAMES[0] <= period <= PERIOD_FRAMES[1] and self.dark >= DARK_SHARE * period:
      self.last = (period, self.dark)
    self.flashing = None not in (last, self.last) and max(abs(period - last[0]), abs(self.dark - last[1])) <= EVEN_FRAMES
    if self.flashing:
      self.planned = 0

  def ignoring_flash(self):
    return self.flashing and not self.steady and self.planned < STEADY_FRAMES

  def update(self, stops, v_plan, *, active_stop=False):
    """v_plan is the unfiltered speed plan. Return whether the planned stop has to be ignored."""
    rolling = v_plan[-1] > GO_MIN_SPEED and v_plan[-1] - v_plan[END_IDX] > GO_END_BRAKING * END_TIME
    if not stops:
      self.dark += 1
      if self.dark > FORGET_FRAMES:
        self.__init__()
      # The 10-frame average can still say "stop" on the dark half of a flash.
      # Do not create a new target from old speed samples. A single interruption
      # must not cancel braking already in progress.
      self.through = rolling
      return self.ignoring_flash() or (not active_stop and self.through)
    self.through = False
    self.slow = self.slow + 1 if rolling else 0
    if self.lit and self.dark >= SHORT_DARK_FRAMES:
      self.interrupted()
      self.lit = self.dark = 0
    self.planned += 1
    self.lit, self.dark = self.lit + 1 + (self.dark if self.lit else 0), 0
    self.steady |= self.lit >= STEADY_FRAMES
    return self.slow >= GO_FRAMES or self.ignoring_flash()


def distance_ratio(stop_x, ratio):
  return 1. - (1. - ratio) * float(np.interp(stop_x, RATIO_BP_M, RATIO_SHARE))


def full_distance(stop_dist, ratio):
  """The distance that distance_ratio shortened to stop_dist."""
  ratio = max(ratio, .5)
  # Within each interval the scale is linear, so the shortened distance is quadratic.
  # Invert it directly. A few fixed-point iterations overestimate the distance near 150 m.
  if stop_dist <= 0. or ratio >= 1.:
    return stop_dist
  scale = 1. - ratio
  for i, right in enumerate(RATIO_BP_M[1:]):
    if stop_dist <= right * (1. - scale * RATIO_SHARE[i + 1]):
      left = RATIO_BP_M[i]
      slope = scale * (RATIO_SHARE[i] - RATIO_SHARE[i + 1]) / (right - left)
      intercept = 1. - scale * RATIO_SHARE[i] - slope * left
      return 2. * stop_dist / (intercept + math.sqrt(max(0., intercept ** 2 + 4. * slope * stop_dist)))
  return stop_dist / (1. - scale * RATIO_SHARE[-1])


def beyond_plan(v_plan):
  """How far the car would still roll after the end of a plan that brakes until there."""
  braking = float(v_plan[END_IDX] - v_plan[-1]) / END_TIME
  if braking < BEYOND_BRAKING[0]:
    return 0.
  return min(float(v_plan[-1]) ** 2 / (2. * min(braking, BEYOND_BRAKING[1])), BEYOND_MAX_M)


class RedLightWatch:
  """The model's plan to stop where check_model_stopping looks away: a lead that drives on through the light, 82-92 km/h,
  and a car that already slows down for something else."""

  def __init__(self):
    self.reset()

  def reset(self):
    self.frames = 0
    self.lead_goes_on = False
    self.seen = self.lost = self.known = 0
    self.since_lost = SETTLE_FRAMES
    self.holding = self.resumed = False
    self.flash = FlashWatch()
    self.said = False
    self.through_plan = False
    self.beyond = 0.
    self.tunnel = False
    self.tunnel_frames = 0

  distance_ratio = staticmethod(distance_ratio)

  def stop_plan_speed(self, filtered, current, stopping, v_ego):
    # Once a stop is established, compare position and speed from the same plan.
    # Keep the filtered start/green decision and the original slow-roll policy.
    return current if stopping and self.seen >= SEEN_BP[1] and v_ego > 3. else filtered

  def update(self, stop_sign, v0, v_end, stop_x, side, a_ego, lead, stopping=False, v_plan=None):
    """Return whether the plan stops for a red light. stop_sign is the answer of check_model_stopping."""
    kph = v0 * CV.MS_TO_KPH
    self.beyond = beyond_plan(v_plan) if stopping and v_plan is not None and v_plan[-1] < v0 * 0.7 else 0.
    self.through_plan = False
    if v_plan is not None:
      ignore = self.flash.update(v_plan[-1] < max(v0 * 0.7, 3.), v_plan, active_stop=stopping)
      self.through_plan = v0 > MIN_SPEED and self.flash.through
      if ignore and v0 > MIN_SPEED:
        self.frames, self.lead_goes_on = 0, False
        return False
    full_stop = v_end < GO_MIN_SPEED and (v_plan is None or v_plan[-1] < GO_MIN_SPEED)
    self.tunnel_frames = self.tunnel_frames + 1 if full_stop else 0
    if self.tunnel and not stopping and v0 > MIN_SPEED and self.tunnel_frames < TUNNEL_FRAMES:
      self.frames, self.lead_goes_on = 0, False
      return False
    slow, end = (1., max(v0 * FULL_STOP_RATIO, 3.)) if stopping else (MIN_SPEED, v0 * FULL_STOP_RATIO)
    stops = (slow < v0 < MAX_SPEED and v_end < end and abs(side) < MAX_SIDE_M
             and 0. < stop_x < np.interp(kph, SPEED_BP_KPH, RANGE_M))
    self.frames = self.frames + 1 if stops else 0
    # Only resume a confirmed, still-held target. Never accelerate admission of a new
    # stop, a plan merely slowing down, or a stop behind another vehicle.
    if stopping and self.seen >= SEEN_BP[1] and self.lost and not lead.status and stops and v_end < 3.:
      self.frames = max(self.frames, CONFIRM_FRAMES)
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

  def say_stop(self, stopping, red):
    """Whether to say now that the car stops for a light. Braking does not wait for this."""
    if not stopping:
      self.said = False
    elif red and not self.through_plan and not self.said and self.seen >= SAY_FRAMES:
      self.said = True
      return True
    return False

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
