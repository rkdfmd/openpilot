"""Changes to the lane that the route needs, one at a time (lfa2 LaneGuideMode 2 and 3).

The request goes the same way as an AutoOvertake change: DesireHelper checks the lane itself, lights the indicator, waits
for three flashes and cancels for the blind spot before the line is crossed. This module decides when to ask and when to
take the request back. AutoOvertake follows the traffic beside us in any case, so its view of it is used here as well.
"""
import math
from collections import deque

from openpilot.selfdrive.carrot.auto_overtake import (
  LC_FINISHING, LC_OFF, LC_PRE, LC_STARTING, REAR_RANGE_M, REAR_WORKS_M, SIDE_NAMES,
)
from openpilot.selfdrive.carrot.lane_guide import BESIDE_GAP_S, DASHED_LINES, OPENED_KEEP_M, Guide

IDLE = "idle"
READY = "ready"         # every gate is open: announced on screen, the driver can look into the mirror
REQUEST = "request"     # waiting for the lane change to begin, the indicator flashes
MOVING = "moving"
SETTLE = "settle"

LEVEL_DISPLAY, LEVEL_ATC, LEVEL_MOVE = 1, 2, 3

START_KPH = 40.0        # slower, the indicator may stand for a turn at the junction
KEEP_KPH = 37.0
LANE_TIME_S = 12.0      # for one lane: announcement, three flashes, the change and settling down
START_TIME_S = 20.0     # to spare: a car beside us needs a while to pass
START_TIME_HIGHWAY_S = 30.0
START_M = 100.0
END_TIME_S = 6.0        # too late to begin another change
END_M = 20.0
READY_S = 2.0
CLEAR_S = 1.5
REQUEST_TIMEOUT_S = 10.0
MOVE_TIMEOUT_S = 15.0
SETTLE_S = 2.0
RETRY_S = 5.0
RETRY_CANCELLED_S = 10.0
DRIVER_S = 60.0         # the driver steered against it
ENDED_SHOW_S = 5.0
ABORT_HOLD_S = 0.5
BESIDE_M = 100.0        # driven beside the lane before moving into it
SPEED_GAP_KPH = 40.0    # on a motorway: see MAX_SPEED_GAP_KPH of AutoOvertake

# Room ahead in the other lane: a second behind the next car, and more for the way until the distance control follows it.
FRONT_MIN_M = 20.0
FRONT_TIME_S = 1.0
FRONT_LEAD_S = 5.0
FRONT_BRAKE = 1.0       # m/s2
FRONT_KEEP = 0.85
REAR_START_M, REAR_START_S = 12.0, 0.6
REAR_KEEP_M = 9.0
REAR_ABORT_M = 7.0
REAR_TREND_S, REAR_TREND_MIN_S = 0.5, 0.25
REAR_JUMP_M = 3.0
REAR_CLOSING = 1.0      # m/s
REAR_ARRIVES_S = 6.0
REAR_BESIDE_M = 5.0
REAR_NEW_S = 0.1


class RearCar:
  """The nearest car behind in one lane, up to 25 m."""
  def __init__(self):
    self.track = deque()
    self.since = None

  def update(self, now, distance, works):
    track = self.track
    if not works or not math.isfinite(distance) or not 0.0 < distance < REAR_RANGE_M:
      track.clear()
      self.since = None
      return
    if self.since is None:
      self.since = now
    if track and abs(distance - track[-1][1]) > REAR_JUMP_M:
      track.clear()
    track.append((now, distance))
    while now - track[0][0] > REAR_TREND_S:
      track.popleft()

  @property
  def distance(self):
    return self.track[-1][1] if self.track else math.inf

  def arrives(self):
    """It would be beside us before a change is over."""
    span = self.track[-1][0] - self.track[0][0] if self.track else 0.0
    if span < REAR_TREND_MIN_S:
      return False
    speed = (self.track[0][1] - self.track[-1][1]) / span
    return speed > REAR_CLOSING and self.distance - speed * REAR_ARRIVES_S < REAR_BESIDE_M


class LaneMove:
  def __init__(self):
    self.state = IDLE
    self.side = "left"
    self.since = 0.0
    self.lane = "NONE"
    self.reason = ""            # what an announced or wanted change waits for
    self.retry_at = self.driver_until = self.abort_until = self.ended_until = -math.inf
    self.ended = ""
    self.shift = 0
    self.rear = {side: RearCar() for side in SIDE_NAMES}
    self.rear_empty = False
    self.waited = False         # DesireHelper has taken the request
    self.blocked_at = dict.fromkeys(SIDE_NAMES, math.inf)  # nothing is known to be free before the first look

  @property
  def busy(self):
    return self.state in (REQUEST, MOVING) or self.lane != "NONE"

  # ── when ──
  @staticmethod
  def wanted(guide: Guide, level, v_ego, highway, atc_right, atc_start_m):
    """The side of the next change, or None."""
    lanes = abs(guide.need)
    if not lanes or guide.distance < END_TIME_S * v_ego + END_M:
      return None
    lane_m = LANE_TIME_S * v_ego
    if level >= LEVEL_MOVE:
      start = lanes * lane_m + (START_TIME_HIGHWAY_S if highway else START_TIME_S) * v_ego + START_M
      # Close to the exit the automatic turn control changes to the right by itself.
      if guide.need > 0 and atc_right and guide.distance <= atc_start_m:
        return None
    elif level == LEVEL_ATC and guide.need > 1 and atc_right and guide.distance > atc_start_m:
      start = atc_start_m + (lanes - 1) * lane_m
    else:
      return None
    return ("right" if guide.need > 0 else "left") if guide.distance <= start else None

  # ── gates ──
  def _front_free(self, inp, side, keep=False):
    for d, vr in inp.left_leads if side == "left" else inp.right_cars:
      if not (math.isfinite(d) and math.isfinite(vr)):
        return False
      closing = max(0.0, -vr)
      room = max(FRONT_MIN_M, inp.v_ego * FRONT_TIME_S) + closing * FRONT_LEAD_S + closing ** 2 / (2 * FRONT_BRAKE)
      if 0.0 <= d < room * (FRONT_KEEP if keep else 1.0):
        return False
    return True

  def _rear_free(self, inp, side, keep=False):
    rear = self.rear[side]
    return rear.distance >= (REAR_KEEP_M if keep else max(REAR_START_M, REAR_START_S * inp.v_ego)) and not rear.arrives()

  def _traffic(self, inp, ao, side, keep=False):
    """What is in the way in the other lane, "" if nothing."""
    name = SIDE_NAMES[side]
    return next((reason for ok, reason in (
      (inp.radar_ok, "레이더"),
      (ao.side_radar_seen, "옆레이더없음"),
      (inp.bsd_ok, "BSD정보없음"),
      (not (inp.left_bsd if side == "left" else inp.right_bsd), f"{name} BSD"),
      (not inp.occupied(side) and not ao.beside[side].hidden, f"{name} 옆차 확인"),
      (self._rear_free(inp, side, keep), f"{name} 뒤차"),
      (self._front_free(inp, side, keep), f"{name} 앞차"),
      (side == "right" or inp.now >= ao.oncoming_until, "마주 오는 차"),
    ) if not ok), "")

  def _road(self, inp, ao, side, ego_side):
    name = SIDE_NAMES[side]
    raw = ao.line[side].steady(inp.now, inp.left_line_raw if side == "left" else inp.right_line_raw)
    return next((reason for ok, reason in (
      (inp.lines_sure, "차선 인식"),
      (raw in DASHED_LINES, "실선" if raw > 0 and raw % 10 == 1 else f"{name} 차선"),
      (inp.now - ego_side.beside_at <= BESIDE_GAP_S, f"{name} 차로 인식"),
      (ego_side.opened_m > OPENED_KEEP_M, "새로 생긴 차로"),  # an earlier exit or turning lane looks like this
      (ego_side.beside_m >= BESIDE_M, f"{name} 차로 확인"),
    ) if not ok), "")

  def _own(self, inp, side):
    now = inp.now
    own_wait = inp.lc_state == LC_PRE and inp.lc_dir == side  # the turn control waits for the driver on the same side
    return next((reason for ok, reason in (
      (inp.active, "제어 꺼짐"),
      (inp.v_ego * 3.6 >= START_KPH, "40km/h 미만"),
      (side == "right" or not inp.highway or inp.v_ego * 3.6 >= inp.v_cruise_kph * inp.speed_ratio - SPEED_GAP_KPH, "속도 차 큼"),
      (now >= self.driver_until, "운전자 취소"),
      (now >= self.retry_at, f"{math.ceil(self.retry_at - now) if math.isfinite(self.retry_at) else 0}초 뒤 재시도"),
      (not (inp.brake_pressed or inp.gas_pressed or inp.steering_pressed or inp.blinker_on), "운전자 조작"),
      (inp.lc_state == LC_OFF or own_wait, "차로변경 중"),
      (inp.slot_quiet, "다른 명령"),
    ) if not ok), "")

  # ── main ──
  def _go(self, state, now):
    self.state, self.since = state, now

  def _withdraw(self, inp):
    """"ABORT" also stops a change that began before DesireHelper saw the withdrawal."""
    if self.lane in ("LEFT", "RIGHT", "ABORT") and inp.slot_owned:
      self.lane, self.abort_until = "ABORT", inp.now + ABORT_HOLD_S
    else:
      self.lane = "NONE"

  def _end(self, inp, reason, retry_s=RETRY_S):
    self.ended, self.ended_until = reason, inp.now + ENDED_SHOW_S
    self.retry_at = max(self.retry_at, inp.now + retry_s)
    self._withdraw(inp)
    self._go(IDLE, inp.now)
    print(f"LaneGuide: change {self.side} ended ({reason})")

  def update(self, inp, ao, ego, step, wanted, allowed=True):
    """`step`: lanes crossed in this frame. `allowed`: AutoOvertake does nothing at the moment. Returns the request to hold."""
    now = inp.now
    for side, distance, longest in (("left", inp.left_rear_d, ao.left_rear_max), ("right", inp.right_rear_d, ao.right_rear_max)):
      self.rear[side].update(now, distance, longest >= REAR_WORKS_M)
      if self.blocked_at[side] == math.inf or self._traffic(inp, ao, side):
        self.blocked_at[side] = now
    if self.lane == "ABORT" and (now >= self.abort_until or not inp.slot_owned):
      self.lane = "NONE"
    if self.state in (REQUEST, MOVING):
      self._run(inp, ao, ego, step, wanted)
    elif self.state == SETTLE and now - self.since < SETTLE_S:
      self.reason = "이동 확인" if wanted else ""
    else:
      self._prepare(inp, ao, ego, wanted if allowed else None)
    return self.lane

  def _prepare(self, inp, ao, ego, wanted):
    now = inp.now
    if wanted is None or wanted != self.side or self.state not in (IDLE, READY):
      self.side = wanted or self.side
      self._go(IDLE, now)
    if wanted is None:
      self.reason = ""
      return
    side = wanted
    self.reason = self._own(inp, side) or self._road(inp, ao, side, getattr(ego, side)) or self._traffic(inp, ao, side)
    if not self.reason and now - self.blocked_at[side] < CLEAR_S:
      self.reason = f"{SIDE_NAMES[side]} 차로 확인"
    if self.reason:
      self._go(IDLE, now)
    elif self.state == IDLE:
      self._go(READY, now)
    elif now - self.since >= READY_S and self.lane == "NONE":
      self._go(REQUEST, now)
      self.lane, self.shift, self.waited = side.upper(), 0, False
      self.rear_empty = self.rear[side].since is None
      print(f"LaneGuide: change {side}")

  def _run(self, inp, ao, ego, step, wanted):
    now, side = inp.now, self.side
    self.shift += step
    crossed = self.shift * (-1 if side == "left" else 1) > 0
    approach = self.rear_empty and self.rear[side].since is not None and now - self.rear[side].since >= REAR_NEW_S
    if self.state == REQUEST:
      cancelled = self.waited and inp.lc_state == LC_OFF
      self.waited |= inp.lc_state == LC_PRE and inp.lc_dir == side
      if inp.lc_state == LC_STARTING and inp.lc_dir == side:
        self._go(MOVING, now)
        reason = "브레이크" if inp.brake_pressed else self._traffic(inp, ao, side, keep=True)
        if not crossed and reason:
          self.ended, self.lane, self.abort_until = reason, "ABORT", math.inf
      elif not inp.slot_owned:
        self._end(inp, "다른 명령")
      elif not inp.active or inp.brake_pressed:
        self._end(inp, "운전자 조작")
      elif cancelled:
        self._end(inp, "운전자 취소" if inp.steering_pressed else "차로변경 취소", DRIVER_S if inp.steering_pressed else RETRY_CANCELLED_S)
      elif step or inp.lc_state == LC_STARTING or inp.lc_state != LC_OFF and inp.lc_dir not in (side, "none"):
        self._end(inp, "운전자 차로변경", DRIVER_S if step else RETRY_S)
      elif wanted != side:
        self._end(inp, "안내 바뀜")
      elif inp.v_ego * 3.6 < KEEP_KPH:
        self._end(inp, "40km/h 미만")
      elif now - self.since > REQUEST_TIMEOUT_S:
        self._end(inp, "차로변경 시작 안 됨", RETRY_CANCELLED_S)
      else:
        reason = self._road(inp, ao, side, getattr(ego, side)) or self._traffic(inp, ao, side, keep=True)
        if reason or approach:
          self._end(inp, reason or f"{SIDE_NAMES[side]} 뒤차")
      return
    if inp.lc_state == LC_FINISHING:
      self.lane = "NONE"
      return
    if inp.lc_state in (LC_OFF, LC_PRE):
      if crossed or self.lane == "NONE":
        self.lane = "NONE"
        self._go(SETTLE, now)
      else:
        against = inp.steering_pressed and not inp.brake_pressed
        self._end(inp, "운전자 취소" if against else self.ended if self.lane == "ABORT" else "차로변경 취소",
                  DRIVER_S if against else RETRY_CANCELLED_S)
      return
    if now - self.since > MOVE_TIMEOUT_S or not inp.active or not inp.slot_owned:
      self.lane = "NONE"  # DesireHelper finishes it like any other change
    elif not crossed and self.lane != "NONE":
      near = inp.left_near if side == "left" else inp.right_near
      rear = self.rear[side]
      reason = next((reason for bad, reason in (
        (inp.brake_pressed, "브레이크"),
        (not inp.radar_ok or not inp.bsd_ok or inp.occupied(side) or (inp.left_bsd if side == "left" else inp.right_bsd),
         f"{SIDE_NAMES[side]} 옆차 확인"),
        (ao._danger_ahead(near), f"{SIDE_NAMES[side]} 앞차"),
        (approach or rear.arrives() or rear.distance < REAR_ABORT_M, f"{SIDE_NAMES[side]} 뒤차"),
        (side == "left" and now < ao.oncoming_until, "마주 오는 차"),
      ) if bad), "")
      if reason:
        self.ended, self.lane, self.abort_until = reason, "ABORT", math.inf

  def text(self, now):
    name = SIDE_NAMES[self.side]
    if self.state == READY:
      return f"차로 이동 준비: {name}"
    if self.state in (REQUEST, MOVING) and self.lane != "ABORT":
      return f"차로 이동: {name}"
    if now < self.ended_until:
      return f"차로 이동 종료: {self.ended}"
    return f"차로 이동 대기: {self.reason}" if self.reason else ""
