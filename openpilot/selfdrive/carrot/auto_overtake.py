"""Highway automatic overtaking (AutoOvertake, default OFF).

Pure decision logic. carrot_serv feeds plain values every navi update (20 Hz)
and publishes the result through the existing carrotMan command slot:

  * a held lane request  ("OVERTAKE", "LEFT" / "RIGHT" / "NONE"), honoured by
    DesireHelper only while carrotMan is fresh. The DesireHelper lane-change
    FSM keeps every existing admission check (geometry, lane-line policy,
    BSD, side radar objects, torque settings).
  * a one-shot set-speed change ("SPEED", "<kph>") for the passing boost and
    its restoration, handled by the existing cruise.py SPEED command.

Sequence: a slower lead holds the car below the set speed -> change left ->
optional boost -> the passed car is behind (right BSD on->off, or the right
front radar track ran alongside and vanished) -> return right -> restore the
original set speed. Anything unclear ends the attempt without a new lane
request; the driver keeps the car.
"""
import math
from collections import deque
from dataclasses import dataclass, field

from openpilot.selfdrive.carrot.auto_overtake_lane import LanePosition

IDLE = "idle"
CHANGE_LEFT = "left"
PASSING = "pass"
CHANGE_RIGHT = "right"

LC_OFF = "off"
LC_PRE = "preLaneChange"
LC_STARTING = "laneChangeStarting"
LC_FINISHING = "laneChangeFinishing"

MIN_SPEED_KPH = 60.0
# The rear radar shows 25 m. A left-lane car at about our set speed must still be able to brake for us when it was just
# out of sight as we crossed the line: 40 km/h faster needs 2.5 m/s2, 70 km/h faster would need 8.
MAX_SPEED_GAP_KPH = 40.0
ONCOMING_SPEED = -8.0          # absolute m/s; negative means moving toward us
ONCOMING_LOCKOUT_S = 120.0
ONCOMING_CONFIRM_S = 0.15       # a real one stays in view for more than a second; a radar ghost lasts a frame or two
EMERGENCY_CONFIRM_S = 0.3       # the return for an oncoming car skips the indicator and most checks
CHANGE_START_TIMEOUT_S = 8.0
CHANGE_TOTAL_TIMEOUT_S = 15.0
PASS_BOOST_MAX_S = 120.0        # then the set speed is restored; the return keeps waiting for its chance
NO_GAIN_S = 5.0                 # held up in the left lane as well and not gaining on the right lane this long
NO_GAIN_SPEED = -1.0
HIGHWAY_LOST_S = 60.0           # navigation dropouts; the return itself needs no motorway
NEXT_CAR_S = 12.0               # the next slower car on the right would hold us up again this soon after the return
# The slower car took an exit or another lane instead of falling behind. A car merely hidden between the front radar
# and the blind-spot sensor shows up again within this time; one never seen on the right needs longer.
RIGHT_GONE_S = 4.0
RIGHT_NEVER_SEEN_S = 6.0
RIGHT_SLOW_RANGE_M = 100.0      # beyond the longest distance at which a pass starts
PAUSE_MAX_S = 10.0              # braking or a control/sensor dropout pauses a pass; longer ends it
PAUSE_BOOST_S = 1.0             # shorter dropouts keep the raised set speed
ENDED_SHOW_S = 8.0              # how long the reason of an ended pass stays on screen
COOLDOWN_SUCCESS_S = 20.0
COOLDOWN_ABORT_S = 60.0
CMD_SPACING_S = 0.5
READY_CONFIRM_S = 2.0           # green "ready" text this long before the request, every gate open; the last part of sustain_s behind the lead
BOOST_SETTLE_S = 1.0
SET_SPEED_TOLERANCE_KPH = 1.5
LEFT_LANE_PROB_MIN = 0.5
# Known white dashed / inner-dashed only. Yellow (centre line), blue (bus-only lane), solid and unknown never.
DASHED_LINES = (10, 15)
LEFT_EMPTY_MIN_M = 80.0         # no car at all this far ahead in the left lane, whatever its speed
LEFT_EMPTY_TIME_S = 4.0
LEFT_CLEAR_S = 1.5              # the left lane must stay free this long: a radar track can drop out for a moment
MOVING_GAP_MIN_M = 15.0
MOVING_TTC_S = 4.0
# Rear-left corner distance. The car reports at most 24.9 m (24.9/25.0 also mean "nothing"), so a fast car farther
# back cannot be seen at all: use the whole range, and keep watching it until the line is crossed.
LEFT_REAR_RANGE_M = 24.5
REAR_WORKS_M = 20.0
# Behind on the right is normally the car just passed: it must fall back this far before we return in front of it.
RIGHT_REAR_START_M = 15.0
RIGHT_REAR_HOLD_M = 12.0
RIGHT_REAR_ABORT_M = 10.0
# A car catching up on the right is not the one we passed: wait for it, as far back as the sensor reports.
RIGHT_REAR_TREND_S = 0.5
RIGHT_REAR_TREND_MIN_S = 0.25
RIGHT_REAR_JUMP_M = 3.0         # another car became the nearest one
RIGHT_REAR_CLOSING = 1.5        # m/s
RIGHT_REAR_CLOSING_S = 4.0      # time a return needs from the first movement
ALONGSIDE_M = 5.0
LEAD_LOST_S = 0.5
ABORT_HOLD_S = 0.5              # long enough for modeld to read it
WITHDRAW_RACE_S = 0.3           # DesireHelper may start the change in the moment the request is withdrawn
RETURN_RETRY_S = 10.0           # after a return that was cancelled while moving
LANE_SETTLE_S = 0.5             # the model may relabel the lines back and forth at the crossing
LANE_CONFIRM_S = 3.0
LANE_ADOPT_S = 5.0              # a cancelled left change may still drift across the line
LEFT_REAR_CONFIRM_S = 0.1       # during the change, ignore a single odd sample
RIGHT_TRACK_RANGE_M = 60.0
RIGHT_TRACK_PASSED_M = 12.0
RIGHT_TRACK_JUMP_M = 15.0
MAX_SET_SPEED_KPH = 199
REASON_NO_SLOW_LEAD = "느린앞차없음"
REASON_EXIT_NEAR = "분기2km이내"
REASON_LEFTMOST = "1차로"
ENDED_LABELS = {
  "disabled": "설정꺼짐",
  "switched off": "LFA버튼꺼짐",
  "driver": "브레이크·제어해제",
  "driver lane change": "운전자차로변경",
  "command slot taken": "다른명령",
  "oncoming": "마주오는차",
  "car ahead in the target lane": "옆차로앞차",
  "car coming from behind": "왼쪽뒤차접근",
  "opposite lane change": "반대차로변경",
  "lane change cancelled": "차로변경취소",
  "lane change too long": "차로변경지연",
  "request cancelled": "요청취소",
  "indicator not lit": "깜빡이안켜짐",
  "no lane change start": "차로변경시작안됨",
  "left line not white dashed": "왼쪽차선변경됨",
  "leftmost lane": "1차로",
  "conditions changed": "도로조건변경",
}


def _finite(*values):
  return all(isinstance(v, (int, float)) and math.isfinite(v) for v in values)


@dataclass
class OvertakeInput:
  now: float
  active: bool = False            # lateral + longitudinal control active
  brake_pressed: bool = False
  gas_pressed: bool = False
  steering_pressed: bool = False
  blinker_on: bool = False        # any turn-signal lamp
  v_ego: float = 0.0              # m/s
  v_cruise_kph: float = 0.0       # current set speed
  highway: bool = False           # explicit motorway / controlled-access road
  lane: int = 0                   # 1 = leftmost, 0 = unknown (only some cars publish lane data)
  lane_count: int = 0
  left_line_raw: int = -1         # carState.leftLaneLine raw code
  right_line_raw: int = -1        # carState.rightLaneLine raw code
  left_lane_prob: float = 0.0     # model left outer line probability
  left_line_m: float | None = None   # car centre to the left / right line of the current lane
  right_line_m: float | None = None
  lines_sure: bool = False
  left_bsd: bool = True
  left_rear_d: float = 0.0        # rear-left corner radar distance, 0 = nothing or not reported
  right_bsd: bool = True
  right_rear_d: float = 0.0       # rear-right corner radar distance, 0 = nothing or not reported
  bsd_ok: bool = False            # the blind-spot message is fresh; without it "no car" means nothing
  lead_status: bool = False
  lead_d: float = 0.0
  lead_v: float = 0.0             # absolute lead speed, m/s
  left_leads: tuple = field(default_factory=tuple)    # (dRel, vRel)
  right_leads: tuple = field(default_factory=tuple)   # (dRel, vRel), next lane only
  left_near: tuple = field(default_factory=tuple)     # raw tracks measured from our lane lines: these stay right
  right_near: tuple = field(default_factory=tuple)    # while the model path bends into the target lane
  side_radar: bool = False        # any side track at all, whatever its lane
  radar_ok: bool = False
  enforcement: bool = False       # speed camera or section enforcement zone
  exit_near: bool = False         # turn / fork / exit guidance close ahead
  lc_state: str = LC_OFF          # modelV2.meta.laneChangeState
  lc_dir: str = "none"            # modelV2.meta.laneChangeDirection
  signalling: bool = False        # modelV2 requests the indicator for a lane change
  slot_owned: bool = True         # nobody else wrote the carrotMan command slot
  slot_quiet: bool = True         # no foreign command in the last CMD_SPACING_S


@dataclass
class OvertakeOutput:
  lane: str = "NONE"              # held lane request
  speed_kph: int | None = None    # one-shot set-speed command
  status: str = IDLE


class AutoOvertake:
  def __init__(self):
    self.enabled = False
    self.switched_on = True       # the long LFA press; carrot_serv starts every drive with False
    self.left_blocked_time = -math.inf
    self.left_rear_max = 0.0      # longest rear distance shown so far; far enough proves that the value works
    self.right_rear_max = 0.0
    self.right_rear_track = deque()  # (time, distance) of the nearest car behind on the right
    self.abort_until = 0.0        # a withdrawn request reads "ABORT" until then
    self.left_rear_since = None   # a car has been reported behind on the left since then
    self.speed_diff_kph = 5.0
    self.sustain_s = 5.0
    self.boost_kph = 10.0
    self.return_delay_s = 3.0
    self.enforcement_mode = 0     # 0: no start in zones, 1: no boost in zones, 2: boost allowed
    self.cooldown_until = 0.0
    self.oncoming_until = 0.0
    self.oncoming_since = None
    self.emergency_since = None
    self.last_cmd_time = -math.inf
    self.last_event = ""
    self.ended_until = 0.0        # an ended pass is still explained on screen until then
    self.pause_since = None       # braking or dropped-out control during a pass
    self.side_radar_seen = False  # this car reports side tracks at all, so an empty right lane means something
    self.block_reason = ""        # why an idle AutoOvertake cannot start
    self.position = LanePosition()
    self.away_since = None        # the lane lines say that we are not in the passing lane
    self.withdrawn = None         # (time, direction) of a request withdrawn before the change was seen to start
    self.adopt_until = 0.0
    self.return_retry_at = 0.0
    # boost bookkeeping survives the maneuver so an aborted pass still restores
    self.original_kph = 0.0
    self.reference_kph = 0.0
    self.start_time = 0.0
    self.boost_active = False
    self.boost_time = 0.0
    self.boost_observed = None
    self.restore_pending = False
    self._reset_maneuver(0.0)

  # ── configuration ──
  def set_params(self, enabled, speed_diff_kph, sustain_s, boost_kph, return_delay_s, enforcement_mode):
    self.enabled = bool(enabled)
    self.speed_diff_kph = float(min(30, max(3, speed_diff_kph)))
    self.sustain_s = float(min(15, max(2, sustain_s)))
    self.boost_kph = float(min(20, max(0, boost_kph)))
    self.return_delay_s = float(min(6, max(2, return_delay_s)))
    self.enforcement_mode = int(min(2, max(0, enforcement_mode)))

  # ── helpers ──
  def _reset_maneuver(self, now):
    self.state = IDLE
    self.state_time = now
    self.pass_time = now
    self.lane = "NONE"
    self.cond_since = None
    self.lead_lost_since = None
    self.lead_since = None        # slower lead holding us back, whatever the other gates say
    self.pause_since = None
    self.saw_pre = False
    self.saw_starting = False
    self.aborting = False
    self.rear_abort = False
    self.oncoming_abort = False
    self.signalled = False
    self.lamp_seen = False
    self.boost_allowed = False
    self.boost_done = False
    self.right_bsd_seen = False
    self.passed = False
    self.right_track_d = None
    self.right_seen = False
    self.right_empty_since = None
    self.no_gain_since = None
    self.highway_time = now
    self.finishing_since = None
    self.lane_confirmed = False
    self.lane_assumed = False
    self.adopted = False          # a cancelled change went across the line after all
    self.pass_start = now
    self.clear_since = None
    self.return_reason = None     # None: not passing yet, "": return starts, else what holds it

  def _withdraw(self, inp):
    """End the lane request. "ABORT" also stops a change that DesireHelper started before it saw the withdrawal."""
    if self.state in (CHANGE_LEFT, CHANGE_RIGHT) and not self.saw_starting:
      self.withdrawn = (inp.now, self.state)
    if self.lane in ("LEFT", "RIGHT", "RIGHT_NOW", "ABORT") and inp.slot_owned:
      self.abort_until = inp.now + ABORT_HOLD_S
      return "ABORT"
    return "NONE"

  def _enter(self, state, now):
    self.state = state
    self.state_time = now
    self.saw_pre = False
    self.saw_starting = False
    self.aborting = False
    self.rear_abort = False
    self.oncoming_abort = False
    self.signalled = False
    self.lamp_seen = False
    self.finishing_since = None

  def _enter_passing(self, now):
    self._set_lane("NONE" if self.lane != "ABORT" else "ABORT", now)
    self._enter(PASSING, now)
    self.right_bsd_seen = False
    self.passed = False
    self.right_track_d = None
    self.right_seen = False
    self.right_empty_since = None
    self.no_gain_since = None
    self.highway_time = now
    self.clear_since = self.cond_since = None
    self.return_reason = None
    self.return_retry_at = 0.0
    self.away_since = None
    self.lane_confirmed = False
    self.lane_assumed = False
    self.adopted = False          # a cancelled change went across the line after all
    self.pass_start = now

  def _set_lane(self, lane, now):
    if lane != self.lane:
      self.lane = lane
      self.last_cmd_time = now

  def _can_command(self, inp):
    return inp.slot_quiet and inp.now - self.last_cmd_time >= CMD_SPACING_S

  def _finish(self, inp, success, reason):
    self.last_event = reason
    self.ended_until = 0.0 if success else inp.now + ENDED_SHOW_S
    self.block_reason = REASON_NO_SLOW_LEAD  # re-evaluated on the next idle frame
    if self.boost_active:
      self.restore_pending = True
    self.cooldown_until = inp.now + (COOLDOWN_SUCCESS_S if success else COOLDOWN_ABORT_S)
    lane_was = self.lane
    lane = "NONE" if success else self._withdraw(inp)
    self._reset_maneuver(inp.now)
    self.lane = lane
    if lane_was != "NONE":
      self.last_cmd_time = inp.now
    print(f"AutoOvertake: {'done' if success else 'abort'} ({reason})")

  def _oncoming(self, inp):
    return self.oncoming_since is not None and inp.now - self.oncoming_since >= ONCOMING_CONFIRM_S

  def _oncoming_view(self, inp):
    if self.state == IDLE or (self.state == CHANGE_LEFT and self.position.shift == 0):
      for d, vr in inp.left_leads:
        if _finite(d, vr) and d > 0 and inp.v_ego + vr < ONCOMING_SPEED:
          return True
    return bool(inp.lead_status and _finite(inp.lead_d, inp.lead_v) and inp.lead_d > 0 and inp.lead_v < ONCOMING_SPEED)

  @staticmethod
  def _lane_position_ok(inp):
    """Known lane data must show a lane to the left (lane 1 = leftmost).

    Without lane data (most cars publish none) the white dashed left line,
    the model's left lane and the motorway/oncoming gates carry the decision:
    the leftmost lane of a road is bounded by a centre line, solid line or
    barrier, never by a white dashed line.
    """
    if 1 <= inp.lane <= inp.lane_count < 15:
      return inp.lane >= 2
    return True

  def _slow_lead(self, inp):
    if not (inp.lead_status and _finite(inp.lead_d, inp.lead_v)):
      return False
    near = 0.0 < inp.lead_d < max(60.0, inp.v_ego * 3.0)
    held_below = inp.v_ego * 3.6 <= inp.v_cruise_kph - self.speed_diff_kph
    lead_slow = inp.lead_v * 3.6 <= inp.v_cruise_kph - self.speed_diff_kph + 2.0
    return near and held_below and lead_slow

  @staticmethod
  def _too_slow(inp):
    return inp.v_ego * 3.6 < inp.v_cruise_kph - MAX_SPEED_GAP_KPH

  def _left_front_block(self, inp):
    """Why the left lane is no place to pass, or "": it must be empty ahead, and a slow car further on also counts."""
    slow_kph = inp.v_cruise_kph - self.speed_diff_kph + 2.0  # same limit as the car being passed
    for d, vr in inp.left_leads:
      if not _finite(d, vr):
        return "왼쪽차량"
      if d < 0:
        continue  # behind: blind spot and rear corner radar
      if (inp.v_ego + vr) * 3.6 <= slow_kph:
        return "왼쪽차로느림"
      if d < max(LEFT_EMPTY_MIN_M, inp.v_ego * LEFT_EMPTY_TIME_S):
        return "왼쪽차량"
    return ""

  def _left_blocked(self, inp):
    return inp.left_bsd or not inp.bsd_ok or not inp.radar_ok or self._left_rear_car(inp) or bool(self._left_front_block(inp))

  @staticmethod
  def _danger_ahead(leads):
    """A car close ahead in the lane we are moving into: stop the change while the line is not crossed yet."""
    return any(_finite(d, vr) and d >= 0 and
               (d < ALONGSIDE_M or (d < MOVING_GAP_MIN_M and vr < 1.5) or (vr < 0 and d - 10.0 < -vr * MOVING_TTC_S))
               for d, vr in leads)

  def _update_right_rear(self, inp):
    track, d = self.right_rear_track, inp.right_rear_d
    if self.right_rear_max < REAR_WORKS_M or not _finite(d) or not 0.0 < d < LEFT_REAR_RANGE_M:
      track.clear()
      return
    if track and abs(d - track[-1][1]) > RIGHT_REAR_JUMP_M:
      track.clear()
    track.append((inp.now, d))
    while inp.now - track[0][0] > RIGHT_REAR_TREND_S:
      track.popleft()

  def _right_rear_closing(self):
    """The nearest car behind on the right would be beside us before a return is over."""
    track = self.right_rear_track
    span = track[-1][0] - track[0][0] if track else 0.0
    if span < RIGHT_REAR_TREND_MIN_S:
      return False
    speed = (track[0][1] - track[-1][1]) / span
    return speed > RIGHT_REAR_CLOSING and track[-1][1] - speed * RIGHT_REAR_CLOSING_S < ALONGSIDE_M

  def _right_rear_car(self, inp, limit):
    return self.right_rear_max >= REAR_WORKS_M and _finite(inp.right_rear_d) and 0.0 < inp.right_rear_d < limit

  def _left_rear_car(self, inp):
    """A car behind in the left lane, as far back as the sensor reports. A value that never got long is not trusted."""
    return self.left_rear_max >= REAR_WORKS_M and _finite(inp.left_rear_d) and 0.0 < inp.left_rear_d < LEFT_REAR_RANGE_M

  def _left_rear_approach(self, inp):
    """The lane behind was empty at the start, so a car now in range is faster than us."""
    return self.left_rear_since is not None and inp.now - self.left_rear_since >= LEFT_REAR_CONFIRM_S

  def _right_front_clear(self, inp):
    """Do not return right next to or just behind another slower car.

    Slower than the set speed we return to: a car at that speed only looks slow while the boost is on.
    """
    target = min(inp.v_ego, self.reference_kph / 3.6) if self.reference_kph > 0 else inp.v_ego
    for d, vr in inp.right_leads:
      if not _finite(d, vr):
        return False
      if d < 0:
        continue
      if d < max(20.0, inp.v_ego * 1.0):
        return False
      if d < max(40.0, inp.v_ego * 2.0) and inp.v_ego + vr < target - 1.0:
        return False
    return True

  def _right_slow_car(self, inp):
    """Distance to the nearest car in the right lane that would hold us below the set speed again, else None."""
    slow_kph = self.reference_kph - self.speed_diff_kph + 2.0
    slow = [d if _finite(d, vr) else 0.0 for d, vr in inp.right_leads
            if not _finite(d, vr) or (0.0 <= d < RIGHT_SLOW_RANGE_M and (inp.v_ego + vr) * 3.6 <= slow_kph)]
    return min(slow, default=None)

  def _held_up_soon(self, inp):
    """A slower car on the right that we would reach (2 s behind it) within NEXT_CAR_S at our set speed."""
    speed = self.reference_kph / 3.6
    slow = speed - (self.speed_diff_kph - 2.0) / 3.6
    return any(_finite(d, vr) and 0.0 <= d < RIGHT_SLOW_RANGE_M and inp.v_ego + vr <= slow and
               d - 2.0 * inp.v_ego < (speed - inp.v_ego - vr) * NEXT_CAR_S for d, vr in inp.right_leads)

  def _no_gain(self, inp):
    """A slow car ahead in the left lane, and no slow car on the right that we are still overtaking."""
    slow_kph = self.reference_kph - self.speed_diff_kph + 2.0
    held = (inp.lead_status and _finite(inp.lead_d, inp.lead_v) and 0.0 < inp.lead_d < max(60.0, inp.v_ego * 3.0) and
            inp.lead_v * 3.6 <= slow_kph)
    return held and not any(_finite(d, vr) and 0.0 <= d < RIGHT_SLOW_RANGE_M and vr < NO_GAIN_SPEED for d, vr in inp.right_leads)

  def _update_restore(self, inp):
    if not self.boost_active:
      return None
    if self.boost_observed is None:
      if inp.now - self.boost_time < BOOST_SETTLE_S:
        return None
      if inp.v_cruise_kph > self.original_kph + 0.5:
        self.boost_observed = inp.v_cruise_kph
      else:
        self.boost_active = self.restore_pending = False  # the boost never took effect
        return None
    if abs(inp.v_cruise_kph - self.boost_observed) > SET_SPEED_TOLERANCE_KPH:
      self.boost_active = self.restore_pending = False  # the driver chose another set speed: keep it
      return None
    if not self.restore_pending or not self._can_command(inp):
      return None
    self.boost_active = self.restore_pending = False
    self.last_cmd_time = inp.now
    return int(round(min(MAX_SET_SPEED_KPH, max(1.0, self.original_kph))))

  @property
  def ended_reason(self):
    return ENDED_LABELS.get(self.last_event, "") if self.last_event else ""

  def _paused(self, inp, driver_override):
    """Braking or a control/sensor dropout while already moving or in the left lane.

    It must not forget that we still have to return. True while paused; ends the pass after PAUSE_MAX_S.
    """
    if not driver_override:
      self.pause_since = None
      return False
    if self.pause_since is None:
      self.pause_since = inp.now
    paused = inp.now - self.pause_since
    if inp.brake_pressed or paused >= PAUSE_BOOST_S:
      self.boost_allowed = False
      if self.boost_active:
        self.restore_pending = True
    if paused > PAUSE_MAX_S:
      self._finish(inp, False, "driver")
    return True

  def _boost_permitted(self, inp):
    return self.boost_kph > 0 and (self.enforcement_mode == 2 or not inp.enforcement)

  # ── main ──
  def update(self, inp: OvertakeInput) -> OvertakeOutput:
    now = inp.now
    speed_cmd = None
    self.side_radar_seen |= inp.side_radar
    if _finite(inp.left_rear_d):
      self.left_rear_max = max(self.left_rear_max, inp.left_rear_d)
    if _finite(inp.right_rear_d):
      self.right_rear_max = max(self.right_rear_max, inp.right_rear_d)
    self._update_right_rear(inp)
    if self.lane == "ABORT" and (now >= self.abort_until or not inp.slot_owned) and self.state in (IDLE, PASSING):
      self._set_lane("NONE", now)
    if not self._left_rear_car(inp):
      self.left_rear_since = None
    elif self.left_rear_since is None:
      self.left_rear_since = now
    if self._left_blocked(inp):
      self.left_blocked_time = now
    # Already in the left lane, the next one to the left may be the opposite carriageway: that is no reason to stop
    # the pass or to block the next one. An oncoming car in our own lane still is, see _update_passing.
    if not self._oncoming_view(inp):
      self.oncoming_since = None
    elif self.oncoming_since is None:
      self.oncoming_since = now
    if self._oncoming(inp):
      if now >= self.oncoming_until:
        print("AutoOvertake: oncoming traffic on the left, lockout")
      self.oncoming_until = now + ONCOMING_LOCKOUT_S

    self.position.update(now, inp.left_line_m, inp.right_line_m, inp.lines_sure)
    self._recapture(inp)
    if self.state == IDLE and now < self.adopt_until and self.position.shift < 0 and inp.lc_state in (LC_OFF, LC_PRE):
      self.adopt_until = self.ended_until = 0.0
      self._enter_passing(now)  # the cancelled change still ended in the passing lane: return from there
      self.adopted = True

    driver_override = (not inp.active) or inp.brake_pressed
    if self.state != IDLE and not self.enabled:
      self._finish(inp, False, "disabled")
    elif self.state != IDLE and not self.switched_on:
      self._finish(inp, False, "switched off")
    elif self.state == IDLE:
      self._update_idle(inp)
    elif self.state == CHANGE_LEFT:
      self._update_change(inp, "left", driver_override)
    elif self.state == PASSING:
      speed_cmd = self._update_passing(inp, driver_override)
    elif self.state == CHANGE_RIGHT:
      self._update_change(inp, "right", driver_override)

    if speed_cmd is None:
      speed_cmd = self._update_restore(inp)
    return OvertakeOutput(lane=self.lane, speed_kph=speed_cmd, status=self.state)

  def _idle_block_reason(self, inp):
    """First closed start gate as a short on-screen label, or "" when a pass may start."""
    now = inp.now
    lead_time = now - self.lead_since if self.lead_since is not None else 0.0
    lead_left = round(self.sustain_s - READY_CONFIRM_S - lead_time, 3)
    checks = (
      (self.enabled, "꺼짐"),
      (_finite(inp.v_ego, inp.v_cruise_kph) and self._slow_lead(inp), REASON_NO_SLOW_LEAD),
      (self.switched_on, "LFA길게눌러켜기"),
      (inp.active, "제어꺼짐"),
      (_finite(inp.v_ego, inp.v_cruise_kph) and inp.v_ego * 3.6 >= MIN_SPEED_KPH and
       inp.v_cruise_kph >= MIN_SPEED_KPH, "60km/h미만"),
      (not self._too_slow(inp), "속도차큼"),
      (inp.highway, "고속도로아님"),
      (not inp.exit_near, REASON_EXIT_NEAR),
      (inp.left_line_raw > 0, "차선정보없음"),
      (inp.left_line_raw // 10 != 2, REASON_LEFTMOST),  # yellow: the centre line or median, nothing to the left
      (inp.left_line_raw in DASHED_LINES, f"왼쪽차선{inp.left_line_raw}"),
      (self._lane_position_ok(inp), REASON_LEFTMOST),
      (_finite(inp.left_lane_prob) and inp.left_lane_prob >= LEFT_LANE_PROB_MIN, "왼쪽차로인식"),
      (inp.lines_sure or inp.left_line_m is None, "차선인식"),
      (inp.radar_ok, "레이더"),
      (self.side_radar_seen, "옆레이더없음"),  # without side tracks nothing would show a car in the left lane
      (inp.bsd_ok, "BSD정보없음"),
      (not inp.left_bsd, "왼쪽BSD"),
      (not self._left_rear_car(inp), "왼쪽뒤차"),
      (not self._left_front_block(inp), self._left_front_block(inp)),
      (now - self.left_blocked_time >= LEFT_CLEAR_S, "왼쪽차로확인"),
      (self.enforcement_mode != 0 or not inp.enforcement, "단속구간"),
      (now >= self.oncoming_until, "마주오는차"),
      (now >= self.cooldown_until, "깜빡이안켜짐" if self.last_event == "indicator not lit" else "재시도대기"),
      (not (inp.brake_pressed or inp.gas_pressed or inp.steering_pressed or inp.blinker_on), "운전자조작"),
      (inp.lc_state == LC_OFF, "차로변경중"),
      (not self.boost_active, "속도복귀중"),
      (inp.slot_quiet, "다른명령"),
      (lead_left <= 0, f"앞차확인{math.ceil(lead_left)}초"),
    )
    return next((reason for ok, reason in checks if not ok), "")

  def _update_idle(self, inp):
    now = inp.now
    if not (inp.active and _finite(inp.v_ego, inp.v_cruise_kph) and self._slow_lead(inp)):
      self.lead_since = None
    elif self.lead_since is None:
      self.lead_since = now
    self.block_reason = self._idle_block_reason(inp)
    if self.block_reason:
      self.cond_since = None
      return
    if self.cond_since is None:
      self.cond_since = now
    if now - self.cond_since < READY_CONFIRM_S or now - self.last_cmd_time < CMD_SPACING_S:
      return
    self.original_kph = inp.v_cruise_kph
    self.boost_observed = None
    self.restore_pending = False
    self.boost_allowed = self._boost_permitted(inp)
    self._enter(CHANGE_LEFT, now)
    self.position.start(0)
    self._set_lane("LEFT", now)
    print(f"AutoOvertake: start (set {inp.v_cruise_kph:.0f}, lead {inp.lead_v * 3.6:.0f} km/h at {inp.lead_d:.0f} m)")

  def _update_change(self, inp, direction, driver_override):
    now = inp.now
    elapsed = now - self.state_time
    returning = direction == "right"
    if self.saw_starting:
      # Already moving: DesireHelper finishes or cancels the change itself, only its result matters here.
      paused = self._paused(inp, driver_override)
      if self.state == IDLE:
        return
      if (self._danger_ahead(inp.right_near if returning else inp.left_near) or inp.brake_pressed or
          (returning and (self._right_rear_car(inp, RIGHT_REAR_ABORT_M) or
                         (self.lane != "RIGHT_NOW" and self._right_rear_closing())))):
        self.aborting = True
      if not returning and self._oncoming(inp):
        self.aborting = self.oncoming_abort = True
      if not returning and self._left_rear_approach(inp):
        self.aborting = self.rear_abort = True
      if self.aborting:
        self._set_lane("ABORT", now)  # DesireHelper goes back to the lane unless the line is already crossed
      elif paused or not inp.slot_owned:
        self._set_lane("NONE", now)
    elif returning and (driver_override or not inp.slot_owned):
      self._hold_return(inp)  # a tap on the brake or another command: we are still in the passing lane
      return
    elif driver_override:
      self._finish(inp, False, "driver")
      return
    elif not inp.slot_owned:
      self._finish(inp, False, "command slot taken")
      return
    elif not returning and self._oncoming(inp):
      self._finish(inp, False, "oncoming")
      return
    other = "right" if direction == "left" else "left"
    if inp.lc_dir == other and inp.lc_state != LC_OFF:
      self._finish(inp, False, "opposite lane change")
      return

    if inp.lc_state == LC_PRE:
      self.saw_pre = True
      self.signalled |= inp.signalling
      self.lamp_seen |= inp.blinker_on
    if inp.lc_dir == direction and inp.lc_state == LC_STARTING:
      if not self.saw_starting:
        self.start_time = now
      self.saw_starting = True

    if inp.lc_dir == direction and inp.lc_state == LC_FINISHING:
      if returning:
        self._set_lane("NONE", now)
        if self.finishing_since is None:
          self.finishing_since = now
        if self.position.shift >= 0 or not self.position.stayed("right"):
          self._finish(inp, True, "returned")
      else:
        self._set_lane("NONE", now)
        self._enter_passing(now)
      return

    if self.saw_starting:
      if inp.lc_state in (LC_OFF, LC_PRE) and returning:
        if self.position.shift < 0 and self.finishing_since is None and inp.steering_pressed and not self.aborting and not inp.right_bsd:
          self._finish(inp, False, "lane change cancelled")  # the driver steered against it
        else:
          self._hold_return(inp)  # still in the passing lane, or at the line: _check_lane decides, never forget it
          self.return_retry_at = now + RETURN_RETRY_S
      elif inp.lc_state in (LC_OFF, LC_PRE):
        if self.position.shift < 0:
          self._enter_passing(now)  # cancelled too late, we are across
          return
        self.adopt_until = now + LANE_ADOPT_S
        reason = "lane change cancelled"
        if self.oncoming_abort:
          reason = "oncoming"
        elif self.rear_abort:
          reason = "car coming from behind"
        elif self.aborting and not inp.brake_pressed:
          reason = "car ahead in the target lane"
        self._finish(inp, False, reason)
      elif now - self.start_time > CHANGE_TOTAL_TIMEOUT_S:
        self._finish(inp, False, "lane change too long")
      return

    if self.position.shift != (-1 if returning else 0):
      self._finish(inp, False, "driver lane change")  # steered over by hand while the indicator was flashing
      return

    # Not started yet: the request may still wait for DesireHelper admission or its indicator lead time.
    # Traffic can change meanwhile: withdraw without a penalty and decide again from the start.
    if returning and (not inp.radar_ok or inp.right_bsd or inp.right_line_raw not in DASHED_LINES or not self._right_front_clear(inp) or
                      (self.lane != "RIGHT_NOW" and (not inp.bsd_ok or self._right_rear_closing() or
                                                     self._right_rear_car(inp, RIGHT_REAR_HOLD_M)))):
      self._hold_return(inp)
      return
    if self._slow_lead(inp):
      self.lead_lost_since = None
    elif self.lead_lost_since is None:
      self.lead_lost_since = now
    lead_gone = self.lead_lost_since is not None and now - self.lead_lost_since >= LEAD_LOST_S
    if not returning and (self._left_blocked(inp) or lead_gone or self._too_slow(inp)):  # nothing left to pass: stay in the lane as well
      lane = self._withdraw(inp)
      self._reset_maneuver(now)
      self.lane = lane
      self.last_cmd_time = now
      return
    if self.saw_pre and inp.lc_state == LC_OFF:
      if returning and not inp.steering_pressed:
        self._hold_return(inp)
        self.return_retry_at = now + RETURN_RETRY_S
      else:
        self._finish(inp, False, "request cancelled")
    elif returning and elapsed > CHANGE_START_TIMEOUT_S:
      self._hold_return(inp)  # DesireHelper never admitted it (a car beside us): try again until the pass times out
    elif elapsed > CHANGE_START_TIMEOUT_S:
      self._finish(inp, False, "indicator not lit" if self.signalled and not self.lamp_seen else "no lane change start")
    elif not returning and inp.left_line_raw not in DASHED_LINES:
      self._finish(inp, False, "left line not white dashed")
    elif not returning and not self._lane_position_ok(inp):
      self._finish(inp, False, "leftmost lane")
    elif not returning and (inp.exit_near or not inp.highway or (self.enforcement_mode == 0 and inp.enforcement)):
      self._finish(inp, False, "conditions changed")

  def _hold_return(self, inp):
    """Withdraw the return request without giving it up."""
    self._set_lane(self._withdraw(inp), inp.now)
    self._enter(PASSING, self.pass_time)  # keep the time in the left lane
    self.clear_since = self.cond_since = None

  def _check_lane(self, inp):
    """False when the lane lines show that we are not in the passing lane (any more), which ends the pass."""
    now = inp.now
    settling = now - self.pass_start <= LANE_CONFIRM_S
    if self.lane_assumed and settling and self.position.shift == -2:
      self.position.shift = -1  # the crossing itself, seen late
      self.lane_assumed = False
    if self.position.shift == -1:
      self.lane_confirmed = True
    elif not self.lane_confirmed and self.position.shift == 0:
      if settling and self.position.seen and self.position.sure:
        return True
      if self.position.stayed("left"):
        self._finish(inp, False, "lane change cancelled")  # the change ran, but the car never left its lane
        return False
      self.lane_confirmed = self.lane_assumed = True  # unclear lines: trust the lane change state
      self.position.shift = -1
    if self.position.shift == -1 or inp.lc_state not in (LC_OFF, LC_PRE):
      self.away_since = None
    elif self.away_since is None:
      self.away_since = now
    elif now - self.away_since >= LANE_SETTLE_S:
      if self.position.shift == 0 and now < self.return_retry_at:
        self.adopt_until = now + LANE_ADOPT_S
        self._finish(inp, True, "returned")  # the return was cancelled too late to stay
      else:
        drifted_back = self.adopted and self.position.shift == 0 and now - self.pass_start < LANE_ADOPT_S
        self._finish(inp, False, "lane change cancelled" if drifted_back else "driver lane change")  # or steered by hand
      return False
    return True

  def _recapture(self, inp):
    """A change that began in the moment its request was withdrawn is still ours: cancel it and follow its result."""
    if self.withdrawn is None:
      return
    withdrawn_at, state = self.withdrawn
    direction = "left" if state == CHANGE_LEFT else "right"
    if inp.now - withdrawn_at > WITHDRAW_RACE_S:
      self.withdrawn = None
    elif inp.lc_state == LC_STARTING and inp.lc_dir == direction and self.state == (IDLE if direction == "left" else PASSING):
      self.withdrawn = None
      if direction == "right":
        self.pass_time = self.state_time
      self._enter(state, inp.now)
      self.saw_starting = True
      self.aborting = inp.slot_owned
      self.start_time = inp.now

  def _update_passing(self, inp, driver_override):
    now = inp.now
    # Our own left change ends through laneChangeFinishing, and may wait in preLaneChange while its lamp is still lit.
    # Waiting there moves nothing: only a change that starts is the driver's.
    own_tail = inp.lc_state == LC_FINISHING and inp.lc_dir == "left"
    if inp.lc_state in (LC_STARTING, LC_FINISHING) and not own_tail:
      self._finish(inp, False, "driver lane change")
      return None
    if not self._check_lane(inp):
      return None
    if self._paused(inp, driver_override):
      self.clear_since = self.cond_since = self.right_empty_since = None
      self.return_reason = "브레이크" if inp.brake_pressed else "제어일시해제"
      return None

    if inp.highway:
      self.highway_time = now
    elif now - self.highway_time > HIGHWAY_LOST_S:
      self._finish(inp, False, "conditions changed")
      return None

    speed_cmd = None
    if now - self.state_time > PASS_BOOST_MAX_S:
      self.boost_allowed = False
      if self.boost_active:
        self.restore_pending = True
    if not self._boost_permitted(inp):
      self.boost_allowed = False
      if self.boost_active:
        self.restore_pending = True  # entered an enforcement zone: drop the boost, keep the pass
    elif self.boost_allowed and not self.boost_done and self._can_command(inp):
      self.boost_done = True
      target = int(round(min(MAX_SET_SPEED_KPH, self.original_kph + self.boost_kph)))
      # A set speed the driver changed during the lane change wins over the boost.
      unchanged = abs(inp.v_cruise_kph - self.original_kph) <= SET_SPEED_TOLERANCE_KPH
      if unchanged and target > self.original_kph:
        self.boost_active = True
        self.boost_time = now
        self.boost_observed = None
        self.last_cmd_time = now
        speed_cmd = target

    # The set speed we come back to; a set speed the driver changed counts from then on.
    self.reference_kph = self.original_kph if self.boost_active else inp.v_cruise_kph

    # Evidence that the passed car is behind us.
    if inp.right_bsd:
      self.right_bsd_seen = True
    elif self.right_bsd_seen:
      self.passed = True
    # The corner radar reports only x >= 0: a car we pass runs alongside, then
    # drops out (or the nearest track jumps to a farther car).
    near_right = [d for d, vr in inp.right_leads if _finite(d, vr) and 0.0 <= d < RIGHT_TRACK_RANGE_M]
    nearest = min(near_right) if near_right else None
    if not inp.radar_ok:
      nearest = None  # a dropout is no evidence
    elif self.right_track_d is not None and self.right_track_d < RIGHT_TRACK_PASSED_M and \
       (nearest is None or nearest > self.right_track_d + RIGHT_TRACK_JUMP_M):
      self.passed = True
    self.right_track_d = nearest

    # The slower car left for an exit or another lane: no car on the right would hold us back for long enough.
    # Faster traffic there does not count, or a busy right lane would keep us left for good.
    slow_d = self._right_slow_car(inp)
    self.right_seen |= inp.right_bsd or bool(inp.right_leads)
    if slow_d is not None or inp.right_bsd or not (inp.radar_ok and self.side_radar_seen):
      self.right_empty_since = None
    elif self.right_empty_since is None:
      self.right_empty_since = now
    gone_left = RIGHT_GONE_S if self.right_seen else RIGHT_NEVER_SEEN_S
    if self.right_empty_since is not None:
      gone_left = round(gone_left - (now - self.right_empty_since), 3)
      self.passed |= gone_left <= 0

    if not (inp.lead_status and _finite(inp.lead_v) and inp.lead_v < ONCOMING_SPEED):
      self.emergency_since = None
    elif self.emergency_since is None:
      self.emergency_since = now
    emergency = self.emergency_since is not None and now - self.emergency_since >= EMERGENCY_CONFIRM_S
    # The left lane turned out to be no faster: stop trying and go back behind the slower car once there is room.
    if not self._no_gain(inp):
      self.no_gain_since = None
    elif self.no_gain_since is None:
      self.no_gain_since = now
    no_gain = self.no_gain_since is not None and now - self.no_gain_since >= NO_GAIN_S
    # Returning just to be held up by the next slower car means two more lane changes: pass it as well.
    next_car = slow_d is not None and self._held_up_soon(inp)
    ready = (self.passed and not next_car) or inp.exit_near or emergency or no_gain
    # The return delay counts only a clear right side, so it is not repeated once a solid line turns dashed.
    front_clear = self._right_front_clear(inp)
    if inp.right_bsd or not front_clear:
      self.clear_since = self.cond_since = None
    elif self.clear_since is None:
      self.clear_since = now
    clear_time = now - self.clear_since if self.clear_since is not None else 0.0
    left = 0.0 if emergency else round(self.return_delay_s - READY_CONFIRM_S - clear_time, 3)
    retry = self.return_retry_at - now
    self.return_reason = next((reason for ok, reason in (
      (inp.radar_ok or emergency, "레이더정보없음"),
      ((self.lane_confirmed and self.away_since is None) or emergency, "차로확인중"),
      (ready or slow_d is None, f"느린차{slow_d or 0:.0f}m"),
      (inp.bsd_ok or emergency, "BSD정보없음"),
      (not inp.right_bsd, "오른쪽BSD"),
      (emergency or not (self._right_rear_car(inp, RIGHT_REAR_START_M) or self._right_rear_closing()), "오른쪽뒤차"),
      (front_clear, "오른쪽차량"),
      (inp.lines_sure or inp.left_line_m is None or emergency, "차선인식"),
      (inp.right_line_raw in DASHED_LINES, f"오른쪽차선{inp.right_line_raw}"),  # never cross solid, yellow or unknown
      (ready or self.right_empty_since is not None, "옆레이더없음"),
      (ready, f"옆차확인{math.ceil(gone_left)}초"),
      (emergency or inp.lc_state != LC_PRE, "깜빡이끄는중"),
      (left <= 0, f"옆차확인{math.ceil(left)}초"),
      (retry <= 0 or emergency, f"재시도{math.ceil(retry)}초"),
    ) if not ok), "")
    if self.return_reason == "":
      if self.cond_since is None:
        self.cond_since = now
      confirm = 0.0 if emergency else READY_CONFIRM_S
      if now - self.cond_since >= confirm and speed_cmd is None and self._can_command(inp):
        self.pass_time = self.state_time
        self._enter(CHANGE_RIGHT, now)
        self.position.start(-1)  # _check_lane has just confirmed it
        self.cond_since = None
        self._set_lane("RIGHT_NOW" if emergency else "RIGHT", now)
        print("AutoOvertake: return right")
        return None
    else:
      self.cond_since = None

    return speed_cmd  # never forgotten while waiting: we are still in the passing lane
