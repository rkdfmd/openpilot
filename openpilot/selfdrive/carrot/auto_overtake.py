"""Highway automatic overtaking (AutoOvertake, default OFF).

Pure decision logic. carrot_serv feeds plain values every navi update (20 Hz)
and publishes the result through the existing carrotMan command slot:

  * a held lane request  ("OVERTAKE", "LEFT" / "RIGHT" / "NONE"), honoured by
    DesireHelper only while carrotMan is fresh. The DesireHelper lane-change
    FSM keeps every existing admission check (geometry, lane-line policy,
    BSD, side radar objects, torque settings).
  * a one-shot ("BOOST", "<km/h>") that raises the set speed for the pass and
    ("BOOST", "0") that ends it. cruise.py keeps the driver's own set speed and
    restores it by itself on a brake or cancel, see auto_overtake_boost.py.

Sequence: a slower lead holds the car below the set speed -> change left ->
optional boost -> the passed car is behind (right BSD on->off, or the right
front radar track ran alongside and vanished) -> return right -> restore the
original set speed. Anything unclear ends the attempt without a new lane
request; the driver keeps the car.

Right first (own setting, roads with three or more lanes): when the lane on
the right is free as well, one change to the right replaces all of that. The
car stays there: cutting back in ahead of the car it went past would be an
illegal pass on the right. Held up again, it goes back left to its lane.
"""
import math
from collections import deque
from dataclasses import dataclass, field

from openpilot.selfdrive.carrot.auto_overtake_lane import LanePosition, RightLane
from openpilot.selfdrive.carrot.auto_overtake_steady import SHORT_S, Steady
from openpilot.selfdrive.carrot.auto_overtake_tracks import FallingBack, PassedCar, TargetCar
from openpilot.selfdrive.carrot.auto_overtake_line import SOLID, UNCLEAR, LineColour, dashed
from openpilot.selfdrive.controls.lib.desire_lib.hidden_car import STEADY_LIMIT_S, HiddenCar
from openpilot.selfdrive.controls.lib.desire_lib.side_guard import close_corner, close_track

IDLE = "idle"
CHANGE_LEFT = "left"
PASSING = "pass"
CHANGE_RIGHT = "right"         # the return
MOVE_RIGHT = "moveright"       # right first: into a free lane on the right, without a return

LC_OFF = "off"
LC_PRE = "preLaneChange"
LC_STARTING = "laneChangeStarting"
LC_FINISHING = "laneChangeFinishing"

MIN_SPEED_KPH = 60.0
# The rear radar shows 25 m. A left-lane car at about our set speed must still be able to brake for us when it was just
# out of sight as we crossed the line: 40 km/h faster needs 2.5 m/s2, 70 km/h faster would need 8. Waiting for some
# time after a fast car has passed did not make this any safer in simulations: the next one is just as invisible.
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
LIMIT_LASTS_S = 10.0            # section control or a road limit; a curve is over sooner, and slows only us
# A clearly slower car is passed before we come up behind it: the check starts so early that we are across the line
# about where the distance control would begin to brake for that car.
EARLY_LEAD_MIN_KPH = 40.0       # slower ones are a jam or an obstacle: braking comes first
EARLY_FOLLOW_S = 1.5            # following distance
EARLY_FOLLOW_M = 6.0
EARLY_BRAKE = 2.5               # m/s2, as the distance control plans
EARLY_CHANGE_S = 5.0            # three flashes and the way to the line
EARLY_RANGE_M = 195.0           # as far as the stock radar object reaches
PASS_REACH_S = 40.0             # beyond the distance above: the car must be passed within this time, or we sit in the passing lane
PASS_REACH_M = 20.0             # from its rear bumper to the return
EARLY_KEEP = 1.1                # a car that counted a moment ago may be this much farther away (and 1.5 km/h faster)
# Room behind the next car on the right: the gap shrinks until the distance control follows that car, then gentle braking
# must be enough to settle a second behind it. Waiting for a right lane without slower cars kept us left for minutes.
RETURN_LEAD_S = 5.0             # ready text, three flashes and the first movement
RETURN_SIGNAL_S = 3.0           # the part of it after the lane request
RETURN_COAST = 0.8              # m/s2 while the raised set speed ends
RETURN_BRAKE = 1.0              # m/s2
RETURN_KEEP = 0.85              # an announced return is dropped only when the room gets clearly too small
RETURN_KEEP_S = 3.0             # also right after a short interruption
RETURN_GAP_MIN_M = 20.0
# The slower car took an exit or another lane instead of falling behind. A car merely hidden between the front radar
# and the blind-spot sensor shows up again within this time; one never seen on the right needs longer.
RIGHT_GONE_S = 4.0
RIGHT_GONE_FAR_S = 9.0          # the radar loses a far car more often
RIGHT_GONE_FAR_M = 60.0
RIGHT_NEVER_SEEN_S = 6.0
RIGHT_SLOW_RANGE_M = 150.0
# A corner radar sees 45 m: a slower car farther ahead is not gone, we have not come up to it yet. From its last distance
# and speed it must be this much inside the range before an empty right lane means anything.
RIGHT_RANGE_MARGIN_M = 10.0
CORNER_RANGE_M = 45.0
RIGHT_RANGE_WAIT_S = 20.0
RIGHT_RANGE_CLOSING_S = PASS_REACH_S + 5.0  # as long as we really come up to it
PAUSE_MAX_S = 10.0              # braking or a control/sensor dropout pauses a pass; longer ends it
PAUSE_BOOST_S = 1.0             # shorter dropouts keep the raised set speed
BOOST_AGAIN_S = 1.0             # raise it again once the reason that ended it has been gone this long
BOOST_REPEAT_S = 1.0            # cruise.py has not raised the set speed this long after it was asked to
BOOST_TRIES = 5
BOOST_END_S = 1.0               # carState may still show the raised set speed this long after its end was sent
ENDED_SHOW_S = 8.0              # how long the reason of an ended pass stays on screen
COOLDOWN_SUCCESS_S = 20.0
COOLDOWN_EARLY_S = 10.0         # for the next one that the radar measures: do not close up to it again first
COOLDOWN_ABORT_S = 60.0
CMD_SPACING_S = 0.5
SPEED_EDGE_KPH = 2.0            # following a car at exactly such a limit must not switch a pass off and on
RIGHT_BOOST_S = 20.0            # a raised speed after a move right, until the car on the left is behind us
RIGHT_BOOST_CLEAR_S = 1.5       # nobody left to pass there
WAIT_NOTE_S = 1.5               # a change that has not begun to signal by then says why
RETURN_QUICK_CONFIRM_S = 0.5    # the same for a return in front of a car that measurably falls back
READY_CONFIRM_S = 1.0           # green "ready" text this long before the request, every gate open; the last part of sustain_s behind the lead
SET_SPEED_TOLERANCE_KPH = 1.5
LEFT_LANE_PROB_MIN = 0.5
# Known white dashed / inner-dashed only. Yellow (centre line), blue (bus-only lane), solid and unknown never.
DASHED_LINES = (10, 15)
# The next lane need not allow the set speed: it is worth a pass when its cars drive clearly faster than the one ahead.
GAIN_KPH = 8.0
GAIN_KEEP_KPH = 5.0             # the same while the indicator flashes
BETTER_KPH = 5.0                # right first, unless the left lane is faster than the right one by more than this
# Room behind the next car there: the following distance, what we close up during the change, and gentle braking.
LANE_FRONT_MIN_M = 30.0
LANE_FRONT_S = 1.5
LANE_FRONT_BRAKE = 1.5          # m/s2
SIDE_CLEAR_S = 1.5              # the lane must stay free this long: a radar track can drop out for a moment
MOVING_GAP_MIN_M = 15.0
MOVING_TTC_S = 4.0
# Rear corner distance. The car reports at most 24.9 m (24.9/25.0 also mean "nothing"), so a fast car farther
# back cannot be seen at all: use the whole range, and keep watching it until the line is crossed.
REAR_RANGE_M = 24.5
REAR_WORKS_M = 20.0
# Right first: only into an open lane of the road, never into an exit, merging, climbing or closed shoulder lane.
RIGHT_LANE_USED_MPS = 11.0      # a car driving there
RIGHT_LANE_WIDTH_M = (2.6, 4.6) # as far ahead as the model sees it well: an exit widens, an ending lane narrows
RIGHT_LANE_PROB_MIN = 0.5
RIGHT_SHAPE_LOST_S = 0.3        # the outer line is the model's least certain one: ignore a few odd frames
PASSED_GAP_M = 100.0            # never move left in front of a car that we went past on its right closer than this
PASSED_SLOWER_GAP = (50.0, 2.0) # unless it is slower than we are now: metres, and seconds of our own speed
RIGHT_RETRY_S = 120.0           # after a move right that did not work out, only the left side is used this long
# Only that side did not work out (a car turned up, or the change was not admitted): look at the other side next, and at
# this one again soon. After SIDE_TRIES of them in a row both sides wait for COOLDOWN_ABORT_S.
SIDE_REASONS = ("car ahead in the target lane", "car coming from behind", "car coming from behind on the right",
                "no lane change start", "left line not white dashed", "right line not white dashed", "leftmost lane")
OTHER_SIDE_S = 5.0              # back in the middle of the lane, as LANE_ADOPT_S
SIDE_RETRY_S = 15.0
SIDE_TRIES = 3
SIDE_TRIES_S = 120.0
# The right lane is only not confirmed for a moment (one odd sensor frame, a car that has just left): wait instead of
# going left, or a single frame decides the side.
RIGHT_RECENT_S = 0.7
RIGHT_WAIT_S = 4.0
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
RETURN_DOUBT_S = 0.2            # a value that is wrong for a frame or two does not switch the indicator off again
RETURN_RETRY_S = 10.0           # after a return that was cancelled while moving
LANE_SETTLE_S = 0.5             # the model may relabel the lines back and forth at the crossing
LANE_CONFIRM_S = 3.0
LANE_ADOPT_S = 5.0              # a cancelled left change may still drift across the line
REAR_CONFIRM_S = 0.1            # during the change, ignore a single odd sample
RIGHT_TRACK_RANGE_M = 60.0
RIGHT_TRACK_PASSED_M = 12.0
RIGHT_TRACK_JUMP_M = 15.0
REASON_NO_SLOW_LEAD = "느린앞차없음"
REASON_EXIT_NEAR = "분기2km이내"
REASON_LEFTMOST = "1차로"
REASON_SOLID = "왼쪽실선"
# The camera may say this for a moment only: the wait goes on where it was. A car nearby starts it again.
LINE_REASONS = ("왼쪽차선색확인", "차선정보없음", REASON_LEFTMOST, REASON_SOLID, "왼쪽차로인식", "차선인식")
SIDE_NAMES = {"left": "왼쪽", "right": "오른쪽"}
DONE_LABELS = {
  "moved right": "오른쪽차로유지",
  "back left": "원래차로",
}
ENDED_LABELS = {
  "disabled": "설정꺼짐",
  "switched off": "LFA버튼꺼짐",
  "driver": "브레이크·제어해제",
  "driver lane change": "운전자차로변경",
  "command slot taken": "다른명령",
  "oncoming": "마주오는차",
  "car ahead in the target lane": "옆차로앞차",
  "car coming from behind": "왼쪽뒤차접근",
  "car coming from behind on the right": "오른쪽뒤차접근",
  "opposite lane change": "반대차로변경",
  "lane change cancelled": "차로변경취소",
  "lane change too long": "차로변경지연",
  "request cancelled": "요청취소",
  "indicator not lit": "깜빡이안켜짐",
  "no lane change start": "차로변경시작안됨",
  "left line not white dashed": "왼쪽차선변경됨",
  "right line not white dashed": "오른쪽차선변경됨",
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
  v_cruise_kph: float = 0.0       # current set speed, as displayed
  limit_kph: float = math.inf     # navigation allows no more here: camera, section, curve; as displayed
  speed_ratio: float = 1.0        # real speed / displayed speed: cars show a few km/h more than they drive
  highway: bool = False           # explicit motorway / controlled-access road
  lane: int = 0                   # 1 = leftmost, 0 = unknown (only some cars publish lane data)
  lane_count: int = 0
  left_line_raw: int = -1         # carState.leftLaneLine raw code
  right_line_raw: int = -1        # carState.rightLaneLine raw code
  left_lane_prob: float = 0.0     # model left outer line probability
  right_lane_prob: float = 0.0    # model right outer line probability
  right_lane_width: tuple = ()    # (narrowest, widest) right lane ahead
  left_edge_m: float = math.nan   # from our left line to the edge, only for checking a yellow boundary
  right_edge_m: float = math.nan  # from our right line to the edge of the road, nan = not clear
  right_end_m: float = math.inf   # the lane on the right ends or becomes an exit there
  home_end_m: float = math.inf    # the same, about to happen: no return into it
  left_line_m: float | None = None   # car centre to the left / right line of the current lane
  right_line_m: float | None = None
  lines_sure: bool = False
  left_bsd: bool = True
  left_rear_d: float = 0.0        # rear-left corner radar distance, 0 = nothing or not reported
  right_bsd: bool = True
  right_rear_d: float = 0.0       # rear-right corner radar distance, 0 = nothing or not reported
  left_front_d: float = 0.0       # front corner distances shown by the car itself, 0 = nothing or not reported
  right_front_d: float = 0.0
  bsd_ok: bool = False            # the blind-spot message is fresh; without it "no car" means nothing
  lead_status: bool = False
  lead_d: float = 0.0
  lead_v: float = 0.0             # absolute lead speed, m/s
  lead_radar: bool = False        # measured by the radar, not only seen by the camera
  left_leads: tuple = field(default_factory=tuple)    # (dRel, vRel)
  right_leads: tuple = field(default_factory=tuple)   # (dRel, vRel), next lane only
  right_cars: tuple = field(default_factory=tuple)    # the same and cars hugging our right line, for a move right
  left_near: tuple = field(default_factory=tuple)     # raw tracks measured from our lane lines: these stay right
  right_near: tuple = field(default_factory=tuple)    # while the model path bends into the target lane
  left_beside: tuple = field(default_factory=tuple)   # (dRel, vRel, distance to the side) of all these cars, for HiddenCar
  right_beside: tuple = field(default_factory=tuple)
  side_radar: bool = False        # any side track at all, whatever its lane
  radar_ok: bool = False
  enforcement: bool = False       # speed camera or section enforcement zone
  exit_near: bool = False         # turn / fork / exit guidance close ahead
  lc_state: str = LC_OFF          # modelV2.meta.laneChangeState
  lc_dir: str = "none"            # modelV2.meta.laneChangeDirection
  signalling: bool = False        # modelV2 requests the indicator for a lane change
  slot_owned: bool = True         # nobody else wrote the carrotMan command slot
  slot_quiet: bool = True         # no foreign command in the last CMD_SPACING_S

  @property
  def left_boundary_conflict(self):
    """Evidence against calling a yellow line the median. Never permission to cross it."""
    if not self.highway:
      return False
    indexed = 1 <= self.lane <= self.lane_count < 15
    if indexed and self.lane > 1:
      return True
    if not self.lines_sure or not _finite(self.left_edge_m):
      # Lane count alone and a missing outer marking cannot confirm the median.
      return not indexed or (self.lines_sure and self.left_lane_prob >= LEFT_LANE_PROB_MIN)
    return not 0.0 <= self.left_edge_m < RIGHT_LANE_WIDTH_M[0]

  @property
  def left_lane_shown(self):
    """Something other than the colour of our line shows a lane on the left: the map, the room up to the edge or its outer line."""
    if 1 <= self.lane <= self.lane_count < 15:
      return self.lane > 1
    if self.lines_sure and _finite(self.left_edge_m):
      return self.left_edge_m >= RIGHT_LANE_WIDTH_M[0]
    return _finite(self.left_lane_prob) and self.left_lane_prob >= LEFT_LANE_PROB_MIN

  def occupied(self, side):
    if side == "left":
      front, rear, groups = self.left_front_d, self.left_rear_d, (self.left_leads, self.left_near, self.left_beside)
    else:
      front, rear = self.right_front_d, self.right_rear_d
      groups = (self.right_leads, self.right_cars, self.right_near, self.right_beside)
    return (close_corner(front, rear)
            or any(close_track(track[0], track[1]) for tracks in groups for track in tracks))

  @property
  def target_kph(self):
    """The real speed we could drive. A car at the speed limit that slows us as well does not hold us up."""
    return min(self.v_cruise_kph, self.limit_kph) * self.speed_ratio


@dataclass
class OvertakeOutput:
  lane: str = "NONE"              # held lane request
  boost_kph: int | None = None    # one-shot: raise the set speed by this much, 0 = back to the driver's own
  status: str = IDLE


class AutoOvertake:
  def __init__(self):
    self.enabled = False
    self.switched_on = True       # the long LFA press; carrot_serv starts every drive with False
    self.right_first = False
    self.right_reason = ""       # why the right lane is not used although the road has one
    self.side = "left"            # where the next pass goes
    self.blocked_time = {"left": -math.inf, "right": -math.inf}
    self.left_shown_at = -math.inf  # when something other than the line's colour last showed a lane on the left
    self.left_rear_max = 0.0      # longest rear distance shown so far; far enough proves that the value works
    self.right_rear_max = 0.0
    self.right_rear_track = deque()  # (time, distance) of the nearest car behind on the right
    self.abort_until = 0.0        # a withdrawn request reads "ABORT" until then
    self.rear_since = {"left": None, "right": None}  # a car has been reported behind on that side since then
    self.right_lane = RightLane()
    self.right_shape_bad = None   # the lane on the right has looked like no ordinary lane since then
    self.left_blocked_until = self.right_blocked_until = 0.0
    self.side_failures = deque(maxlen=SIDE_TRIES)  # when a change to one side did not work out
    self.right_open_at = -math.inf   # the right lane was free at this time
    self.right_wait_since = None
    self.passed_car = PassedCar()
    self.target = TargetCar()
    self.falling_back = FallingBack()
    self.line = {side: LineColour() for side in SIDE_NAMES}
    self.beside = {side: HiddenCar(STEADY_LIMIT_S) for side in SIDE_NAMES}
    self.right_of_home = 0        # lanes we moved right of the driver's lane: from there one change left is no pass
    self.speed_diff_kph = 4.0
    self.sustain_s = 5.0
    self.boost_kph = 0.0
    self.return_delay_s = 3.0
    self.enforcement_mode = 0     # 0: no start in zones, 1: no boost in zones, 2: boost allowed
    self.cooldown_until = self.early_from = 0.0
    self.slow_lead = None         # (time, distance, speed) of the slower car ahead, kept for LEAD_LOST_S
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
    self.clear, self.return_ready, self.right_empty, self.ready = Steady(), Steady(), Steady(), Steady()
    self.target_back_since = self.return_bad_since = None
    self.return_retry_at = 0.0
    # boost bookkeeping survives the maneuver so an aborted pass still restores
    self.original_kph = 0.0
    self.own_kph = 0.0            # real speed at the driver's own set speed, without the boost
    self.reference_kph = 0.0      # and what we could drive after the return: the same, or less where a limit lasts
    self.unlimited_at = -math.inf # navigation allowed the driver's own set speed at this time
    self.start_time = 0.0
    self.boost_active = False     # requested and not ended yet
    self.boost_by = 0
    self.boost_seen = False       # the set speed has really been raised
    self.boost_tries = 0
    self.boost_ended = -math.inf
    self.boost_fault_since = None
    self.boost_ok_since = None
    self.side_range = CORNER_RANGE_M  # the farthest car shown in a next lane on this drive, if farther
    self.right_boost = None       # (start, nobody left to pass since) of the raised speed after a move right
    self.limit_kph, self.shown_kph, self.in_zone = math.inf, 0.0, False
    self.v_ego = 0.0
    self.restore_pending = False
    self._reset_maneuver(0.0)

  # ── configuration ──
  def set_params(self, enabled, speed_diff_kph, sustain_s, boost_kph, return_delay_s, enforcement_mode, right_first=False):
    self.enabled = bool(enabled)
    self.right_first = bool(right_first)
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
    self.ready.reset()
    self.lead_since = None        # slower lead holding us back, whatever the other gates say
    self.pause_since = None
    self.saw_pre = False
    self.saw_starting = False
    self.aborting = False
    self.rear_abort = False
    self.oncoming_abort = self.driver_abort = False
    self.signalled = False
    self.lamp_seen = False
    self.boost_allowed = False
    self.boost_done = False
    self.right_bsd_seen = False
    self.passed = False
    self.right_track_d = None
    self.right_seen = False
    self.right_empty.reset()
    self.target_back_since = None
    self.no_gain_since = None
    self.announced_until = -math.inf  # the return was announced on screen a moment ago
    self.highway_time = now
    self.finishing_since = None
    self.lane_confirmed = False
    self.lane_assumed = False
    self.adopted = False          # a cancelled change went across the line after all
    self.pass_start = now
    self.clear.reset()
    self.return_ready.reset()
    self.return_reason = None     # None: not passing yet, "": return starts, else what holds it

  def _withdraw(self, inp):
    """End the lane request. "ABORT" also stops a change that DesireHelper started before it saw the withdrawal."""
    self.boost_allowed = False
    if self.state in (CHANGE_LEFT, CHANGE_RIGHT, MOVE_RIGHT) and not self.saw_starting:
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
    self.oncoming_abort = self.driver_abort = False
    self.signalled = False
    self.lamp_seen = False
    self.return_bad_since = None
    self.finishing_since = None

  def _enter_passing(self, now):
    self._set_lane("NONE" if self.lane != "ABORT" else "ABORT", now)
    self._enter(PASSING, now)
    self.falling_back.reset()
    self.right_bsd_seen = False
    self.passed = False
    self.right_track_d = None
    self.right_seen = False
    self.right_empty.reset()
    self.target_back_since = None
    self.no_gain_since = None
    self.highway_time = now
    self.ready.reset()
    self.clear.reset()
    self.return_ready.reset()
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

  def _wait_s(self, inp):
    """How long a slower car has to hold us up first."""
    return READY_CONFIRM_S if inp.lead_radar else self.sustain_s  # the camera alone is not sure enough of the speed

  def _can_command(self, inp):
    return inp.slot_quiet and inp.now - self.last_cmd_time >= CMD_SPACING_S

  def _finish(self, inp, success, reason):
    self.last_event = reason
    self.ended_until = 0.0 if success and reason not in DONE_LABELS else inp.now + ENDED_SHOW_S
    one_side = not success and self.state in (CHANGE_LEFT, MOVE_RIGHT) and reason in SIDE_REASONS
    if success:
      self.side_failures.clear()
    elif one_side:
      self.side_failures.append(inp.now)
      if self.state == CHANGE_LEFT:
        self.left_blocked_until = inp.now + SIDE_RETRY_S
      else:
        self.right_blocked_until = inp.now + SIDE_RETRY_S
      if len(self.side_failures) == SIDE_TRIES and inp.now - self.side_failures[0] < SIDE_TRIES_S:
        self.side_failures.clear()
        one_side = False
    elif self.state == MOVE_RIGHT:
      self.right_blocked_until = inp.now + RIGHT_RETRY_S
    self.block_reason = REASON_NO_SLOW_LEAD  # re-evaluated on the next idle frame
    if self.boost_active:
      self.restore_pending = True
    self.cooldown_until = inp.now + (COOLDOWN_SUCCESS_S if success else OTHER_SIDE_S if one_side else COOLDOWN_ABORT_S)
    self.early_from = inp.now + COOLDOWN_EARLY_S if success else self.cooldown_until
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

  def _yellow_doubt(self, inp):
    """Our left dashes stay yellow and nothing else shows a lane behind them. White a moment ago is not enough then."""
    return self.line["left"].sustained_yellow(inp.now) and inp.now - self.left_shown_at > SHORT_S

  def _update_slow_lead(self, inp):
    """The slower car that a pass is for: it holds us up, or it is one of the clearly slower ones and will do so soon."""
    slow = inp.lead_status and _finite(inp.lead_d, inp.lead_v, inp.v_ego, inp.v_cruise_kph) and inp.lead_d > 0.0
    if slow and inp.lead_v * 3.6 <= inp.target_kph - self.speed_diff_kph + 2.0:
      near = inp.lead_d < max(60.0, inp.v_ego * 3.0)
      held_below = inp.v_ego * 3.6 <= inp.target_kph - self.speed_diff_kph + 0.5  # the display counts whole km/h
      if near and held_below or self._early_lead(inp):
        self.slow_lead = (inp.now, inp.lead_d, inp.lead_v)
        return
    if self.slow_lead is not None and inp.now - self.slow_lead[0] >= LEAD_LOST_S:
      self.slow_lead = None

  def _early_lead(self, inp):
    keep = self.slow_lead is not None
    # We are not slowed down yet: only the full speed difference makes a pass worth it.
    slow_kph = inp.target_kph - self.speed_diff_kph + 0.5 + (1.5 if keep else 0.0)
    if not inp.lead_radar or not EARLY_LEAD_MIN_KPH <= inp.lead_v * 3.6 < slow_kph:
      return False
    closing = max(0.0, inp.v_ego - inp.lead_v)
    braking = EARLY_FOLLOW_M + EARLY_FOLLOW_S * inp.v_ego + closing * (inp.v_ego + inp.lead_v) / (2 * EARLY_BRAKE)
    added = self.boost_kph if not self.in_zone else 0.0
    reach = ((inp.target_kph + added) / 3.6 - inp.lead_v) * PASS_REACH_S - PASS_REACH_M
    near = max(braking + closing * (self.sustain_s + EARLY_CHANGE_S), reach)
    return inp.lead_d < min(EARLY_RANGE_M, near) * (EARLY_KEEP if keep else 1.0)

  @staticmethod
  def _too_slow(inp):
    return inp.v_ego * 3.6 < (inp.v_cruise_kph - MAX_SPEED_GAP_KPH - SPEED_EDGE_KPH) * inp.speed_ratio

  def _front_block(self, inp, side, keep=False):
    """Why that lane is no place to pass, or "": no slow car there, also further on, and room behind the next one."""
    slow_kph = inp.target_kph - self.speed_diff_kph + 2.0  # same limit as the car being passed
    if self.slow_lead is not None:
      slow_kph = min(slow_kph, self.slow_lead[2] * 3.6 + (GAIN_KEEP_KPH if keep else GAIN_KPH))
    for d, vr in inp.left_leads if side == "left" else inp.right_cars:
      if not _finite(d, vr):
        return SIDE_NAMES[side] + "차량"
      if d < 0:
        continue  # behind: blind spot and rear corner radar
      if (inp.v_ego + vr) * 3.6 <= slow_kph:
        return SIDE_NAMES[side] + "차로느림"
      closing = max(0.0, -vr)
      room = max(LANE_FRONT_MIN_M, inp.v_ego * LANE_FRONT_S) + closing * EARLY_CHANGE_S + closing ** 2 / (2 * LANE_FRONT_BRAKE)
      if d < room * (RETURN_KEEP if keep else 1.0):
        return SIDE_NAMES[side] + "차량"
    return ""

  @staticmethod
  def _lane_kph(inp, side):
    """How fast we could drive there: the slowest car ahead in that lane, at most our own target."""
    cars = inp.left_leads if side == "left" else inp.right_cars
    return min((max(0.0, (inp.v_ego + vr) * 3.6) for d, vr in cars if _finite(d, vr) and d >= 0), default=inp.target_kph)

  def _update_beside(self, inp, moved):
    lead = (inp.lead_d, inp.lead_v) if inp.lead_status and _finite(inp.lead_d, inp.lead_v) else None
    left, right = inp.left_beside or inp.left_leads, inp.right_beside or inp.right_leads + inp.right_cars
    for side, ahead, bsd, rear, front in (("left", left, inp.left_bsd, inp.left_rear_d, inp.left_front_d),
                                          ("right", right, inp.right_bsd, inp.right_rear_d, inp.right_front_d)):
      if moved:
        self.beside[side].reset()
      else:
        self.beside[side].update(inp.now, inp.v_ego, ahead, bsd, rear, front, lead, inp.radar_ok)

  def _passed_close(self):
    gap = self.passed_car.gap
    if gap is None:
      return False
    slower = self.passed_car.speed <= self.passed_car.v_ego
    return gap < (max(PASSED_SLOWER_GAP[0], PASSED_SLOWER_GAP[1] * self.passed_car.v_ego) if slower else PASSED_GAP_M)

  def _side_blocked(self, inp, side, keep=False):
    bsd = inp.left_bsd if side == "left" else inp.right_bsd
    return (bsd or inp.occupied(side) or not inp.bsd_ok or not inp.radar_ok or self._rear_car(inp, side) or
            bool(self._front_block(inp, side, keep)) or
            self.beside[side].hidden or (side == "left" and self._passed_close()))

  @staticmethod
  def _map_excludes_right(inp):
    return 0 < inp.lane_count < 3 or (0 < inp.lane_count < 15 and inp.lane == inp.lane_count)

  def _right_lane_reason(self, inp):
    """Why the lane on the right is not used, "" when it is an open lane of the road. None: no lane or no third one.

    A white dashed or a blue (bus-only) line on the left stands for a lane there. In the leftmost lane the map or the room
    up to the edge of the road has to show two more lanes on the right.
    """
    if self._map_excludes_right(inp):
      return None
    mapped = 0 < inp.lane < inp.lane_count < 15  # a lane of the road by the map, there are three at least
    three = mapped or self.line["left"].code in DASHED_LINES or inp.left_line_raw // 10 == 3 or 3 <= inp.lane_count < 15 or self.right_lane.third
    if not three or self.line["right"].code not in DASHED_LINES:
      return None
    checks = (
      (not _finite(inp.right_end_m), f"오른쪽차로끝{inp.right_end_m:.0f}m"),
      (inp.now >= self.right_blocked_until, "오른쪽재시도대기"),
      (self.right_lane.remaining <= 0, f"오른쪽차로확인{max(0.1, self.right_lane.remaining / 1000):.1f}km"),
      (mapped or self.right_lane.ordinary, "오른쪽차로미사용"),
      (not self._right_shape_lost(inp), "오른쪽차로인식"),
    )
    return next((reason for ok, reason in checks if not ok), "")

  def _right_shape_lost(self, inp):
    return self.right_shape_bad is not None and inp.now - self.right_shape_bad >= RIGHT_SHAPE_LOST_S

  def _home_ends(self, inp):
    """The lane that we would return to is about to end. Before an exit of the route we need it all the same."""
    return _finite(inp.home_end_m) and not inp.exit_near and self.lane != "RIGHT_NOW"

  @staticmethod
  def _right_shape_ok(inp):
    width = inp.right_lane_width
    return (len(width) == 2 and _finite(inp.right_lane_prob, *width) and inp.right_lane_prob >= RIGHT_LANE_PROB_MIN and
            RIGHT_LANE_WIDTH_M[0] <= width[0] and width[1] <= RIGHT_LANE_WIDTH_M[1])

  @staticmethod
  def _danger_ahead(leads):
    """A car close ahead in the lane we are moving into: stop the change while the line is not crossed yet."""
    return any(_finite(d, vr) and d >= 0 and
               (d < ALONGSIDE_M or (d < MOVING_GAP_MIN_M and vr < 1.5) or (vr < 0 and d - 10.0 < -vr * MOVING_TTC_S))
               for d, vr in leads)

  def _update_right_rear(self, inp):
    track, d = self.right_rear_track, inp.right_rear_d
    if self.right_rear_max < REAR_WORKS_M or not _finite(d) or not 0.0 < d < REAR_RANGE_M:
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

  def _rear_car(self, inp, side):
    """A car behind in that lane, as far back as the sensor reports. A value that never got long is not trusted."""
    if side == "right":
      return self._right_rear_car(inp, REAR_RANGE_M)
    return self.left_rear_max >= REAR_WORKS_M and _finite(inp.left_rear_d) and 0.0 < inp.left_rear_d < REAR_RANGE_M

  def _rear_approach(self, inp, side):
    """The lane behind was empty at the start, so a car now in range is faster than us."""
    since = self.rear_since[side]
    return since is not None and inp.now - since >= REAR_CONFIRM_S

  def _right_blockers(self, inp, lead_s, keep=False, emergency=False, boosted=False):
    """(distance, slower) of the cars ahead on the right that leave no room for a return lead_s before we follow them."""
    own = inp.v_ego if boosted or self.own_kph <= 0 else min(inp.v_ego, self.own_kph / 3.6)
    slow_kph = self.reference_kph - self.speed_diff_kph + 2.0
    blockers = []
    for d, vr in inp.right_leads:
      if not _finite(d, vr):
        blockers.append((0.0, False))
      elif d >= 0:
        closing = max(own - inp.v_ego - vr, -vr - RETURN_COAST * lead_s)
        room = max(RETURN_GAP_MIN_M, inp.v_ego)
        if not emergency:
          room += max(0.0, (closing - vr) / 2) * lead_s + max(0.0, closing) ** 2 / (2 * RETURN_BRAKE)
        if d < room * (RETURN_KEEP if keep else 1.0):
          blockers.append((d, (inp.v_ego + vr) * 3.6 <= slow_kph))
    return blockers

  def _no_gain(self, inp):
    """A slow car ahead in the left lane, and no slow car on the right that we are still overtaking."""
    slow_kph = self.reference_kph - self.speed_diff_kph + 2.0
    held = (inp.lead_status and _finite(inp.lead_d, inp.lead_v) and 0.0 < inp.lead_d < max(60.0, inp.v_ego * 3.0) and
            inp.lead_v * 3.6 <= slow_kph)
    return held and not any(_finite(d, vr) and 0.0 <= d < RIGHT_SLOW_RANGE_M and vr < NO_GAIN_SPEED for d, vr in inp.right_leads)

  def _update_restore(self, inp):
    """End the boost. cruise.py ignores this once the brake or another set speed of the driver has ended it already."""
    if not self.boost_active or not self.restore_pending or self.lane != "NONE" or not self._can_command(inp):
      return None
    self.boost_active = self.restore_pending = False
    self.last_cmd_time = self.boost_ended = inp.now
    return 0

  def _right_line_ok(self, emergency):
    line = self.line["right"]
    return line.code in DASHED_LINES or emergency and line.raw in DASHED_LINES

  def _target_beyond(self, now):
    """The slower car is still too far ahead for the radar of the next lane."""
    gap = self.target.gap
    wait_s = RIGHT_RANGE_CLOSING_S if self.v_ego - self.target.speed > 1.0 else RIGHT_RANGE_WAIT_S
    return (not self.passed and gap is not None and now - self.pass_start < wait_s and
            gap > self.side_range - RIGHT_RANGE_MARGIN_M)

  def _update_right_boost(self, inp):
    """A move right has no return to wait for: keep the raised speed until the car on the left is behind us."""
    if self.right_boost is None:
      return None
    now, (start, clear) = inp.now, self.right_boost
    ahead = inp.left_bsd or any(_finite(d, vr) and d < 60.0 for d, vr in inp.left_leads)
    clear = None if ahead else clear if clear is not None else now
    self.right_boost = (start, clear)
    held = self.slow_lead is not None or not inp.active or inp.brake_pressed
    if held or self.state != IDLE or now - start > RIGHT_BOOST_S or (clear is not None and now - clear >= RIGHT_BOOST_CLEAR_S):
      self.right_boost = None
      self.restore_pending |= self.boost_active
    elif (not self.boost_active and ahead and self.boost_ok_since is not None and self._can_command(inp) and
          abs(inp.v_cruise_kph - self.original_kph) <= SET_SPEED_TOLERANCE_KPH):
      self.boost_active, self.restore_pending = True, False
      return self._send_boost(now)
    return None

  def _send_boost(self, now):
    self.last_cmd_time = now
    self.boost_seen, self.boost_tries = False, 1
    self.boost_by = int(round(self.boost_kph))
    return self.boost_by

  def _repeat_boost(self, inp):
    """cruise.py takes the command only in a frame with all sensors and no brake, and then forgets it: ask again while
    the set speed is still the driver's own one. Once it was raised, whatever lowers it again wins."""
    if not self.boost_active:
      return None
    self.boost_seen |= inp.v_cruise_kph >= self.original_kph + self.boost_by - SET_SPEED_TOLERANCE_KPH
    if (self.boost_seen or self.restore_pending or self.boost_tries >= BOOST_TRIES or self.boost_ok_since is None or
        inp.now - self.last_cmd_time < BOOST_REPEAT_S or not inp.active or inp.brake_pressed or not self._can_command(inp) or
        abs(inp.v_cruise_kph - self.original_kph) > SET_SPEED_TOLERANCE_KPH or self.lane != "NONE"):
      return None
    self.last_cmd_time = inp.now
    self.boost_tries += 1
    return self.boost_by

  def _driver_kph(self, inp):
    """The driver's own set speed, which we come back to."""
    raised = ((self.boost_active or inp.now - self.boost_ended < BOOST_END_S) and
              inp.v_cruise_kph >= self.original_kph + self.boost_by - SET_SPEED_TOLERANCE_KPH)
    return inp.v_cruise_kph - self.boost_by if raised else inp.v_cruise_kph

  @property
  def speed_note(self):
    """What the set speed does during the pass: the added speed, or what holds it down."""
    if self.limit_kph < self.shown_kph - SET_SPEED_TOLERANCE_KPH:
      return f"·제한{self.limit_kph:.0f}"
    if self.boost_kph <= 0:
      return "·+0"  # the setting
    if self.boost_active:
      return f"·+{self.boost_by}" if self.boost_seen else "·가속대기"
    return "·단속구간" if self.in_zone else ""

  def wait_note(self, inp):
    """Why a requested change has not begun to signal yet, "" as long as there is nothing unusual."""
    if self.state not in (CHANGE_LEFT, CHANGE_RIGHT, MOVE_RIGHT) or self.saw_starting or self.lamp_seen or inp.now - self.state_time < WAIT_NOTE_S:
      return ""
    return "차로변경대기" if inp.lc_state != LC_PRE else "깜빡이대기" if self.signalled else "차로·옆차확인"

  @property
  def ended_reason(self):
    return ENDED_LABELS.get(self.last_event) or DONE_LABELS.get(self.last_event, "")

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

  def _update_boost_gate(self, inp):
    """A camera zone ends the raised speed at once, a sensor only after a second: a few bad frames are normal. Either
    way it comes back once the reason is gone. A car coming towards us in our lane ends it for this pass."""
    now = inp.now
    zone = self.enforcement_mode != 2 and inp.enforcement
    oncoming = inp.lead_status and _finite(inp.lead_v, inp.lead_d) and inp.lead_v < ONCOMING_SPEED
    fault = not (inp.radar_ok and inp.bsd_ok) or (inp.lead_status and not _finite(inp.lead_v, inp.lead_d))
    if oncoming or self.boost_kph <= 0:
      self.boost_allowed = False
    if not fault:
      self.boost_fault_since = None
    elif self.boost_fault_since is None:
      self.boost_fault_since = now
    if zone or fault or oncoming:
      self.boost_ok_since = None
    elif self.boost_ok_since is None:
      self.boost_ok_since = now
    lasting = self.boost_fault_since is not None and now - self.boost_fault_since >= PAUSE_BOOST_S
    if self.boost_active and not self.restore_pending and (zone or lasting or oncoming or self.boost_kph <= 0):
      self.restore_pending = True
      self.boost_done = False

  # ── main ──
  def update(self, inp: OvertakeInput) -> OvertakeOutput:
    now = inp.now
    boost_cmd = None
    self.v_ego = inp.v_ego if _finite(inp.v_ego) else 0.0
    self.limit_kph, self.shown_kph, self.in_zone = inp.limit_kph, inp.v_cruise_kph, inp.enforcement and self.enforcement_mode != 2
    if inp.limit_kph >= self._driver_kph(inp):
      self.unlimited_at = now
    self.side_radar_seen |= inp.side_radar and inp.radar_ok
    if _finite(inp.left_rear_d):
      self.left_rear_max = max(self.left_rear_max, inp.left_rear_d)
    if _finite(inp.right_rear_d):
      self.right_rear_max = max(self.right_rear_max, inp.right_rear_d)
    if inp.radar_ok:
      self.side_range = max([self.side_range, *(d for d, _ in (*inp.left_leads, *inp.right_leads) if _finite(d))])
    self._update_right_rear(inp)
    if self.lane == "ABORT" and (now >= self.abort_until or not inp.slot_owned) and self.state in (IDLE, PASSING):
      self._set_lane("NONE", now)
    for side in SIDE_NAMES:
      if not self._rear_car(inp, side):
        self.rear_since[side] = None
      elif self.rear_since[side] is None:
        self.rear_since[side] = now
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

    shift_was = self.position.shift
    self.position.update(now, inp.left_line_m, inp.right_line_m, inp.lines_sure)
    changing = inp.lc_state in (LC_STARTING, LC_FINISHING)
    traffic = inp.radar_ok and any(_finite(d, vr) and inp.v_ego + vr >= RIGHT_LANE_USED_MPS for d, vr in inp.right_leads)
    if inp.left_lane_shown:
      self.left_shown_at = now
    for side, raw, cars in (("left", inp.left_line_raw, inp.left_leads), ("right", inp.right_line_raw, inp.right_leads)):
      self.line[side].update(now, raw, inp.v_ego, cars if inp.radar_ok else (), changing or self.position.shift != shift_was,
                             ours=side == "right" and self.state == PASSING and self.position.shift == -1, motorway=inp.highway)
    self.right_lane.update(now, inp.v_ego, self.line["right"].raw in DASHED_LINES or self.line["right"].code in DASHED_LINES,
                           self._right_shape_ok(inp), traffic, self.position.shift - shift_was, changing, lost=self.position.unclear,
                           width=inp.right_lane_width[0] if inp.right_lane_width else math.nan, edge=inp.right_edge_m)
    self.passed_car.update(now, inp.v_ego, inp.left_leads, inp.radar_ok, changing or self.position.shift != shift_was)
    ahead = ((inp.lead_d, inp.lead_v - inp.v_ego),) if self.state == CHANGE_LEFT and inp.lead_status else ()
    self.target.update(now, inp.v_ego, (*inp.right_leads, *inp.right_cars, *ahead) if inp.radar_ok else ())
    self._update_beside(inp, moved=inp.lc_state == LC_STARTING or self.position.shift != shift_was)
    for side in SIDE_NAMES:
      if self._side_blocked(inp, side):
        self.blocked_time[side] = now
    if self._right_shape_ok(inp):
      self.right_shape_bad = None
    elif self.right_shape_bad is None:
      self.right_shape_bad = now
    self._update_slow_lead(inp)
    self._recapture(inp)
    if self.state == IDLE and now < self.adopt_until and self.position.shift < 0 and inp.lc_state in (LC_OFF, LC_PRE):
      self.adopt_until = self.ended_until = 0.0
      self._left_done(inp)  # the cancelled change still ended in the passing lane: return from there
      self.adopted = True
    if self.state == IDLE and now >= self.adopt_until and (self.position.shift != 0 or not self.position.sure):
      self.right_of_home = 0  # the driver took another lane, or we cannot tell

    # Monitor the temporary speed while returning too, not just in PASSING.
    self._update_boost_gate(inp)
    driver_override = (not inp.active) or inp.brake_pressed
    if self.state != IDLE and not self.enabled:
      self._finish(inp, False, "disabled")
    elif self.state != IDLE and not self.switched_on:
      self._finish(inp, False, "switched off")
    elif self.state == IDLE:
      boost_cmd = self._update_right_boost(inp)
      self._update_idle(inp)
    elif self.state in (CHANGE_LEFT, MOVE_RIGHT):
      self._update_change(inp, "left" if self.state == CHANGE_LEFT else "right", driver_override)
    elif self.state == PASSING:
      boost_cmd = self._update_passing(inp, driver_override)
    elif self.state == CHANGE_RIGHT:
      self._update_change(inp, "right", driver_override)

    # Cruise restores directly on ABORT. Send BOOST 0 as well once the
    # shared slot is free in case cruise missed the cancellation.
    if self.lane == "ABORT" and self.boost_active:
      self.restore_pending = True
    if boost_cmd is None:
      boost_cmd = self._update_restore(inp)
    if boost_cmd is None:
      boost_cmd = self._repeat_boost(inp)
    return OvertakeOutput(lane=self.lane, boost_kph=boost_cmd, status=self.state)

  def _side_block_reason(self, inp, side):
    """First closed gate of one side, "" when the pass may go there. None: that side is no choice at all."""
    name, front = SIDE_NAMES[side], self._front_block(inp, side)
    line = self.line["left"].code
    checks = (
      (line != UNCLEAR, "왼쪽차선색확인"),
      (line > 0, "차선정보없음"),
      (line // 10 != 2, "왼쪽차선색확인" if inp.left_boundary_conflict else REASON_LEFTMOST),
      (line in DASHED_LINES, REASON_SOLID if line % 10 == 1 else f"왼쪽차선{line}"),
      (self._lane_position_ok(inp), REASON_LEFTMOST),
      (not self._yellow_doubt(inp), "왼쪽차선색확인"),
      (inp.now >= self.left_blocked_until, "왼쪽재시도대기"),
      (_finite(inp.left_lane_prob) and inp.left_lane_prob >= LEFT_LANE_PROB_MIN, "왼쪽차로인식"),
    )
    if side == "right":
      lane_reason = self._right_lane_reason(inp) if self.right_first else None
      if lane_reason != "":
        return lane_reason
      checks = ()
    checks += (
      (inp.lines_sure or inp.left_line_m is None, "차선인식"),
      (inp.radar_ok, "레이더"),
      (self.side_radar_seen, "옆레이더없음"),  # without side tracks nothing would show a car in the next lane
      (inp.bsd_ok, "BSD정보없음"),
      (not (inp.left_bsd if side == "left" else inp.right_bsd), name + "BSD"),
      (not self.beside[side].hidden, name + "옆차확인"),
      (not self._rear_car(inp, side), name + "뒤차"),
      (not front, front),
      (not inp.occupied(side), name + "옆차확인"),
      (side == "right" or not self._passed_close(), f"지나온차{round(self.passed_car.gap or 0)}m"),
      (inp.now - self.blocked_time[side] >= SIDE_CLEAR_S, name + "차로확인"),
    )
    return next((reason for ok, reason in checks if not ok), "")

  def _choose_side(self, inp):
    """The side with the faster lane, right first when they are alike. Returns (side, why neither is possible now)."""
    left, right = self._side_block_reason(inp, "left"), self._side_block_reason(inp, "right")
    self.right_reason = right or ""
    announced = self.side if self.ready.time > 0.0 or self.ready.good else None  # the driver already looks to that side
    if right == "":
      self.right_open_at = inp.now
      self.right_wait_since = None
      if left != "" or announced == "right":
        return "right", ""
      faster_left = min(self._lane_kph(inp, "left"), inp.target_kph) - min(self._lane_kph(inp, "right"), inp.target_kph) > BETTER_KPH
      return ("left" if announced == "left" or faster_left else "right"), ""
    # A recently clear right side may briefly show a passing car. The recency window
    # starts the wait only. Keep its original deadline while the side clears.
    recent = inp.now - self.right_open_at < RIGHT_RECENT_S
    checking = right == SIDE_NAMES["right"] + "차로확인"
    trace = right in ("오른쪽BSD", "오른쪽뒤차", "오른쪽옆차확인")
    if left == "" and right and announced != "left" and (recent or checking or (trace and self.right_wait_since is not None)):
      if self.right_wait_since is None:
        self.right_wait_since = inp.now
      if inp.now - self.right_wait_since < RIGHT_WAIT_S:
        return "right", right
    else:
      self.right_wait_since = None
    if left and right and left != right:
      return "left", f"{left}·{right}"
    return "left", left

  def _idle_block_reason(self, inp, side_reason):
    """First closed start gate as a short on-screen label, or "" when a pass may start."""
    now = inp.now
    lead_time = now - self.lead_since if self.lead_since is not None else 0.0
    cooldown = self.early_from if self.slow_lead is not None and inp.lead_radar else self.cooldown_until
    lead_left = round(self._wait_s(inp) - READY_CONFIRM_S - lead_time, 3)
    checks = (
      (self.enabled, "꺼짐"),
      (_finite(inp.v_ego, inp.v_cruise_kph) and self.slow_lead is not None, REASON_NO_SLOW_LEAD),
      (self.switched_on, "LFA길게눌러켜기"),
      (inp.active, "제어꺼짐"),
      (_finite(inp.v_ego, inp.v_cruise_kph) and inp.v_ego * 3.6 >= (MIN_SPEED_KPH - SPEED_EDGE_KPH) * inp.speed_ratio and
       inp.v_cruise_kph >= MIN_SPEED_KPH, "60km/h미만"),
      (not self._too_slow(inp), "속도차큼"),
      (inp.highway, "고속도로아님"),
      (not inp.exit_near, REASON_EXIT_NEAR),
      (not side_reason, side_reason),
      (self.enforcement_mode != 0 or not inp.enforcement, "단속구간"),
      (now >= self.oncoming_until, "마주오는차"),
      (now >= cooldown, "깜빡이안켜짐" if self.last_event == "indicator not lit" else "재시도대기"),
      (not (inp.brake_pressed or inp.gas_pressed or inp.steering_pressed or inp.blinker_on), "운전자조작"),
      (inp.lc_state == LC_OFF, "차로변경중"),
      (not self.boost_active, "속도복귀중"),
      (inp.slot_quiet, "다른명령"),
      (lead_left <= 0, f"앞차확인{math.ceil(lead_left)}초"),
    )
    return next((reason for ok, reason in checks if not ok), "")

  def _update_idle(self, inp):
    now = inp.now
    if not (inp.active and _finite(inp.v_ego, inp.v_cruise_kph) and self.slow_lead is not None):
      self.lead_since = None
    elif self.lead_since is None:
      self.lead_since = now
    side, side_reason = self._choose_side(inp)
    self.block_reason = self._idle_block_reason(inp, side_reason)
    if side != self.side:
      self.ready.reset()  # another side: announce it for the whole time as well
    self.side = side
    self.ready.update(now, not self.block_reason, firm=self.block_reason.split("·")[0] not in LINE_REASONS)
    if self.block_reason:
      return
    if self.ready.time < READY_CONFIRM_S - 1e-6 or now - self.last_cmd_time < CMD_SPACING_S:
      return
    if not dashed(self.line[side].raw):
      return  # a solid frame on a dashed line: not on this one
    self.original_kph = inp.v_cruise_kph
    self.restore_pending = False
    self.boost_allowed = self.boost_kph > 0  # whether it may be raised right now is decided in the left lane
    self._enter(CHANGE_LEFT if side == "left" else MOVE_RIGHT, now)
    self.position.start(0)
    _, lead_d, lead_v = self.slow_lead
    self.target.start(now, lead_d, lead_v)
    self._set_lane(side.upper(), now)
    print(f"AutoOvertake: start {side} (set {inp.v_cruise_kph:.0f}, lead {lead_v * 3.6:.0f} km/h at {lead_d:.0f} m)")

  def _left_done(self, inp):
    """In the lane to the left now: the passing lane, or the driver's own lane that we had left to the right."""
    if self.right_of_home and self.position.shift == -1 and inp.left_line_raw // 10 in (1, 3):  # not the leftmost lane
      self.position.start(0)
      self.right_of_home -= 1
      self._finish(inp, True, "back left")
    else:
      self.right_of_home = 0
      self._enter_passing(inp.now)

  def _right_done(self, inp):
    self.right_of_home = self.right_of_home + 1 if self.position.shift == 1 else 0  # 0: not sure which lane this is
    self.position.start(0)
    self._finish(inp, True, "moved right")
    self.right_boost = (inp.now, None) if self.boost_kph > 0 else None

  def _update_change(self, inp, direction, driver_override):
    now = inp.now
    elapsed = now - self.state_time
    returning = self.state == CHANGE_RIGHT
    # The first movement report can coincide with a new obstacle. Never
    # wait for a second report, even on the expedited return.
    if inp.lc_state == LC_STARTING and inp.lc_dir == direction and not self.saw_starting:
      self.start_time = now
      self.saw_starting = True
    if self.saw_starting:
      # Already moving: DesireHelper finishes or cancels the change itself, only its result matters here.
      paused = self._paused(inp, driver_override)
      if self.state == IDLE:
        return
      # Across the line every sensor already shows the lane after next, or the one we came from: too late to cancel.
      crossed = self.position.shift <= -1 if direction == "left" else self.position.shift >= (0 if returning else 1)
      if not crossed:
        bsd = inp.left_bsd if direction == "left" else inp.right_bsd
        if (bsd or not inp.bsd_ok or not inp.radar_ok or inp.occupied(direction) or
            self._danger_ahead(inp.right_near if direction == "right" else inp.left_near) or inp.brake_pressed or
            (returning and (self._home_ends(inp) or self._right_rear_car(inp, RIGHT_REAR_ABORT_M) or self._right_rear_closing())) or
            (not returning and direction == "right" and _finite(inp.right_end_m))):
          self.aborting = True
          self.driver_abort |= inp.brake_pressed
        if direction == "left" and self._oncoming(inp):
          self.aborting = self.oncoming_abort = True
        if not returning and self._rear_approach(inp, direction):
          self.aborting = self.rear_abort = True
      if self.aborting:
        self.boost_allowed = False  # a late completion can still take us into PASSING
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
    elif direction == "left" and self._oncoming(inp):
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

    if inp.lc_dir == direction and inp.lc_state == LC_FINISHING:
      if returning:
        self._set_lane("NONE", now)
        if self.finishing_since is None:
          self.finishing_since = now
        if self.position.shift >= 0 or not self.position.stayed("right"):
          self._finish(inp, True, "returned")
      elif direction == "right":
        if self.position.shift > 0 or not self.position.stayed("right"):
          self._right_done(inp)
        else:
          self._finish(inp, False, "lane change cancelled")  # the change ran, but the car never left its lane
      else:
        self._set_lane("NONE", now)
        self._left_done(inp)
      return

    if self.saw_starting:
      if inp.lc_state in (LC_OFF, LC_PRE) and returning:
        if self.position.shift < 0 and self.finishing_since is None and inp.steering_pressed and not self.aborting and not inp.right_bsd:
          self._finish(inp, False, "lane change cancelled")  # the driver steered against it
        else:
          self._hold_return(inp)  # still in the passing lane, or at the line: _check_lane decides, never forget it
          self.return_retry_at = now + RETURN_RETRY_S
      elif inp.lc_state in (LC_OFF, LC_PRE):
        if direction == "left" and self.position.shift < 0:
          self._left_done(inp)  # cancelled too late, we are across
          return
        if direction == "right" and self.position.shift > 0:
          self._right_done(inp)
          return
        if direction == "left":
          self.adopt_until = now + LANE_ADOPT_S
        reason = "lane change cancelled"
        if self.oncoming_abort:
          reason = "oncoming"
        elif self.driver_abort:
          pass  # he braked: no hurry to try the other side
        elif self.rear_abort:
          reason = "car coming from behind" if direction == "left" else "car coming from behind on the right"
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
    if returning:
      certain = (not inp.radar_ok or not inp.bsd_ok or inp.right_bsd or self.beside["right"].hidden or self._home_ends(inp) or
                 self._right_rear_closing() or self._right_rear_car(inp, RIGHT_REAR_ABORT_M) or
                 _finite(inp.right_rear_d) and 0.0 < inp.right_rear_d < ALONGSIDE_M)
      if not (certain or inp.occupied("right") or
              not self._right_line_ok(self.lane == "RIGHT_NOW") or self._right_rear_car(inp, RIGHT_REAR_HOLD_M) or
              self._right_blockers(inp, max(1.0, RETURN_SIGNAL_S - elapsed), True, self.lane == "RIGHT_NOW")):
        self.return_bad_since = None
      elif self.return_bad_since is None:
        self.return_bad_since = now
      if certain or self.return_bad_since is not None and now - self.return_bad_since >= RETURN_DOUBT_S - 1e-6:
        self._hold_return(inp)
        return
    # Nothing left to pass: stay in the lane as well.
    marking = self.line[direction]
    # The camera calls the same dashes yellow for up to 3 s: only a yellow that is no slip ends the attempt.
    line = marking.code
    yellow = marking.sustained_yellow(now) and line not in DASHED_LINES or direction == "left" and self._yellow_doubt(inp)
    if not returning and (yellow or line in (UNCLEAR, SOLID) or self._side_blocked(inp, direction, keep=True) or self.slow_lead is None or self._too_slow(inp) or
                          (direction == "right" and (self._map_excludes_right(inp) or self._right_shape_lost(inp) or _finite(inp.right_end_m)))):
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
    elif not returning and line not in DASHED_LINES:
      self._finish(inp, False, f"{direction} line not white dashed")
    elif direction == "left" and not self._lane_position_ok(inp):
      self._finish(inp, False, "leftmost lane")
    elif not returning and (inp.exit_near or not inp.highway or (self.enforcement_mode == 0 and inp.enforcement)):
      self._finish(inp, False, "conditions changed")

  def _hold_return(self, inp):
    """Withdraw the return request without giving it up."""
    self.announced_until = inp.now + RETURN_KEEP_S
    self._set_lane(self._withdraw(inp), inp.now)
    self._enter(PASSING, self.pass_time)  # keep the time in the left lane
    self.clear.reset()
    self.return_ready.reset()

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
    elif inp.lc_state == LC_STARTING and inp.lc_dir == direction and self.state == (PASSING if state == CHANGE_RIGHT else IDLE):
      self.withdrawn = None
      if state == CHANGE_RIGHT:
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
      for steady in (self.clear, self.return_ready, self.right_empty):
        steady.reset()
      self.return_reason = "브레이크" if inp.brake_pressed else "제어일시해제"
      return None

    if inp.highway:
      self.highway_time = now
    elif now - self.highway_time > HIGHWAY_LOST_S:
      self._finish(inp, False, "conditions changed")
      return None

    boost_cmd = None
    if now - self.state_time > PASS_BOOST_MAX_S:
      self.boost_allowed = False
      if self.boost_active:
        self.restore_pending = True
    again = self.boost_ended > self.pass_start
    if (self.boost_allowed and not self.boost_done and not self.boost_active and self.boost_ok_since is not None and
        now - self.boost_ok_since >= (BOOST_AGAIN_S if again else 0.0) and
        (not again or now - self.boost_ended > BOOST_END_S) and self._can_command(inp)):
      self.boost_done = True
      # A set speed the driver changed during the lane change wins over the boost.
      if abs(inp.v_cruise_kph - self.original_kph) <= SET_SPEED_TOLERANCE_KPH:
        self.boost_active = True
        boost_cmd = self._send_boost(now)
    # Where a limit lasts, the cars on the right drive as fast as we may: waiting to leave them behind would never end.
    own_kph = self._driver_kph(inp)
    limit_kph = inp.limit_kph if now - self.unlimited_at >= LIMIT_LASTS_S else own_kph
    self.own_kph, self.reference_kph = own_kph * inp.speed_ratio, min(own_kph, limit_kph) * inp.speed_ratio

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

    # The slower car left for an exit or another lane, or drives no slower any more: nothing to pass for long enough.
    # Other traffic there does not count, or a busy right lane would keep us left for good.
    slow_d = self.target.ahead(now, self.reference_kph - self.speed_diff_kph + 2.0)
    if slow_d is None:
      self.target_back_since = None
    elif self.target_back_since is None:
      self.target_back_since = now
    if slow_d is not None and (not self.passed or now - self.target_back_since >= SHORT_S):
      self.passed = self.right_bsd_seen = False  # the sensors beside us showed another car
    self.right_seen |= inp.right_bsd or bool(inp.right_leads)
    behind = self.target.gap is None or self.target.gap < -ALONGSIDE_M
    self.falling_back.update(now, inp.v_ego, inp.right_bsd, self.right_rear_max >= REAR_WORKS_M, self.right_rear_track,
                             self.target.speed if behind else 0.0)
    quick = self.passed and self.falling_back.sure
    occupied = inp.occupied("right")
    hidden = self.beside["right"].hidden
    beyond = self._target_beyond(now)
    empty = not (slow_d is not None or beyond or inp.right_bsd or hidden or occupied) and inp.radar_ok and self.side_radar_seen
    self.right_empty.update(now, empty, firm=inp.right_bsd or hidden or beyond or not self.side_radar_seen)
    far = (self.target.gap or 0.0) > RIGHT_GONE_FAR_M
    gone_left = round((RIGHT_GONE_FAR_S if far else RIGHT_GONE_S if self.right_seen else RIGHT_NEVER_SEEN_S) - self.right_empty.time, 3)
    if empty and gone_left <= 0 and not self.passed:
      self.passed, self.target.gap = True, None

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
    give_up = inp.exit_near or emergency or no_gain
    ready = self.passed or give_up
    # The next slower car is passed as well only when there is no room to return behind it.
    lead_s = RETURN_LEAD_S - self.return_ready.time
    blocker, slower = min(self._right_blockers(inp, lead_s, inp.exit_near or now < self.announced_until, emergency), default=(None, False))
    front_clear = blocker is None
    # The return delay counts only a clear right side, so it is not repeated once a solid line turns dashed.
    certain = inp.right_bsd or hidden or self._right_rear_closing()
    clear_time = self.clear.update(now, inp.radar_ok and inp.bsd_ok and not (inp.right_bsd or hidden or occupied) and front_clear, firm=certain)
    left = 0.0 if emergency or quick or self.return_ready.time > 0.0 else round(self.return_delay_s - READY_CONFIRM_S - clear_time, 3)
    retry = self.return_retry_at - now
    reason = next((reason for ok, reason in (
      (inp.radar_ok, "레이더정보없음"),
      ((self.lane_confirmed and self.away_since is None) or emergency, "차로확인중"),
      (ready or slow_d is None, f"느린차{slow_d or 0:.0f}m"),
      (ready or not beyond, f"느린차{self.target.gap or 0:.0f}m"),
      (inp.bsd_ok, "BSD정보없음"),
      (not inp.right_bsd, "오른쪽BSD"),
      (not hidden, "오른쪽옆차확인"),
      (not (self._right_rear_car(inp, RIGHT_REAR_START_M if self.return_ready.time <= 0.0 and not quick else RIGHT_REAR_HOLD_M) or self._right_rear_closing()), "오른쪽뒤차"),
      (emergency or not self._home_ends(inp), f"오른쪽차로끝{inp.home_end_m:.0f}m"),
      (front_clear, f"느린차{blocker or 0:.0f}m" if slower and not give_up else "오른쪽차량"),
      (not occupied, "오른쪽옆차확인"),
      (inp.lines_sure or inp.left_line_m is None or emergency, "차선인식"),
      (emergency or self.line["right"].code != UNCLEAR, "오른쪽차선색확인"),
      (self._right_line_ok(emergency), f"오른쪽차선{inp.right_line_raw}"),  # never cross solid, yellow or unknown
      (ready or self.side_radar_seen, "옆레이더없음"),
      (ready, f"옆차확인{math.ceil(gone_left)}초"),
      (emergency or inp.lc_state != LC_PRE, "깜빡이끄는중"),
      (left <= 0, f"옆차확인{math.ceil(left)}초"),
      (retry <= 0 or emergency, f"재시도{math.ceil(retry)}초"),
    ) if not ok), "")
    ready_time = self.return_ready.update(now, reason == "", firm=certain)
    if reason == "" or certain or not (self.clear.interrupted or self.return_ready.interrupted or self.right_empty.interrupted):
      self.return_reason = reason  # the text does not follow a value that is wrong for a moment
    if reason == "":
      self.announced_until = now + RETURN_KEEP_S
      if self.boost_active and self._right_blockers(inp, lead_s, boosted=True):
        self.restore_pending = True  # there is only room without the raised set speed
      confirm = 0.0 if emergency else RETURN_QUICK_CONFIRM_S if quick else READY_CONFIRM_S
      if ready_time >= confirm - 1e-6 and boost_cmd is None and self._can_command(inp):
        self.pass_time = self.state_time
        self._enter(CHANGE_RIGHT, now)
        self.position.start(-1)  # _check_lane has just confirmed it
        self.return_ready.reset()
        self._set_lane("RIGHT_NOW" if emergency else "RIGHT", now)
        print("AutoOvertake: return right")
        return None

    return boost_cmd  # never forgotten while waiting: we are still in the passing lane
