"""CarrotServ side of the lfa2 lane guidance (LaneGuideMode). AutoOvertakeServMixin calls it, carrot_serv.py knows nothing of it.

0: off, 1: show our lane and the recommended ones, 2: also correct the automatic turn control (no change to the right out
of a lane that leads there already, an earlier start when it is two or more lanes away), 3: also change to the
recommended lane, one lane at a time.
"""
import math
from dataclasses import replace

import numpy as np

from openpilot.selfdrive.carrot.auto_overtake import LC_FINISHING, LC_STARTING
from openpilot.selfdrive.carrot.auto_overtake_lane import LanePosition
from openpilot.selfdrive.carrot.auto_overtake_line import SOLID
from openpilot.selfdrive.carrot.lane_guide import (
  EDGE_STD_MAX, SAME_POINT_M, EgoLane, Guide, RoadView, decide, guide_text, keeps_right_change_away, lane_points,
)
from openpilot.selfdrive.carrot.lane_guide_move import (
  END_M, END_TIME_S, IDLE, KEEP_KPH, LEVEL_ATC, LEVEL_DISPLAY, LEVEL_MOVE, READY_S, SETTLE, START_KPH, LaneMove,
)

NAVI_TIMEOUT_S = 2.0      # carrotNavi comes twice a second or more
RECEIPT_MAX_S = 60.0      # the app may send a group only once; the distance is driven down from then on
LOOK_M = 20.0             # where lines and edges are measured
SHOW_HIGHWAY_M = 2000.0
SHOW_CITY_M = 500.0
HOLD_AFTER_S = 0.5        # the turn control is held back once that is right for so long
HOLD_KEEP_S = 1.0         # and released this much later, so that a lane estimate that wavers does not start a change
LEFT_TIME_S = END_TIME_S + READY_S + 1.0  # not even announced this close, our change to the left is unlikely to begin
TURN_CUE_S = 0.15         # a held turn control says "atc" for so long before "turn"
TEXT_STEADY_S = 0.4
PASSED_M = 40.0
STRAIGHT_BIT = 0x08


class LaneGuideServMixin:
  def _init_lane_guide(self):
    self.lane_guide_level = getattr(self, "lane_guide_level", 0)
    self.lane_guide = Guide()
    self.lane_guide_ego = EgoLane()
    self.lane_guide_move = LaneMove()
    self.lane_guide_position = LanePosition()
    self.lane_guide_points = ()       # (point, driven at its distance 0)
    self.lane_guide_key = None
    self.lane_guide_driven = 0.0
    self.lane_guide_time = -math.inf
    self.lane_guide_hold_since = None
    self.lane_guide_hold_until = -math.inf
    self.lane_guide_held = False      # the last frame said " prepare" because of us
    self.lane_guide_cue_until = -math.inf
    self.lane_guide_left = False      # fast enough for our own change to the left
    self.lane_guide_step = 0
    self.lane_guide_before = None     # the nearest point in the last frame
    self.lane_guide_wanted = None
    self.lane_guide_highway = False
    self.lane_guide_text = self.lane_guide_text_new = ""
    self.lane_guide_text_time = -math.inf

  def read_lane_guide_params(self):
    self.lane_guide_level = min(LEVEL_MOVE, max(0, self._get_int_param("LaneGuideMode", LEVEL_DISPLAY)))

  # ── inputs ──
  def _lane_guide_receive(self, sm, now, v_ego):
    """Distances are driven down between two messages, also when the app repeats an old one."""
    try:
      fresh = sm.alive['carrotNavi'] and sm.valid['carrotNavi'] and 0 <= now - sm.recv_time['carrotNavi'] <= NAVI_TIMEOUT_S
      if not fresh:
        self.lane_guide_points, self.lane_guide_key = (), None
        return
      navi = sm['carrotNavi']
      key = (str(navi.sessionId), int(navi.laneCurrent.meta.sequence), int(navi.laneCurrent.meta.receivedMonoTimeNanos),
             len(navi.laneAhead), bool(navi.connected), bool(navi.navigationStatus.offRoute),
             *((int(lane.meta.sequence), int(lane.meta.receivedMonoTimeNanos)) for lane in navi.laneAhead))
      if key == self.lane_guide_key:
        return
      self.lane_guide_key = key
      stamp = max(int(lane.meta.receivedMonoTimeNanos) for lane in (navi.laneCurrent, *navi.laneAhead)) / 1e9
      age = now - stamp if 0 < stamp <= now else 0.0
      if age > RECEIPT_MAX_S:
        self.lane_guide_points = ()
        return
      known = dict(self.lane_guide_points)
      self.lane_guide_points = tuple(
        (p, known.get(p, self.lane_guide_driven - max(0.0, v_ego) * age + p.distance)) for p in lane_points(navi))
    except (AttributeError, KeyError, TypeError, ValueError):
      self.lane_guide_points, self.lane_guide_key = (), None

  def _lane_guide_ahead(self):
    points = tuple(replace(p, distance=end - self.lane_guide_driven) for p, end in self.lane_guide_points if end > self.lane_guide_driven)
    before, self.lane_guide_before = self.lane_guide_before, points[0] if points else None
    if before is not None and before.distance < PASSED_M and (not points or points[0].distance > before.distance + PASSED_M):
      self._lane_guide_passed(before)
    return points

  def _lane_guide_passed(self, point):
    """Behind the junction the road may have other lanes. Going straight on a motorway, the left side stays."""
    ego = self.lane_guide_ego
    lane = self.lane_guide.lane
    straight = lane is not None and all(point.arrows[i] & STRAIGHT_BIT for i in range(lane[0], min(lane[1] + 1, point.count)))
    if not (self.lane_guide_highway and straight):
      ego.left.forget()
    ego.right.forget()

  def _lane_guide_lines(self, inp, now):
    line = self.auto_overtake.line
    return line["left"].steady(now, inp.left_line_raw), line["right"].steady(now, inp.right_line_raw)

  def _lane_guide_view(self, sm, inp, now, highway):
    model = sm['modelV2']
    lines, edges, stds = model.laneLines, model.roadEdges, list(model.roadEdgeStds)
    position = self.lane_guide_position
    before = position.shift
    position.update(now, inp.left_line_m, inp.right_line_m, inp.lines_sure)
    self.lane_guide_step = position.shift - before
    changing = inp.lc_state in (LC_STARTING, LC_FINISHING) or inp.steering_pressed or inp.blinker_on
    edge_m, width = [None, None], 3.5
    if len(lines) >= 3 and len(lines[1].x) >= 2 and len(lines[1].y) == len(lines[2].y) == len(lines[1].x):
      near = np.asarray(lines[1].x) <= LOOK_M
      left, right = np.asarray(lines[1].y)[near], np.asarray(lines[2].y)[near]
      width = float(np.mean(right - left))
      if len(edges) == 2 and len(stds) >= 2 and len(edges[0].y) == len(edges[1].y) == len(near):
        found = float(np.mean(left - np.asarray(edges[0].y)[near])), float(np.mean(np.asarray(edges[1].y)[near] - right))
        edge_m = [m if std <= EDGE_STD_MAX and math.isfinite(m) else None for m, std in zip(found, stds[:2], strict=True)]
    raw = self._lane_guide_lines(inp, now)
    yellow = raw[0] // 10 == 2 or (raw[0] == SOLID and inp.left_line_raw // 10 == 2)
    # A newly reported median without crossing a line can also be a lane ending. Wait for fresh evidence.
    previous_left = self.lane_guide_ego.left.low > 0 and not self.lane_guide_step
    return RoadView(
      now=now, v_ego=inp.v_ego, highway=highway, valid=inp.lines_sure, line_raw=raw,
      left_conflict=highway and yellow and (inp.left_boundary_conflict or previous_left),
      outer_prob=(inp.left_lane_prob, inp.right_lane_prob), edge_m=tuple(edge_m), width=width if math.isfinite(width) else 3.5,
      step=self.lane_guide_step, lost=position.unclear and changing)

  # ── every frame ──
  def update_lane_guide(self, sm, inp, now, highway):
    """Where we are and what the navigation wants, before AutoOvertake decides. True: a change is due, no overtaking now."""
    if not hasattr(self, "lane_guide_move"):
      self._init_lane_guide()
    elapsed, self.lane_guide_time = now - self.lane_guide_time, now
    self.lane_guide_driven += max(0.0, inp.v_ego) * elapsed if 0.0 < elapsed <= 1.0 and math.isfinite(inp.v_ego) else 0.0
    self.lane_guide_highway = highway
    if self.lane_guide_level < LEVEL_DISPLAY and not self.lane_guide_move.busy:
      self.lane_guide, self.lane_guide_wanted = Guide(), None
      return False
    try:
      self._lane_guide_receive(sm, now, inp.v_ego)
      view = self._lane_guide_view(sm, inp, now, highway)
      self.lane_guide_ego.update(view)
      turn, distance = getattr(self, "xTurnInfo", -1), float(getattr(self, "xDistToTurn", 0))
      self.lane_guide = decide(self._lane_guide_ahead(), self.lane_guide_ego, highway, turn, distance)
      # Keep an established lane while its observation ages, but never order a move on conflicting evidence.
      if view.left_conflict and (self.lane_guide.need or not self.lane_guide_ego.left.low or not inp.left_boundary_conflict):
        self.lane_guide = Guide(self.lane_guide.point)
    except (AttributeError, IndexError, KeyError, TypeError, ValueError):
      self.lane_guide, turn = Guide(), -1
      self.lane_guide_ego.forget()
    atc_start = float(np.interp(getattr(self, "nRoadLimitSpeed", 0), [30, 50, 100], [160, 200, 350]))
    atc_right = turn in (2, 4) and self._lane_guide_before_turn()
    wanted = LaneMove.wanted(self.lane_guide, self.lane_guide_level, inp.v_ego, highway, atc_right, atc_start)
    self.lane_guide_wanted = wanted if inp.active else None  # the driver steers: only the display
    return self.lane_guide_wanted is not None or self.lane_guide_move.busy

  def lane_guide_request(self, inp, overtake):
    """The lane request to hold. Only one of both may use the command slot."""
    free = overtake.state == "idle" and overtake.lane == "NONE" and not overtake.boost_active
    move = self.lane_guide_move
    if not free and not move.busy:
      move.update(inp, overtake, self.lane_guide_ego, self.lane_guide_step, None, allowed=False)
      return overtake.lane
    return move.update(inp, overtake, self.lane_guide_ego, self.lane_guide_step, self.lane_guide_wanted, allowed=free)

  def _lane_guide_before_turn(self):
    """The lanes belong to the turn ahead or to a junction before it, not to one behind it."""
    return self.lane_guide.distance <= float(getattr(self, "xDistToTurn", 0)) + SAME_POINT_M

  def lane_guide_atc(self, now, inp):
    """Hold the automatic turn control back where it would only leave the right lane, or where we change lanes ourselves.

    " prepare" is what it says before its start distance: speed, guidance and the turn at the junction stay as they are.
    """
    move = self.lane_guide_move
    hold = move.busy or move.state == SETTLE  # the lines beside the new lane are not known yet
    held, self.lane_guide_held = self.lane_guide_held, False
    if self.atcType in ("turn left", "turn right"):
      # The voice and the indicator for the turn start when "atc" becomes "turn", not from " prepare".
      if held:
        self.lane_guide_cue_until = now + TURN_CUE_S
      if now < self.lane_guide_cue_until:
        self.atcType = self.atcType.replace("turn", "atc")
      return
    if self.atcType in ("fork left", "atc left"):
      # It waits for the driver with the indicator on, which would keep our own change from starting. It takes over where ours
      # is too slow or has not begun in time.
      self.lane_guide_left = inp.v_ego * 3.6 >= (KEEP_KPH if self.lane_guide_left else START_KPH)
      in_time = move.state != IDLE or self.lane_guide.distance >= LEFT_TIME_S * inp.v_ego + END_M
      hold |= self.lane_guide_wanted == "left" and self.lane_guide_left and in_time
    elif self.atcType in ("fork right", "atc right"):
      needless = self._lane_guide_before_turn() and keeps_right_change_away(self.lane_guide, self.lane_guide_ego, self.lane_guide_highway)
      if self.lane_guide_level < LEVEL_ATC or not needless:
        self.lane_guide_hold_since = None
      elif self.lane_guide_hold_since is None:
        self.lane_guide_hold_since = now
      elif now - self.lane_guide_hold_since >= HOLD_AFTER_S:
        self.lane_guide_hold_until = now + HOLD_KEEP_S
      hold |= now < self.lane_guide_hold_until
    else:
      return
    # Its running change is never touched. It ends as usual, only the next one does not follow at once.
    if hold and (move.busy or inp.lc_state != LC_STARTING):
      self.atcType += " prepare"
      self.lane_guide_held = True

  def _lane_guide_steady(self, now, text):
    """Right on the line our lane can change back and forth for a moment."""
    if text != self.lane_guide_text_new:
      self.lane_guide_text_new, self.lane_guide_text_time = text, now
    if now - self.lane_guide_text_time >= TEXT_STEADY_S:
      self.lane_guide_text = text
    return self.lane_guide_text

  def show_lane_guide(self, now, said):
    """One word at the end of the road name, blanks as underscores. The screens show it like the overtaking status.

    `said`: the road name without the word of AutoOvertake. Only a change that is due takes the place of its "추월대기".
    """
    if self.lane_guide_level < LEVEL_DISPLAY:
      return
    text = self.lane_guide_move.text(now)
    other = self.debugText[len(said):]
    if other and not (other.startswith(" 추월대기:") and (text or self.lane_guide.need)):
      return
    if not text and self.lane_guide.distance <= (SHOW_HIGHWAY_M if self.lane_guide_highway else SHOW_CITY_M):
      text = self._lane_guide_steady(now, guide_text(self.lane_guide))
    if text:
      self.debugText = said + " 차로:" + text.replace(" ", "_")
