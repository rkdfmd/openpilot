"""CarrotServ side of the lfa2 AutoOvertake feature.

Kept out of carrot_serv.py so upstream carrot-wip merges touch as few of its lines as possible; carrot_serv.py only
inherits this mixin and calls read_auto_overtake_params() and update_auto_overtake().

AutoOvertake shares carrotMan's single command slot (carrotCmdIndex/carrotCmd/carrotArg): it holds
"OVERTAKE LEFT/RIGHT/NONE" level-triggered for DesireHelper and writes one-shot "BOOST <km/h>" for cruise.
The lane guidance (lane_guide_serv.py) asks for its changes through the same held request while AutoOvertake is idle.
"""
import math

from openpilot.selfdrive.carrot.auto_overtake import (
  DONE_LABELS, LINE_REASONS, REASON_EXIT_NEAR, REASON_LEFTMOST, REASON_NO_SLOW_LEAD, SIDE_NAMES, AutoOvertake, OvertakeInput,
)
from openpilot.selfdrive.carrot.auto_overtake_button import OVERTAKE_ACTIVE_PARAM
from openpilot.selfdrive.carrot.auto_overtake_tracks import ONCOMING_SPEED, side_cars
from openpilot.selfdrive.carrot.auto_overtake_road import RightLaneAhead
from openpilot.selfdrive.carrot.lane_guide import EDGE_STD_MAX
from openpilot.selfdrive.carrot.lane_guide_serv import LOOK_M, LaneGuideServMixin
from openpilot.selfdrive.carrot.signal_road_policy import navi_motorway
from openpilot.selfdrive.controls.lib.desire_lib.roadside import cars_beside
from openpilot.selfdrive.controls.lib.desire_lib.side_guard import marking_current, sensor_fault, side_warning

OVERTAKE_EXIT_GUARD_M = 2000.0
# radarState side leads are everything beyond 1.8 m from our path: an exit ramp, two lanes over, even a guardrail.
# Only the next lane decides the return. DesireHelper still checks every side track before the car moves.
NEXT_LANE_MAX_M = 5.5
CENTER_OFFSET_M = 1.0
RIGHT_LANE_LOOK_M = 50.0  # the outer line is too uncertain farther ahead
SWITCH_SHOW_S = 4.0
GATE_KEEP_S = 0.7        # a closed gate is shown until it has been open this long
# The app announces a camera kilometres ahead. Until it is this close it is no reason to pass without the added speed:
# the slowdown for the camera itself has its own distance and always wins.
CAMERA_NEAR_M = 500.0
IN_SECTION = (3, 4, 100, 101)  # xSpdType: section control, or right at the camera
RATIO_MIN_MPS = 8.0       # cars report 1.0 when they (almost) stand
RATIO_FILTER = 0.01       # 5 s at 20 Hz
OVERTAKE_DISABLED = (False, 4, 5, 10, 3, 0, False)


class AutoOvertakeServMixin(LaneGuideServMixin):
  def read_auto_overtake_params(self):
    # Stock-navi guidance uses its own AutoOvertake values when ATC Settings Source is on.
    # Which guidance leads changes on the road. An added speed of 0 in one of the two sets means "like the other one",
    # or a driver who chose it in one menu would pass without it half of the time.
    shared = self._get_int_param("AutoOvertakeBoost", 0) or self._get_int_param("VehicleNaviAtcOvertakeBoost", 0)
    self.auto_overtake_settings = self._read_overtake_settings("AutoOvertake", shared)
    self.auto_overtake_settings_vnavi = self._read_overtake_settings("VehicleNaviAtcOvertake", shared)
    self.overtake_switched_on = self._get_bool_param(OVERTAKE_ACTIVE_PARAM, False)  # long LFA press, off at every start
    self.read_lane_guide_params()

  def _read_overtake_settings(self, prefix, shared_boost=0):
    return (
      self._get_bool_param(prefix, False),
      self._get_int_param(prefix + "SpeedDiff", 4),
      self._get_int_param(prefix + "Time", 5),
      self._get_int_param(prefix + "Boost", 0) or shared_boost,
      self._get_int_param(prefix + "ReturnDelay", 3),
      self._get_int_param(prefix + "Enforcement", 0),
      self._get_bool_param(prefix + "RightFirst", True),
    )

  def _init_auto_overtake(self):
    # Track which slot index AutoOvertake wrote, so writes by the app or ATC display are noticed.
    self.auto_overtake = AutoOvertake()
    self.overtake_cmd_index = -1
    self.overtake_seen_index = getattr(self, "carrotCmdIndex", 0)
    self.overtake_foreign_time = -1e9
    self.overtake_status = "idle"
    self.overtake_vnavi = False
    self.overtake_switched_on = getattr(self, "overtake_switched_on", False)
    self.auto_overtake.switched_on = self.overtake_switched_on
    self.overtake_switch_time = -1e9
    self.auto_overtake_settings = getattr(self, "auto_overtake_settings", OVERTAKE_DISABLED)
    self.auto_overtake_settings_vnavi = getattr(self, "auto_overtake_settings_vnavi", OVERTAKE_DISABLED)

  def _receive_app_command(self, message):
    """Keep the internal lane and speed requests under the local planners' control."""
    cmd = message.get("carrotCmd")
    if not isinstance(cmd, str) or cmd in ("BOOST", "OVERTAKE"):
      return
    arg = message.get("carrotArg", "")
    if not isinstance(arg, (str, int, float)):
      return
    self.carrotCmdIndex = self.carrotIndex
    self.carrotCmd, self.carrotArg = cmd, str(arg)

  def _overtake_write(self, cmd, arg):
    self.carrotCmdIndex += 100
    self.carrotCmd = cmd
    self.carrotArg = arg
    self.overtake_cmd_index = self.overtake_seen_index = self.carrotCmdIndex

  def _overtake_highway(self, sm, CS, now, highway):
    """External navi's explicit road class wins; without one, use the fresh stock-navi motorway class.

    The ATC highway flag is False both for "not a motorway" and for "the app sent no road class". Only the first
    may rule out a pass, or a connected app without road data would disable AutoOvertake on every motorway.
    """
    if highway:
      return True
    if self.carrot_navi_active:
      if navi_motorway(sm, now) is False:
        return False
    elif self._external_route_connected() and self.roadcate not in (0, 1, 8):
      return False  # 0/1 without a fresh highway time, and the reset value 8, carry no road class
    return bool(CS is not None and sm.valid['carState'] and getattr(CS, "canValid", False) and
                (getattr(CS, "vehicleNaviControlledAccessRoad", False) or getattr(CS, "naviMotorway", False)))

  def update_auto_overtake(self, sm, CS, now, highway, legacy_sdi_active, rear_camera_holding, limit_kph=math.inf):
    """Called once per update_navi frame, right before _update_cmd()."""
    enforcement = bool(
      (legacy_sdi_active and self.xSpdType != 22 and (self.xSpdType in IN_SECTION or self.xSpdDist <= CAMERA_NEAR_M)) or
      rear_camera_holding or
      (CS is not None and not self.external_navigation_active and
       ((CS.speedLimit > 0 and 0 < CS.speedLimitDistance <= CAMERA_NEAR_M) or getattr(CS, "vehicleNaviSectionActive", False))))
    # "fork right prepare" is published for the next guidance at any distance, even 40 km ahead: only the executing
    # ATC types count here, and the distance decides the rest.
    atc_executing = "prepare" not in self.atcType and ("left" in self.atcType or "right" in self.atcType)
    exit_near = bool(
      atc_executing or
      (self.xTurnInfo in (1, 2, 3, 4, 6, 7, 8) and -50 < self.xDistToTurn < OVERTAKE_EXIT_GUARD_M))
    self._update_auto_overtake(sm, CS, now, self._overtake_highway(sm, CS, now, highway), enforcement, exit_near, limit_kph)
    self._show_lane_mode(CS, now)

  def _show_lane_mode(self, CS, now):
    """Show for a moment that the 3 s LFA hold (or the web setting) switched lane mode."""
    if CS is None or not getattr(CS, "canValid", False):
      return
    lane_mode = getattr(CS, "useLaneLineSpeed", 0.0) > 0
    previous, self.lane_mode_seen = getattr(self, "lane_mode_seen", None), lane_mode
    if previous is not None and previous != lane_mode:
      self.lane_mode_time = now
    if now - getattr(self, "lane_mode_time", -1e9) < SWITCH_SHOW_S:
      self.debugText += f" 차선모드:{'레인모드' if lane_mode else '레인리스'}"

  def _update_auto_overtake(self, sm, CS, now, highway, enforcement, exit_near, limit_kph=math.inf):
    if not hasattr(self, "auto_overtake"):
      self._init_auto_overtake()
    ao = self.auto_overtake
    vnavi = getattr(self, "vehicle_navi_tbt_active", False) and getattr(self, "vehicleNaviAtcSeparateSettings", False)
    if ao.state == "idle":
      self.overtake_vnavi = vnavi  # guidance switching between TMAP and stock navi must not end a running pass
    ao.set_params(*(self.auto_overtake_settings_vnavi if self.overtake_vnavi else self.auto_overtake_settings))
    if ao.switched_on != self.overtake_switched_on:
      ao.switched_on = self.overtake_switched_on
      self.overtake_switch_time = now
    if self.carrotCmdIndex != self.overtake_seen_index:
      # App, ATC display or another writer used the shared command slot.
      self.overtake_seen_index = self.carrotCmdIndex
      if self.carrotCmdIndex != self.overtake_cmd_index:
        self.overtake_foreign_time = now
    guiding = getattr(self, "lane_guide_level", 0) > 0 or (hasattr(self, "lane_guide_move") and self.lane_guide_move.busy)
    if not guiding and not ao.enabled and ao.state == "idle" and ao.lane == "NONE" and not ao.boost_active:
      self.overtake_status = "idle"
      if self.carrotCmd == "OVERTAKE" and self.carrotArg != "NONE":
        self._overtake_write("OVERTAKE", "NONE")
      return
    try:
      inp = self._overtake_input(sm, CS, now, highway, enforcement, exit_near, limit_kph)
    except (AttributeError, IndexError, KeyError, TypeError, ValueError):
      inp = OvertakeInput(now=now)  # unreadable inputs: inactive, every gate closed
    if guiding:
      # A change that the route needs comes first: no new pass, like close to an exit.
      inp.exit_near |= self.update_lane_guide(sm, inp, now, highway)
    self._look_at_the_right_lane(sm, CS, now, inp)
    out = ao.update(inp)
    lane = self.lane_guide_request(inp, ao) if guiding else out.lane
    effective = self.carrotArg if self.carrotCmd == "OVERTAKE" else "NONE"
    if lane != effective:
      self._overtake_write("OVERTAKE", lane)
    elif out.boost_kph is not None:
      self._overtake_write("BOOST", str(int(out.boost_kph)))
    self.overtake_status = out.status
    said = self.debugText
    self._show_overtake(ao, out, now, ao.wait_note(inp))
    if guiding:
      self.lane_guide_atc(now, inp)
      if out.status == "idle":
        self.show_lane_guide(now, said)

  def _look_at_the_right_lane(self, sm, CS, now, inp):
    if not hasattr(self, "right_lane_ahead"):
      self.right_lane_ahead = RightLaneAhead()
    ego = getattr(self, "lane_guide_ego", None)
    try:
      road = self.right_lane_ahead.update(now, CS.vehicleNaviExitPoints, sm['modelV2'], getattr(self, "lane_guide_points", ()),
                                          getattr(self, "lane_guide_driven", 0.0), ego.right.low if ego is not None else 0)
      inp.right_end_m, inp.home_end_m = road.end_m, road.home_end_m
      if inp.lane == 0 and ego is not None and 0 < inp.lane_count <= ego.left.low + 1:
        inp.lane = inp.lane_count  # so many lanes to our left that this is the last one
    except (AttributeError, IndexError, KeyError, TypeError, ValueError):
      pass  # no more than advice: the other checks of the right lane remain

  def _show_overtake(self, ao, out, now, waiting_for=""):
    if now - self.overtake_switch_time < SWITCH_SHOW_S:
      self.debugText += f" 자동추월:{'켜짐' if ao.switched_on else '꺼짐'}"
    elif out.status == "pass" and ao.return_reason is not None:
      waiting = "추월중" if ao.return_reason.startswith("느린차") else "복귀대기"
      self.debugText += f" {waiting}:{ao.return_reason}{ao.speed_note}" if ao.return_reason else " 복귀준비"
    elif waiting_for:
      self.debugText += f" {'복귀' if out.status == 'right' else '추월'}대기:{waiting_for}"
    elif out.status != "idle":
      self.debugText += f" OT:{out.status}"
    elif now < ao.ended_until and ao.ended_reason:
      self.debugText += f" 추월{'완료' if ao.last_event in DONE_LABELS else '종료'}:{ao.ended_reason}{ao.speed_note if ao.right_boost else ''}"
    elif ao.enabled and ao.block_reason != REASON_NO_SLOW_LEAD:
      # Held up by a slower lead: show which gate is closed, next to the road name.
      reason = ao.block_reason
      if reason == REASON_EXIT_NEAR and getattr(self, "xDistToTurn", 0) > 0:
        reason = f"분기{self.xDistToTurn / 1000:.1f}km앞"
      why_left = f"({ao.right_reason})" if ao.side == "left" and ao.right_reason else ""
      if reason == REASON_LEFTMOST:
        text = f" 추월불가:{reason}"  # not something to wait for: there is no lane to the left
      else:
        text = f" 추월대기:{reason}" if reason else f" 추월준비:{SIDE_NAMES[ao.side]}{why_left}"  # which mirror to check
      self.debugText += self._steady_gate(text, now, not reason, reason.split("·")[0] in LINE_REASONS)

  def _steady_gate(self, text, now, ready, line):
    """Keep the shown gate until it has been open for a moment, or texts that take turns could not be read."""
    shown, kind, was_ready, at, seen = getattr(self, "overtake_gate", ("", "", False, -1e9, -1e9))
    new = "".join(c for c in text if not c.isdigit())
    if new == kind:
      at = now
    elif not ready and now - seen < GATE_KEEP_S and now - at < GATE_KEEP_S and (line or not was_ready):
      self.overtake_gate = (shown, kind, was_ready, at, now)
      return shown
    self.overtake_gate = (text, new, ready, now, now)
    return text

  def _overtake_speed_ratio(self, CS):
    """Real speed / displayed speed. The display counts whole km/h, which would move every speed limit up and down."""
    ratio = float(getattr(CS, "vCluRatio", 1.0))
    if float(CS.vEgo) > RATIO_MIN_MPS and 0.8 < ratio < 1.2:
      before = getattr(self, "overtake_ratio", None)
      self.overtake_ratio = ratio if before is None else before + (ratio - before) * RATIO_FILTER
    return getattr(self, "overtake_ratio", None) or 1.0

  def _overtake_input(self, sm, CS, now, highway, enforcement, exit_near, limit_kph=math.inf):
    if CS is None:
      return OvertakeInput(now=now)
    cc = sm['carControl']
    model = sm['modelV2']
    radar = cars_beside(sm['radarState'], CS.vEgo, model)

    def current(key):
      return sm.alive[key] and sm.valid[key] and 0 <= now - sm.recv_time[key] < .35

    fresh = all(current(k) for k in ('carState', 'carControl', 'radarState', 'modelV2'))
    tracks_ok = current('liveTracks')
    radar_ok = (fresh and CS.canValid and tracks_ok and not sensor_fault(radar)
                and not getattr(CS, "stockSccLeadUnavailable", False))
    probs = list(model.laneLineProbs)
    lead = radar.leadOne

    def our_way(l):
      """Oncoming cars count only from the raw tracks. These lists are measured from the model path: it bends into the
      left lane during the change, and the cars behind the median would seem to come towards us in that lane."""
      return l.status and not float(CS.vEgo) + float(l.vRel) < ONCOMING_SPEED

    def side_leads(leads, max_offset=float("inf")):
      return tuple((float(l.dRel), float(l.vRel), float(l.dPath)) for l in leads if our_way(l) and not abs(float(l.dPath)) > max_offset)

    def no_offset(cars):
      return tuple((d, v_rel) for d, v_rel, _ in cars)

    # A car hugging the line, or a slightly wrong path, leaves a next-lane car just inside the 1.8 m "centre" list.
    hugging = [l for l in radar.leadsCenter if our_way(l) and
               not (lead.status and abs(float(l.dRel) - float(lead.dRel)) < 6.0 and abs(float(l.vLead) - float(lead.vLead)) < 3.0)]
    left_cars = side_leads((*radar.leadsLeft, radar.leadLeft, *(l for l in hugging if float(l.dPath) > CENTER_OFFSET_M)))

    lines = model.laneLines
    has_lines = len(lines) >= 3 and len(lines[1].y) > 0 and len(lines[2].y) > 0
    # Measure from the middle of our lane: the model path already bends into the left lane during the change.
    center_x, center_y = list(model.position.x), list(model.position.y)
    if len(model.laneLines) >= 3 and len(probs) >= 3 and min(probs[1], probs[2]) >= 0.5 and len(model.laneLines[1].x) >= 2:
      center_x = list(model.laneLines[1].x)
      center_y = [(a + b) / 2 for a, b in zip(model.laneLines[1].y, model.laneLines[2].y, strict=True)]
    raw_left, raw_right, raw_more, raw_seen = side_cars(sm['liveTracks'].points, center_x, center_y, float(CS.vEgo),
                                                        float(lead.dRel) if lead.status else None, float(lead.vLead))
    left_cars += raw_left
    right_leads = side_leads((*radar.leadsRight, radar.leadRight), NEXT_LANE_MAX_M) + raw_right
    right_cars = right_leads + raw_more + side_leads(l for l in hugging if float(l.dPath) < -CENTER_OFFSET_M)
    right_width = [b - a for x, a, b in zip(lines[2].x, lines[2].y, lines[3].y, strict=True) if x <= RIGHT_LANE_LOOK_M] if len(lines) >= 4 else []
    edges, stds = model.roadEdges, list(model.roadEdgeStds)
    left_edge = [a - e for x, a, e in zip(lines[1].x, lines[1].y, edges[0].y, strict=True) if x <= LOOK_M] \
      if len(lines) >= 3 and len(edges) == len(stds) == 2 and stds[0] <= EDGE_STD_MAX and len(edges[0].y) == len(lines[1].y) == len(lines[1].x) else []
    right_edge = [e - a for x, a, e in zip(lines[2].x, lines[2].y, edges[1].y, strict=True) if x <= RIGHT_LANE_LOOK_M] \
      if len(lines) >= 4 and len(edges) == len(stds) == 2 and stds[1] <= EDGE_STD_MAX and len(edges[1].y) == len(lines[2].y) else []

    markings = current("carState") and CS.canValid and marking_current(CS, now)
    return OvertakeInput(
      now=now,
      # Pressing the accelerator only overrides longActive; it neither cancels cruise nor a running pass.
      active=bool(fresh and cc.latActive and (cc.longActive or (cc.enabled and CS.gasPressed)) and CS.cruiseState.enabled),
      brake_pressed=bool(CS.brakePressed),
      gas_pressed=bool(CS.gasPressed),
      steering_pressed=bool(CS.steeringPressed),
      blinker_on=bool(CS.leftBlinker or CS.rightBlinker),
      v_ego=float(CS.vEgo),
      v_cruise_kph=float(CS.vCruise),
      limit_kph=float(limit_kph),
      speed_ratio=self._overtake_speed_ratio(CS),
      highway=bool(highway),
      lane=int(getattr(CS, "vehicleNaviCurrentLane", 0) or 0),
      lane_count=int(getattr(CS, "vehicleNaviLaneCount", 0) or 0),
      left_line_raw=int(getattr(CS, "leftLaneLine", -1)) if markings else -1,
      right_line_raw=int(getattr(CS, "rightLaneLine", -1)) if markings else -1,
      left_lane_prob=float(probs[0]) if probs else 0.0,
      right_lane_prob=float(probs[3]) if len(probs) >= 4 else 0.0,
      right_lane_width=(float(min(right_width)), float(max(right_width))) if right_width else (),
      left_edge_m=float(min(left_edge)) if left_edge else math.nan,
      right_edge_m=float(min(right_edge)) if right_edge else math.nan,
      left_line_m=-float(lines[1].y[0]) if has_lines else None,
      right_line_m=float(lines[2].y[0]) if has_lines else None,
      lines_sure=len(probs) >= 3 and min(probs[1], probs[2]) >= 0.5,
      left_bsd=bool(side_warning(CS, "left")),
      left_rear_d=float(getattr(CS, "leftRearLongDist", 0.0)),
      right_bsd=bool(side_warning(CS, "right")),
      lead_status=bool(lead.status),
      lead_d=float(lead.dRel),
      lead_v=float(lead.vLead),
      lead_radar=bool(lead.radar),
      right_rear_d=float(getattr(CS, "rightRearLongDist", 0.0)),
      left_front_d=float(getattr(CS, "leftLongDist", 0.0)),
      right_front_d=float(getattr(CS, "rightLongDist", 0.0)),
      bsd_ok=bool(getattr(CS, "tbtRearInputsAvailable", False)),
      left_leads=no_offset(left_cars),
      right_leads=no_offset(right_leads),
      right_cars=no_offset(right_cars),
      left_near=no_offset(raw_left),
      right_near=no_offset(raw_right),
      left_beside=left_cars,
      right_beside=right_cars,
      # Stock SCC (track 0) and vision see only the car ahead; a side list built from them proves nothing.
      side_radar=raw_seen or any(l.status and l.radarTrackId > 0 for l in (*radar.leadsLeft, *radar.leadsRight)),
      radar_ok=bool(radar_ok),
      enforcement=bool(enforcement),
      exit_near=bool(exit_near),
      lc_state=str(model.meta.laneChangeState),
      lc_dir=str(model.meta.laneChangeDirection),
      signalling=bool(model.meta.autoTurnSignalLaneChange and str(model.meta.autoTurnSignal) != 'none'),
      slot_owned=self.carrotCmdIndex == self.overtake_cmd_index,
      slot_quiet=now - self.overtake_foreign_time >= 0.5,
    )
