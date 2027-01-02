"""CarrotServ glue of the lfa2 AutoOvertake feature, run against real cereal messages."""
from types import SimpleNamespace

import pytest

from openpilot.cereal import log
from openpilot.selfdrive.carrot.auto_overtake import AutoOvertake
from openpilot.selfdrive.carrot.auto_overtake_serv import AutoOvertakeServMixin


class Serv(AutoOvertakeServMixin):
  def __init__(self, settings=(True, 5, 5, 10, 3, 0)):
    self.carrotCmdIndex, self.carrotCmd, self.carrotArg, self.debugText = 7, "", "", ""
    self.vehicle_navi_tbt_active = False
    self.vehicleNaviAtcSeparateSettings = True
    self.auto_overtake_settings = settings
    self.overtake_switched_on = True
    self.auto_overtake_settings_vnavi = (False, 5, 5, 10, 3, 0)


class SM(dict):
  def __init__(self, d):
    super().__init__(d)
    self.alive = dict.fromkeys(d, True)
    self.valid = dict.fromkeys(d, True)
    self.recv_time = dict.fromkeys(d, 100.)


def event(which):
  e = log.Event.new_message()
  e.init(which)
  return getattr(e, which)


def make_inputs():
  cs = event('carState')
  cs.canValid = True
  cs.tbtRightRearBlocked = False
  cs.vEgo = 90 / 3.6
  cs.vCruise = 100
  cs.cruiseState.enabled = True
  cs.tbtRearInputsAvailable = True
  cs.leftLaneLine = 10
  cs.rightLaneLine = 10
  cs.vehicleNaviCurrentLane = 2
  cs.vehicleNaviLaneCount = 3
  cc = event('carControl')
  cc.latActive = True
  cc.longActive = True
  rs = event('radarState')
  rs.leadOne.status = True
  rs.leadOne.dRel = 35
  rs.leadOne.vLead = 88 / 3.6
  left = rs.init('leadsLeft', 1)
  left[0].status = True
  left[0].dRel = 110  # faster car, more than 4 s ahead
  left[0].vRel = 3
  left[0].radarTrackId = 40
  mv = event('modelV2')
  mv.laneLineProbs = [0.9, 0.95, 0.95, 0.8]
  mv.meta.laneChangeState = 'off'
  mv.meta.laneChangeDirection = 'none'
  mv.position.x, mv.position.y = [0.0, 60.0, 120.0], [0.0, 0.0, 0.0]
  return cs, SM({'carState': cs, 'carControl': cc, 'radarState': rs, 'modelV2': mv, 'liveTracks': event('liveTracks')}), rs, mv


def run(serv, sm, cs, now, frames):
  for _ in range(frames):
    now += 0.05
    sm.recv_time = dict.fromkeys(sm, now)
    serv._update_auto_overtake(sm, cs, now, True, False, False)
  return now


def test_input_is_read_from_real_messages():
  cs, sm, rs, _ = make_inputs()
  serv = Serv()
  serv._init_auto_overtake()
  inp = serv._overtake_input(sm, cs, 100.0, True, False, False)
  assert inp.active and inp.lane == 2 and inp.left_line_raw == 10 and inp.lc_state == 'off' and not inp.lead_radar
  assert inp.left_leads == ((110.0, 3.0),)
  rs.leadOne.radar = True
  assert serv._overtake_input(sm, cs, 100.0, True, False, False).lead_radar


def test_hold_release_and_boost_through_the_command_slot():
  cs, sm, rs, mv = make_inputs()
  serv = Serv()
  now = run(serv, sm, cs, 100.0, 110)
  assert (serv.carrotCmd, serv.carrotArg, serv.carrotCmdIndex) == ('OVERTAKE', 'LEFT', 107)
  assert "OT:" in serv.debugText
  mv.meta.laneChangeState = 'laneChangeStarting'
  mv.meta.laneChangeDirection = 'left'
  now = run(serv, sm, cs, now, 20)
  mv.meta.laneChangeState = 'laneChangeFinishing'
  now = run(serv, sm, cs, now, 1)
  assert (serv.carrotCmd, serv.carrotArg) == ('OVERTAKE', 'NONE')
  mv.meta.laneChangeState = 'off'
  mv.meta.laneChangeDirection = 'none'
  rs.leadOne.status = False
  now = run(serv, sm, cs, now, 12)
  assert (serv.carrotCmd, serv.carrotArg) == ('BOOST', '10')
  # A foreign (app) command is not overwritten.
  serv.carrotCmdIndex, serv.carrotCmd, serv.carrotArg = 5, 'DISPLAY', 'MAP'
  cs.vCruise = 110
  run(serv, sm, cs, now, 1)
  assert serv.carrotCmd == 'DISPLAY'


def test_disabled_feature_releases_a_held_request():
  cs, sm, _, _ = make_inputs()
  serv = Serv(settings=(False, 5, 5, 10, 3, 0))
  serv.carrotCmd, serv.carrotArg = 'OVERTAKE', 'LEFT'
  run(serv, sm, cs, 100.0, 1)
  assert (serv.carrotCmd, serv.carrotArg) == ('OVERTAKE', 'NONE')


def test_lazy_init_without_settings_stays_idle():
  cs, sm, _, _ = make_inputs()
  serv = Serv()
  del serv.auto_overtake_settings, serv.auto_overtake_settings_vnavi
  run(serv, sm, cs, 100.0, 1)
  assert serv.overtake_status == 'idle' and serv.carrotCmd == ''


def test_stock_navi_selects_its_own_settings():
  cs, sm, _, _ = make_inputs()
  serv = Serv()
  serv.auto_overtake_settings_vnavi = (False, 7, 6, 5, 4, 2)
  serv.vehicle_navi_tbt_active = True
  run(serv, sm, cs, 100.0, 1)
  assert not serv.auto_overtake.enabled and serv.auto_overtake.speed_diff_kph == 7
  serv.vehicleNaviAtcSeparateSettings = False
  run(serv, sm, cs, 100.0, 1)
  assert serv.auto_overtake.enabled and isinstance(serv.auto_overtake, AutoOvertake)


class NaviState:
  external_navigation_active = False
  xSpdType = 0
  atcType = ""
  xTurnInfo = 0
  xDistToTurn = 0
  xSpdType = -1
  xSpdDist = 0


def test_enforcement_and_exit_guards():
  seen = []

  class S(NaviState, Serv):
    def _update_auto_overtake(self, sm, CS, now, highway, enforcement, exit_near, limit_kph):
      seen.append((enforcement, exit_near))

  cs, sm, _, _ = make_inputs()
  s = S()
  s.update_auto_overtake(sm, cs, 1.0, True, False, False)
  s.update_auto_overtake(sm, cs, 1.0, True, False, True)
  s.atcType = "fork right"
  s.update_auto_overtake(sm, cs, 1.0, True, False, False)
  s.atcType, s.xTurnInfo, s.xDistToTurn = "", 7, 1500
  s.update_auto_overtake(sm, cs, 1.0, True, True, False)
  assert seen == [(False, False), (True, False), (False, True), (True, True)]


@pytest.mark.parametrize("kind, distance, near", [(1, 6000, False), (1, 501, False), (1, 500, True), (1, 30, True), (3, 9000, True), (4, 8000, True), (100, 0, True), (22, 50, False)])
def test_only_a_near_camera_or_a_section_holds_the_added_speed(kind, distance, near):
  seen = []

  class S(NaviState, Serv):
    def _update_auto_overtake(self, sm, CS, now, highway, enforcement, exit_near, limit_kph):
      seen.append(enforcement)

  cs, sm, _, _ = make_inputs()
  s = S()
  s.xSpdType, s.xSpdDist = kind, distance
  s.update_auto_overtake(sm, cs, 1.0, True, True, False)
  s.xSpdType, s.external_navigation_active = -1, False  # the same from the car's own navigation
  if kind == 1:
    cs.speedLimit, cs.speedLimitDistance = 100, distance
  s.update_auto_overtake(sm, cs, 1.0, True, False, False)
  assert seen == [near, near and kind == 1]


def test_the_display_offset_reaches_the_decision():
  cs, sm, _, _ = make_inputs()
  serv = Serv()
  serv._init_auto_overtake()

  def ratio():
    return round(serv._overtake_input(sm, cs, 100.0, True, False, False).speed_ratio, 3)

  cs.vCluRatio = 0.0
  assert ratio() == 1.0  # the car does not report it
  cs.vCluRatio = 0.96
  assert ratio() == 0.96
  for i in range(200):  # the display toggles between two whole numbers
    cs.vCluRatio = 0.955 if i % 2 else 0.965
    assert abs(ratio() - 0.96) < 0.0011
  cs.vCluRatio, cs.vEgo = 1.0, 2.0
  assert abs(ratio() - 0.96) < 0.0011  # standing still says nothing


def test_the_navigation_limit_reaches_the_decision():
  """The lead drives 88 and the set speed is 100, but a section camera allows 90."""
  for limit, reason in ((250, " 추월대기:앞차확인4초"), (90, "")):
    cs, sm, _, _ = make_inputs()
    s = type("S", (NaviState, Serv), {})()
    s.update_auto_overtake(sm, cs, 100.0, True, False, False, limit)
    assert s.debugText == reason, limit


def test_block_reason_is_shown_only_behind_a_slow_lead():
  def text(change=lambda cs, rs: None, highway=True, exit_near=False, outer=.9):
    cs, sm, rs, mv = make_inputs()
    mv.laneLineProbs = [outer, .95, .95, .8]
    change(cs, rs)
    serv = Serv()
    serv._update_auto_overtake(sm, cs, 100.0, highway, False, exit_near)
    assert serv.carrotCmd == ""
    return serv.debugText

  assert text() == " 추월대기:앞차확인4초"
  assert text(highway=False) == " 추월대기:고속도로아님"
  assert text(exit_near=True) == " 추월대기:분기2km이내"
  assert text(lambda cs, rs: setattr(cs, 'leftLaneLine', 0)) == " 추월대기:차선정보없음"
  assert text(lambda cs, rs: setattr(cs, 'leftLaneLine', 21)) == " 추월대기:왼쪽차선색확인"

  def median(cs, rs):
    cs.vehicleNaviCurrentLane, cs.leftLaneLine = 1, 21

  assert text(median) == " 추월대기:왼쪽차선색확인"
  assert text(median, outer=.1) == " 추월불가:1차로"
  assert text(lambda cs, rs: setattr(cs, 'leftBlindspot', True)) == " 추월대기:왼쪽BSD"
  assert text(lambda cs, rs: setattr(rs.leadOne, 'status', False)) == ""


def test_highway_falls_back_to_stock_navi_only_without_an_explicit_external_class(monkeypatch):
  from openpilot.selfdrive.carrot import auto_overtake_serv as mod
  cs, sm, _, _ = make_inputs()
  cs.canValid = True
  serv = Serv()
  serv.carrot_navi_active, serv.roadcate, legacy = True, 8, [False]
  serv._external_route_connected = lambda: serv.carrot_navi_active or legacy[0]
  navi = [None]
  monkeypatch.setattr(mod, 'navi_motorway', lambda sm, now: navi[0])

  assert not serv._overtake_highway(sm, cs, 100.0, False)   # nobody reports a motorway
  cs.vehicleNaviControlledAccessRoad = True
  assert serv._overtake_highway(sm, cs, 100.0, False)       # app has no road class: stock navi decides
  navi[0] = False
  assert not serv._overtake_highway(sm, cs, 100.0, False)   # app says it is not a motorway
  serv.carrot_navi_active, legacy[0] = False, True
  assert serv._overtake_highway(sm, cs, 100.0, False)
  serv.roadcate = 2
  assert not serv._overtake_highway(sm, cs, 100.0, False)   # explicit national road
  serv.roadcate, cs.canValid = 8, False
  assert not serv._overtake_highway(sm, cs, 100.0, False)
  assert serv._overtake_highway(sm, cs, 100.0, True)


def test_far_guidance_never_blocks_a_pass():
  """The real ATC type is "<side> prepare" for the next guidance at any distance."""
  def run_at(atc_type, turn, dist):
    cs, sm, _, _ = make_inputs()
    cs.canValid = True
    serv = Serv()
    serv.carrot_navi_active, serv.roadcate, serv.external_navigation_active, serv.xSpdType = False, 0, True, -1
    serv._external_route_connected = lambda: True
    serv.atcType, serv.xTurnInfo, serv.xDistToTurn = atc_type, turn, dist
    now = 100.0
    for _ in range(110):
      now += 0.05
      sm.recv_time = dict.fromkeys(sm, now)
      serv.debugText = ""
      serv.update_auto_overtake(sm, cs, now, True, False, False)
    return serv

  for kind, turn in (("fork right prepare", 4), ("fork left prepare", 3), ("turn right prepare", 2)):
    assert run_at(kind, turn, 40000).carrotArg == "LEFT"
    assert run_at(kind, turn, 2100).carrotArg == "LEFT"
    near = run_at(kind, turn, 1400)
    assert near.carrotCmd == "" and near.debugText == " 추월대기:분기1.4km앞"
  assert run_at("fork right", 4, 300).carrotCmd == ""
  assert run_at("atc right", 2, 0).debugText == " 추월대기:분기2km이내"


def test_return_status_is_shown_while_passing():
  cs, sm, _, _ = make_inputs()
  serv = Serv()
  serv._init_auto_overtake()
  out = type("Out", (), {"lane": "NONE", "boost_kph": None, "status": "pass"})()
  serv.auto_overtake.update = lambda inp: out
  for reason, text in ((None, " OT:pass"), ("오른쪽차량", " 복귀대기:오른쪽차량"), ("", " 복귀준비"),
                       ("느린차45m", " 추월중:느린차45m")):
    serv.debugText, serv.auto_overtake.return_reason = "", reason
    serv._update_auto_overtake(sm, cs, 100.0, True, False, False)
    assert serv.debugText == text


def test_exit_ramp_and_guardrail_are_not_in_the_next_lane():
  cs, sm, rs, _ = make_inputs()
  right = rs.init('leadsRight', 3)
  right[2].radarTrackId = 41
  for lead, (d, vr, offset) in zip(right, ((40, -6, -8.5), (30, -25, -7.0), (60, -1, -3.6)), strict=True):
    lead.status, lead.dRel, lead.vRel, lead.dPath = True, d, vr, offset
  serv = Serv()
  serv._init_auto_overtake()
  inp = serv._overtake_input(sm, cs, 100.0, True, False, False)
  assert inp.right_leads == ((60.0, -1.0),) and inp.side_radar
  assert [(d, vr, round(side, 1)) for d, vr, side in inp.right_beside] == [(60.0, -1.0, -3.6)]


def test_accelerator_and_guidance_source_do_not_end_a_running_pass():
  cs, sm, _, _ = make_inputs()
  serv = Serv()
  serv._init_auto_overtake()
  sm['carControl'].enabled, sm['carControl'].longActive, cs.gasPressed = True, False, True
  assert serv._overtake_input(sm, cs, 100.0, True, False, False).active
  cs.gasPressed = False
  assert not serv._overtake_input(sm, cs, 100.0, True, False, False).active

  serv.auto_overtake_settings, serv.auto_overtake_settings_vnavi = (True, 5, 5, 0, 3, 0), (False, 5, 5, 0, 3, 0)
  sm['carControl'].longActive = True
  serv.auto_overtake.state, serv.auto_overtake.state_time = "pass", 100.0
  serv.vehicle_navi_tbt_active = serv.vehicleNaviAtcSeparateSettings = True
  run(serv, sm, cs, 100.0, 5)
  assert serv.auto_overtake.state == "pass"


def test_ended_pass_is_explained_on_screen():
  cs, sm, rs, mv = make_inputs()
  rs.leadOne.status = False
  serv = Serv()
  serv._init_auto_overtake()
  serv.auto_overtake_settings = (True, 5, 5, 0, 3, 0)
  serv.auto_overtake.state, serv.auto_overtake.state_time = "pass", 100.0
  mv.meta.laneChangeState, mv.meta.laneChangeDirection = 'laneChangeStarting', 'right'
  serv.debugText = ""
  serv._update_auto_overtake(sm, cs, 100.05, True, False, False)
  assert serv.debugText.endswith(" 추월종료:운전자차로변경")


def test_starts_switched_off_and_the_lfa_button_state_is_shown():
  cs, sm, _, _ = make_inputs()
  serv = Serv()
  serv.overtake_switched_on = False
  now = run(serv, sm, cs, 100.0, 200)
  assert serv.carrotCmd == "" and serv.debugText.endswith(" 추월대기:LFA길게눌러켜기")
  serv.overtake_switched_on, serv.debugText = True, ""
  now = run(serv, sm, cs, now, 1)
  assert serv.debugText == " 자동추월:켜짐"
  now = run(serv, sm, cs, now, 60)
  assert serv.carrotArg == "LEFT"
  serv.overtake_switched_on, serv.debugText = False, ""
  run(serv, sm, cs, now, 1)
  assert serv.carrotArg == "ABORT" and serv.debugText == " 자동추월:꺼짐"


def test_switch_param_is_read_with_the_settings():
  serv = Serv()
  serv._get_int_param = lambda name, default: default
  serv._get_bool_param = lambda name, default: name == "AutoOvertakeActive"
  serv.read_auto_overtake_params()
  assert serv.overtake_switched_on


def test_left_car_near_the_line_counts_but_the_lead_itself_does_not():
  cs, sm, rs, _ = make_inputs()
  center = rs.init('leadsCenter', 3)
  for lead, (d, v, offset) in zip(center, ((36, 88, 1.3), (45, 80, 1.4), (50, 80, -1.4)), strict=True):
    lead.status, lead.dRel, lead.vLead, lead.vRel, lead.dPath = True, d, v / 3.6, (v - 90) / 3.6, offset
  serv = Serv()
  serv._init_auto_overtake()
  inp = serv._overtake_input(sm, cs, 100.0, True, False, False)
  assert [d for d, _ in inp.left_leads] == [110.0, 45.0]


def test_stock_scc_or_vision_is_not_side_radar():
  cs, sm, rs, _ = make_inputs()
  serv = Serv()
  serv._init_auto_overtake()
  for track, expected in ((40, True), (0, False), (-1, False)):
    rs.leadsLeft[0].radarTrackId = track
    add_tracks(sm, [(35, 2.5, 88, 'scc')])
    assert serv._overtake_input(sm, cs, 100.0, True, False, False).side_radar is expected


def add_tracks(sm, tracks):
  points = sm['liveTracks'].init('points', len(tracks))
  for i, (point, (d, y, v_kph, source)) in enumerate(zip(points, tracks, strict=True)):
    point.trackId, point.dRel, point.yRel, point.vRel = 40 + i, d, y, (v_kph - 90) / 3.6
    point.measured, point.radarSource = True, source


def test_front_radar_track_of_a_much_slower_left_car_stops_the_pass():
  """radarState drops front-radar cars over 18 km/h slower than us when the corner radar is on."""
  cs, sm, _, _ = make_inputs()
  add_tracks(sm, [(70, 3.4, 60, 'frontRadar')])
  serv = Serv()
  run(serv, sm, cs, 100.0, 200)
  assert serv.carrotCmd == "" and serv.auto_overtake.block_reason == "왼쪽차로느림"


def test_only_an_oncoming_car_in_the_next_lane_counts():
  """During the change the model path is already in the left lane, 3.5 m closer to the cars behind the median."""
  for y, d, blocked in ((3.4, 60, True), (3.4, 100, False), (5.2, 60, False), (8.6, 60, False), (-3.4, 60, False)):
    cs, sm, rs, mv = make_inputs()
    mv.position.y = [-3.5, -3.5, -3.5]
    lines = mv.init('laneLines', 4)
    for line, offset in zip(lines, (-5.25, -1.75, 1.75, 5.25), strict=True):
      line.x, line.y = [0.0, 60.0, 120.0], [offset] * 3
    add_tracks(sm, [(d, y, -100, 'frontRadar')])
    rs.leadsLeft[0].dRel, rs.leadsLeft[0].vRel, rs.leadsLeft[0].dPath = d, (-100 - 90) / 3.6, y - 3.5
    serv = Serv()
    now = run(serv, sm, cs, 100.0, 20)
    assert (serv.auto_overtake.oncoming_until > now) is blocked, (y, d)
    assert bool(serv._overtake_input(sm, cs, now, True, False, False).left_leads) is blocked


def test_raw_tracks_follow_the_curve_and_skip_scc_clutter_and_the_lead():
  cs, sm, _, mv = make_inputs()
  mv.position.y = [0.0, -4.0, -16.0]  # left curve
  add_tracks(sm, [
    (60, 7.5, 70, 'frontRadar'),       # left lane on the curve
    (60, 0.5, 70, 'corner235'),        # right lane on the curve
    (35, 3.6, 88, 'frontRadar'),       # the lead, 1.3 m off the path
    (60, 7.5, 70, 'scc'),
    (90, 13.0, 0, 'frontRadar'),       # sign or bridge far ahead
    (50, 6.5, 0, 'frontRadar'),        # stopped inside the left lane
    (100, 15.0, -100, 'frontRadar'),   # opposite carriageway, position uncertain
  ])
  serv = Serv()
  serv._init_auto_overtake()
  inp = serv._overtake_input(sm, cs, 100.0, True, False, False)
  assert [d for d, _ in inp.left_leads] == [110.0, 60.0, 50.0] and [d for d, _ in inp.right_leads] == [60.0]
  sm.valid['liveTracks'] = False
  assert not serv._overtake_input(sm, cs, 100.0, True, False, False).radar_ok


def test_left_lane_car_is_still_seen_while_the_path_bends_into_its_lane():
  cs, sm, _, mv = make_inputs()
  mv.position.y = [0.0, -3.5, -3.5]
  lines = mv.init('laneLines', 4)
  for line, y in zip(lines, (-5.4, -1.8, 1.8, 5.4), strict=True):
    line.x, line.y = [0.0, 60.0, 120.0], [y] * 3
  add_tracks(sm, [(22, 3.5, 72, 'frontRadar')])
  serv = Serv()
  serv._init_auto_overtake()
  inp = serv._overtake_input(sm, cs, 100.0, True, False, False)
  assert (22.0, -5.0) in [(d, round(v, 3)) for d, v in inp.left_leads]
  assert round(inp.left_line_m, 2) == round(inp.right_line_m, 2) == 1.8 and inp.lines_sure  # both positive inside the lane


def test_lane_mode_switch_is_shown_for_a_moment():
  serv, cs = Serv(), SimpleNamespace(useLaneLineSpeed=40.0, canValid=True)

  def text(now):
    serv.debugText = ""
    serv._show_lane_mode(cs, now)
    return serv.debugText

  assert text(100.0) == ""  # the start value is not a switch
  cs.useLaneLineSpeed = 0.0
  assert text(101.0) == " 차선모드:레인리스" and text(104.9) == " 차선모드:레인리스" and text(105.1) == ""
  cs.useLaneLineSpeed = 40.0
  assert text(106.0) == " 차선모드:레인모드"


def three_lanes(right_edge=5.4):
  """Lane 2 of 3 without lane data; the outer right line is `right_edge` metres to the right (0..50 m, 50..120 m)."""
  cs, sm, rs, mv = make_inputs()
  cs.vehicleNaviCurrentLane = cs.vehicleNaviLaneCount = 0
  near, far = right_edge if isinstance(right_edge, tuple) else (right_edge, right_edge)
  for line, y in zip(mv.init('laneLines', 4), ([-5.4] * 4, [-1.8] * 4, [1.8] * 4, [5.4, near, far, far]), strict=True):
    line.x, line.y = [0.0, 40.0, 60.0, 120.0], y
  rs.leadOne.status = False
  serv = Serv(settings=(True, 5, 5, 10, 3, 0, True))
  add_tracks(sm, [(60, -3.5, 100, 'frontRadar')])
  now = run(serv, sm, cs, 100.0, 2300)  # 2.9 km without a slower car ahead, some traffic in the right lane
  sm['liveTracks'].init('points', 0)
  now = run(serv, sm, cs, now, 200)
  assert serv.carrotCmd == "" and serv.auto_overtake.right_lane.remaining == 0.0 and serv.auto_overtake.right_lane.in_use
  rs.leadOne.status = True
  return serv, cs, sm, rs, mv, now


def test_free_right_lane_first_through_the_command_slot():
  serv, cs, sm, _, mv, now = three_lanes()
  now = run(serv, sm, cs, now, 85)
  serv.debugText = ""
  now = run(serv, sm, cs, now, 1)
  assert serv.debugText == " 추월준비:오른쪽"
  now = run(serv, sm, cs, now, 40)
  assert (serv.carrotCmd, serv.carrotArg) == ('OVERTAKE', 'RIGHT') and serv.debugText.endswith(" OT:moveright")
  mv.meta.laneChangeDirection = 'right'
  for state in ('laneChangeStarting', 'laneChangeFinishing'):
    for moved in ([0.1 * i for i in range(36)] if state == 'laneChangeStarting' else [3.6]):
      left, right = (1.8 + moved, 1.8 - moved) if moved < 1.8 else (moved - 1.8, 5.4 - moved)
      mv.laneLines[1].y, mv.laneLines[2].y = [-left] * 4, [right] * 4
      mv.meta.laneChangeState = state
      serv.debugText = ""
      now = run(serv, sm, cs, now, 1)
  mv.meta.laneChangeState, mv.meta.laneChangeDirection = 'off', 'none'
  serv.debugText = ""
  now = run(serv, sm, cs, now, 1)
  assert (serv.carrotCmd, serv.carrotArg) == ('OVERTAKE', 'NONE') and serv.debugText == " 추월완료:오른쪽차로유지"
  run(serv, sm, cs, now, 180)
  assert serv.carrotArg == "NONE" and cs.vCruise == 100  # neither a return nor a raised set speed


def test_right_lane_cars_far_ahead_or_on_the_line_send_the_pass_to_the_left():
  def side(change, right_edge=5.4):
    serv, cs, sm, rs, _, now = three_lanes(right_edge)
    change(sm, rs)
    run(serv, sm, cs, now, 110)
    return serv.carrotArg

  def on_the_line(sm, rs):
    car = rs.init('leadsCenter', 2)
    for lead, (d, v, offset) in zip(car, ((36, 88, -1.3), (55, 80, -1.4)), strict=True):  # the lead itself, and one hugging the line
      lead.status, lead.dRel, lead.vLead, lead.vRel, lead.dPath = True, d, v / 3.6, (v - 90) / 3.6, offset

  assert side(lambda sm, rs: None) == "RIGHT"
  assert side(lambda sm, rs: add_tracks(sm, [(150, -3.5, 80, 'frontRadar')])) == "LEFT"
  assert side(lambda sm, rs: add_tracks(sm, [(150, -3.5, 110, 'frontRadar')])) == "RIGHT"
  assert side(lambda sm, rs: add_tracks(sm, [(150, -3.5, 0, 'frontRadar')])) == "RIGHT"  # sign or bridge
  assert side(on_the_line) == "LEFT"
  assert side(lambda sm, rs: None, right_edge=(7.0, 7.0)) == "LEFT"  # widens within 50 m: an exit
  assert side(lambda sm, rs: None, right_edge=(5.4, 7.0)) == "RIGHT"  # too far ahead for this line


def test_right_first_is_read_for_both_navigation_sources():
  serv, names = Serv(), []
  serv._get_int_param = lambda name, default: default
  serv._get_bool_param = lambda name, default: names.append(name) or default
  serv.read_auto_overtake_params()
  assert {"AutoOvertakeRightFirst", "VehicleNaviAtcOvertakeRightFirst"} <= set(names)
  assert serv.auto_overtake_settings[-1] is serv.auto_overtake_settings_vnavi[-1] is True


def test_app_update_preserves_local_lane_and_boost_commands():
  serv = Serv()
  serv.carrotIndex = 55
  serv._overtake_write("OVERTAKE", "ABORT")
  previous = serv.carrotCmdIndex, serv.carrotCmd, serv.carrotArg
  for cmd, arg in (("OVERTAKE", "LEFT"), ("BOOST", "10"), (None, ""), ("SPEED", {})):
    serv._receive_app_command({"carrotCmd": cmd, "carrotArg": arg})
    assert (serv.carrotCmdIndex, serv.carrotCmd, serv.carrotArg) == previous
  serv._receive_app_command({"carrotCmd": "DISPLAY", "carrotArg": "MAP"})
  assert (serv.carrotCmdIndex, serv.carrotCmd, serv.carrotArg) == (55, "DISPLAY", "MAP")
  serv._overtake_write("BOOST", "5")
  assert (serv.carrotCmd, serv.carrotArg) == ("BOOST", "5")


def test_gates_that_take_turns_are_shown_as_one_steady_text():
  serv, now, shown = Serv(), 100.0, []
  def show(text, seconds, ready=False, line=True):
    nonlocal now
    for _ in range(round(seconds / 0.05)):
      now += 0.05
      got = serv._steady_gate(text, now, ready, line)
      if not shown or shown[-1] != got:
        shown.append(got)
  for _ in range(20):
    show("대기:왼쪽차선색확인", 0.3)
    show("대기:왼쪽차로인식·오른쪽차로미사용", 0.4)
  assert shown == ["대기:왼쪽차선색확인"]
  show("대기:지나온차55m", 1.0, line=False)
  show("대기:지나온차54m", 0.05, line=False)
  assert shown[1:] == ["대기:지나온차55m", "대기:지나온차54m"]  # another gate that lasts, and its numbers at once
  show("준비:왼쪽", 0.05, ready=True)
  show("대기:왼쪽차로인식", 0.3)
  show("준비:왼쪽", 0.05, ready=True)
  assert shown[3:] == ["준비:왼쪽"]
  show("대기:왼쪽BSD", 0.05, line=False)
  assert shown[4:] == ["대기:왼쪽BSD"]  # a car: at once


def test_stale_lane_stamp_cannot_request_a_change():
  cs, sm, _, _ = make_inputs()
  serv = Serv()
  cs.laneLineInfoMonoTime = 99_000_000_000
  run(serv, sm, cs, 100., 110)
  assert serv.carrotArg not in ('LEFT', 'RIGHT')
