"""lfa2 LaneGuideMode: where we are, what the app wants, and the change to that lane. Real cereal messages, real wiring."""
import math
from dataclasses import replace

import pytest
from openpilot.cereal import log
from openpilot.selfdrive.carrot.auto_overtake import AutoOvertake, OvertakeInput
from openpilot.selfdrive.carrot.auto_overtake_serv import AutoOvertakeServMixin
from openpilot.selfdrive.carrot.lane_guide import (
  MANY, EgoLane, Guide, LanePoint, RoadView, decide, guide_text, keeps_right_change_away, lane_points,
)
from openpilot.selfdrive.carrot.lane_guide_move import IDLE, MOVING, READY, REQUEST, SETTLE, LaneMove

LEFT, STRAIGHT, RIGHT = 0x02, 0x08, 0x20
DT = 0.05


def navi(*groups, connected=True, off_route=False):
  """groups: (distance, arrows, usable lanes, marked lanes)"""
  event = log.Event.new_message()
  message = event.init('carrotNavi')
  message.connected, message.sessionId = connected, "s"
  message.navigationStatus.meta.present, message.navigationStatus.offRoute = True, off_route
  lanes = [message.laneCurrent, *message.init('laneAhead', max(0, len(groups) - 1))]
  for lane, (distance, arrows, usable, marked) in zip(lanes, groups, strict=False):
    lane.meta.present, lane.visible = True, True
    lane.meta.receivedMonoTimeNanos = 1
    lane.count, lane.distanceM, lane.turnInfo = len(arrows), distance, arrows
    lane.available = [a if i in usable else 0 for i, a in enumerate(arrows)]
    lane.etcInfo = [0x80 if i in marked else 0 for i in range(len(arrows))]
  return message


def test_lane_groups_are_checked_before_they_are_used():
  arrows = [LEFT, LEFT | STRAIGHT, STRAIGHT, STRAIGHT | RIGHT]
  point, = lane_points(navi((400, arrows, (0, 1), (0,))))
  assert (point.distance, point.count, point.recommended) == (400, 4, (0,))
  assert lane_points(navi((400, arrows, (0, 1), ())))[0].recommended == (0, 1)  # nothing marked: all usable ones
  assert [p.distance for p in lane_points(navi((900, arrows, (3,), ()), (400, arrows, (0,), ())))] == [400, 900]
  assert len(lane_points(navi((400, arrows, (0,), ()), (400, arrows, (0,), ())))) == 1
  for bad in (navi((400, arrows, (), ())), navi((0, arrows, (0,), ())), navi((400, arrows, (0,), ()), off_route=True),
              navi((400, arrows, (0,), ()), connected=False)):
    assert lane_points(bad) == ()
  wrong = navi((400, arrows, (0,), ()))
  wrong.laneCurrent.count = 3
  assert lane_points(wrong) == ()
  wrong = navi((400, arrows, (0,), ()))
  wrong.laneCurrent.available = [RIGHT, 0, 0, 0]  # a way that the arrows of this lane do not show
  assert lane_points(wrong) == ()


@pytest.mark.parametrize("arrows,usable,good", [
  ([LEFT, STRAIGHT, STRAIGHT, RIGHT], 0, True), ([RIGHT, STRAIGHT, STRAIGHT, LEFT], 0, False), ([RIGHT, STRAIGHT, STRAIGHT], 0, False),
  ([STRAIGHT, LEFT, STRAIGHT, RIGHT], 1, True), ([STRAIGHT, STRAIGHT, LEFT], 2, False), ([LEFT, LEFT | STRAIGHT, STRAIGHT | RIGHT, RIGHT], 0, True),
])
def test_an_impossible_order_of_lanes_is_not_used(arrows, usable, good):
  assert bool(lane_points(navi((400, arrows, (usable,), ())))) == good


class Road:
  """Drives an EgoLane along lanes with known edges."""
  def __init__(self, highway=True):
    self.ego, self.now, self.highway = EgoLane(), 100.0, highway

  def drive(self, seconds=1.0, left=(20, 0.0, 0.5), right=(10, 0.9, 7.5), step=0, valid=True, lost=False, v_ego=25.0):
    for i in range(round(seconds / DT)):
      self.now += DT
      self.ego.update(RoadView(now=self.now, v_ego=v_ego, highway=self.highway, valid=valid, line_raw=(left[0], right[0]),
                               outer_prob=(left[1], right[1]), edge_m=(left[2], right[2]), step=step if i == 0 else 0, lost=lost and i == 0))
    return (self.ego.left.low, self.ego.left.high), (self.ego.right.low, self.ego.right.high)


def test_our_lane_is_counted_from_the_edges_and_from_crossed_lines():
  road = Road()
  assert road.drive(0.3) == ((0, MANY), (0, MANY))          # not long enough
  assert road.drive(0.7) == ((0, 0), (1, 2))                # beside the median, two lanes at most on the right
  assert road.drive(0.3, left=(10, 0.0, None), right=(-1, 0.0, None), step=1) == ((1, 1), (0, 1))
  assert road.drive(1.0, left=(10, 0.9, 3.9), right=(11, 0.1, 1.5)) == ((1, 1), (0, 0))
  assert road.drive(1.0, left=(10, 0.9, None), right=(11, 0.1, 1.5), step=-1)[0] == (1, MANY)  # eyes before memory
  assert road.drive(0.1, lost=True) == ((0, MANY), (0, MANY))


def test_a_remembered_edge_expires():
  road = Road()
  road.drive(1.0)
  assert road.drive(10.0, left=(10, 0.0, None), right=(-1, 0.0, None))[0] == (0, 0)
  assert road.drive(60.0, left=(-1, 0.0, None), right=(-1, 0.0, None))[0] == (0, MANY)


def test_a_lane_that_begins_beside_us_is_known_as_new():
  road = Road()
  road.drive(1.0, left=(10, 0.9, 3.8), right=(11, 0.1, 1.5))
  assert road.ego.right.opened_m == math.inf
  road.drive(2.0, left=(10, 0.9, 3.8), right=(10, 0.9, 5.0))
  assert road.ego.right.opened_m < 60
  assert road.ego.right.low == 1


def test_a_wide_shoulder_is_no_lane():
  assert Road().drive(1.0, left=(10, 0.9, None), right=(11, 0.1, 3.5))[1] == (0, 0)
  assert Road().drive(1.0, left=(10, 0.9, None), right=(11, 0.4, 3.5))[1] == (0, 1)  # something may be there


def ego(left, right, beside_m=1000.0):
  result = EgoLane()
  result.left.beside_m = result.right.beside_m = beside_m
  (result.left.low, result.left.high), (result.right.low, result.right.high) = left, right
  return result


def point(count=4, recommended=(0,), distance=400.0, arrows=None):
  return LanePoint(distance, count, recommended, arrows or tuple(STRAIGHT if i in recommended else 0 for i in range(count)))


@pytest.mark.parametrize("side,lanes,expected", [
  (((2, 2), (1, 1)), (0,), (-2, False)),
  (((1, 1), (2, 2)), (3,), (2, False)),
  (((0, 0), (3, 3)), (0, 1), (0, True)),
  (((1, 2), (1, 2)), (0,), (-1, False)),     # at least one lane, whichever it is
  (((0, 2), (1, 3)), (1,), (0, False)),      # could be either side: nothing to do
  (((0, MANY), (0, MANY)), (0,), (0, False)),
  (((3, 3), (3, 3)), (0,), None),            # more lanes than the app says: one of both is wrong
])
def test_a_decision_must_hold_for_every_lane_we_may_be_in(side, lanes, expected):
  guide = decide((point(recommended=lanes),), ego(*side), True)
  assert (guide.lane and (guide.need, guide.stay)) == expected


def test_a_lane_may_still_begin_before_the_junction():
  # Beside the median in the city: a pocket for the left turn may open, so this is not surely the turning lane yet.
  ours = ego((0, 0), (2, 2))
  far, near = decide((point(4),), ours, False), decide((point(3, distance=30.0),), ours, False)
  assert not far.stay and near.stay and far.need == near.need == 0
  assert decide((point(3),), ours, False).stay  # as many lanes as we see: no room for another one


def test_the_next_junction_counts_only_within_the_lanes_of_the_first():
  ours = ego((1, 1), (2, 2))
  first, later = point(recommended=(1, 2, 3), distance=300.0), point(recommended=(3,), distance=900.0)
  assert decide((first, later), ours, True).need == 2
  assert decide((point(recommended=(1,), distance=300.0), later), ours, True).stay
  assert decide((first, point(recommended=(3,), distance=2500.0)), ours, True).point is first


def test_lanes_that_contradict_the_turn_are_not_used():
  left, ours = point(arrows=(LEFT, 0, 0, 0)), ego((1, 1), (2, 2))
  assert decide((left,), ours, True, 4, 420.0) == Guide()
  assert decide((left,), ours, True, 3, 420.0).need == -1
  assert decide((left,), ours, True, 4, 900.0).need == -1          # another junction
  assert decide((point(),), ours, True, 4, 420.0).need == -1       # straight on may be the right branch


def test_a_left_turn_without_lane_data_needs_the_leftmost_lane():
  guide = decide((), ego((1, 1), (1, 1)), False, 1, 400.0)
  assert guide.by_turn and guide.need == -1 and not keeps_right_change_away(guide, ego((1, 1), (1, 1)), False)
  assert decide((), ego((0, 0), (1, 1)), False, 1, 400.0).stay
  assert decide((), ego((1, 1), (1, 1)), True, 1, 400.0) == decide((), ego((1, 1), (1, 1)), False, 2, 400.0) == Guide()


def held(target, sides, **kwargs):
  ours = ego(*sides, **kwargs)
  return keeps_right_change_away(decide((target,), ours, True), ours, True)


def test_a_right_change_is_held_only_out_of_a_lane_that_leads_right():
  both = replace(point(recommended=(2, 3), arrows=(0, 0, RIGHT, RIGHT)), turns=(STRAIGHT, STRAIGHT, RIGHT, RIGHT))
  assert held(both, ((2, 2), (1, 1)))
  assert not held(both, ((3, 3), (0, 0)))                    # the exit lane may still open
  assert held(both, ((2, MANY), (1, 1)))
  assert not held(both, ((2, MANY), (1, 1)), beside_m=300.0) # the lane beside us may be the exit lane, not counted by the app
  assert held(both, ((2, 2), (1, 1)), beside_m=300.0)        # counted from the left
  shared = replace(both, turns=(STRAIGHT, STRAIGHT, STRAIGHT | RIGHT, RIGHT))
  assert not held(shared, ((2, 2), (1, 1)))                  # its arrow may mean an exit lane that the app does not count
  assert not held(replace(both, turns=()), ((2, 2), (1, 1)))
  assert not held(both, ((1, 1), (2, 2)))
  assert not held(point(recommended=(2, 3), arrows=(0, 0, STRAIGHT, RIGHT)), ((2, 2), (1, 1)))
  assert held(point(recommended=(0,)), ((1, 1), (2, 2)))


def test_a_new_lane_beside_us_may_be_gone_at_the_junction():
  ours = ego((0, MANY), (1, 1))
  assert ours.index(3, True) == (0, 1)
  ours.right.opened_m = 200.0
  assert ours.index(3, True) == (0, 2)


def test_the_sentence_on_screen():
  assert guide_text(decide((point(),), ego((1, 1), (2, 2)), True)) == "현재 2/4차로, 권장 1차로 (왼쪽 1칸)"
  assert guide_text(decide((point(recommended=(0, 1)),), ego((1, 1), (2, 2)), True)) == "현재 2/4차로 (권장 차로)"
  assert guide_text(decide((point(),), ego((0, MANY), (0, MANY)), True)) == "권장 1/4차로 (현재 차로 모름)"
  assert guide_text(decide((), ego((1, 1), (1, 1)), False, 1, 400.0)) == "좌회전: 왼쪽 끝 차로로"
  assert guide_text(Guide()) == ""


# ── the change ──

class Traffic:
  """LaneMove with a view of the traffic and a DesireHelper that follows the request."""
  def __init__(self, side="right", **changes):
    self.move, self.ao = LaneMove(), AutoOvertake()
    self.ao.side_radar_seen, self.ao.left_rear_max, self.ao.right_rear_max = True, 25.0, 25.0
    self.ego, self.side, self.now = ego((1, 1), (1, 1)), side, 100.0
    self.inp = OvertakeInput(**{'now': 0, 'active': True, 'highway': True, 'v_ego': 25.0, 'v_cruise_kph': 100, 'left_line_raw': 10, 'right_line_raw': 10,
                                    'lines_sure': True, 'radar_ok': True, 'bsd_ok': True, 'left_bsd': False, 'right_bsd': False} | changes)

  def run(self, seconds, wanted=True, step=0, allowed=True, **changes):
    for name, value in changes.items():
      setattr(self.inp, name, value)
    for i in range(max(1, round(seconds / DT))):
      self.now += DT
      self.inp.now = self.now
      for side in (self.ego.left, self.ego.right):
        side.beside_m, side.beside_at = 500.0, self.now
      self.move.update(self.inp, self.ao, self.ego, step if i == 0 else 0, self.side if wanted else None, allowed)
    return self.move.state, self.move.lane

  def moving(self):
    self.run(3.7)
    self.run(0.1, lc_state="preLaneChange", lc_dir=self.side)
    assert self.run(0.1, lc_state="laneChangeStarting") == (MOVING, self.side.upper())
    return self


def test_one_lane_is_announced_requested_and_settled():
  car = Traffic()
  assert car.run(1.0) == (IDLE, "NONE")
  assert car.run(1.0) == (READY, "NONE") and car.move.text(car.now) == "차로 이동 준비: 오른쪽"
  assert car.run(1.7) == (REQUEST, "RIGHT") and car.move.busy
  car.run(0.1, lc_state="preLaneChange", lc_dir="right")
  assert car.run(1.0, lc_state="laneChangeStarting") == (MOVING, "RIGHT")
  assert car.run(1.0, step=1) == (MOVING, "RIGHT")
  assert car.run(0.1, lc_state="laneChangeFinishing") == (MOVING, "NONE")
  assert car.run(0.1, lc_state="off", lc_dir="none") == (SETTLE, "NONE")
  assert car.run(1.0) == (SETTLE, "NONE")
  assert car.run(1.5)[0] == READY  # the next lane


@pytest.mark.parametrize("change", [
  {'right_line_raw': 11}, {'right_line_raw': 20}, {'right_line_raw': 30}, {'right_line_raw': -1}, {'v_ego': 38 / 3.6}, {'right_bsd': True},
  {'right_rear_d': 8.0}, {'right_cars': ((15.0, 0.0),)}, {'right_cars': ((60.0, -14.0),)}, {'brake_pressed': True},
  {'steering_pressed': True}, {'blinker_on': True}, {'active': False}, {'radar_ok': False}, {'bsd_ok': False},
  {'slot_quiet': False}, {'lines_sure': False}, {'lc_state': "preLaneChange", 'lc_dir': "left"},
])
def test_nothing_is_requested_while_a_gate_is_closed(change):
  car = Traffic(**change)
  assert car.run(8.0) == (IDLE, "NONE")
  assert car.move.text(car.now).startswith("차로 이동 대기: ")


def test_no_change_into_a_lane_that_has_just_begun_or_is_hidden():
  car = Traffic()
  car.ego.right.opened_m = 100.0
  assert car.run(8.0)[0] == IDLE and car.move.reason == "새로 생긴 차로"
  car = Traffic()
  car.ao.beside["right"].update(100.0, 25.0, [(20.0, 0.0, -3.0)], False, 0.0, 0.0, None, True)
  car.ao.side_radar_seen = False
  assert car.run(8.0)[0] == IDLE


@pytest.mark.parametrize("change,ends", [
  ({'right_bsd': True}, True), ({'right_rear_d': 20.0}, True), ({'right_cars': ((12.0, 0.0),)}, True), ({'brake_pressed': True}, True),
  ({'v_ego': 36 / 3.6}, True), ({'v_ego': 39 / 3.6}, False), ({'slot_owned': False}, True),
])
def test_a_request_is_taken_back_when_the_lane_is_no_longer_free(change, ends):
  car = Traffic()
  car.run(3.7)
  assert car.move.lane == "RIGHT"
  car.run(0.3, **change)
  assert (car.move.state == IDLE) == ends
  assert car.move.lane == ("RIGHT" if not ends else "NONE" if change.get("slot_owned") is False else "ABORT")
  if ends:
    assert car.run(1.0)[1] == "NONE"


@pytest.mark.parametrize("change", [{'right_rear_d': 20.0}, {'brake_pressed': True}])
def test_a_running_change_goes_back_before_the_line(change):
  car = Traffic().moving()
  assert car.run(0.3, **change) == (MOVING, "ABORT")
  assert car.run(0.1, lc_state="off", lc_dir="none")[0] == IDLE
  crossed = Traffic().moving()
  crossed.run(0.1, step=1)
  assert crossed.run(0.3, **change) == (MOVING, "RIGHT")


def test_the_driver_steering_against_it_ends_it_for_a_minute():
  car = Traffic().moving()
  car.run(0.05, steering_pressed=True, lc_state="off", lc_dir="none")
  assert car.move.state == IDLE and car.move.text(car.now) == "차로 이동 종료: 운전자 취소"
  assert car.run(50.0, steering_pressed=False) == (IDLE, "NONE")
  assert car.run(15.0)[1] == "RIGHT"


def test_when_a_change_is_due():
  def due(need, level, distance, atc_right=True, highway=False):
    return LaneMove.wanted(Guide(point(distance=distance), (1, 1), need), level, 25.0, highway, atc_right, 350.0)

  assert due(-1, 3, 890.0) == "left" and due(-1, 3, 910.0) is None and due(-3, 3, 1490.0) == "left"
  assert due(-1, 3, 1140.0, highway=True) == "left" and due(-1, 3, 1160.0, highway=True) is None
  assert due(-1, 2, 640.0) is None and due(1, 2, 640.0) is None       # one lane: the turn control alone
  assert due(2, 2, 640.0) == "right" and due(2, 2, 660.0) is None and due(2, 2, 340.0) is None
  assert due(2, 2, 640.0, atc_right=False) is None
  assert due(1, 3, 340.0) is None and due(1, 3, 340.0, atc_right=False) == "right"
  assert due(-1, 3, 160.0) is None                                    # too late
  assert due(0, 3, 400.0) is None and due(2, 1, 640.0) is None


# ── CarrotServ ──

class Serv(AutoOvertakeServMixin):
  def __init__(self, level):
    self.carrotCmdIndex, self.carrotCmd, self.carrotArg, self.debugText = 7, "", "", ""
    self.vehicle_navi_tbt_active = self.vehicleNaviAtcSeparateSettings = False
    self.auto_overtake_settings = self.auto_overtake_settings_vnavi = (False, 5, 5, 10, 3, 0)
    self.overtake_switched_on = False
    self.lane_guide_level = level
    self.atcType, self.xTurnInfo, self.xDistToTurn, self.nRoadLimitSpeed = "none", -1, 0, 100


class SM(dict):
  def __init__(self, d, now):
    super().__init__(d)
    self.alive, self.valid = dict.fromkeys(d, True), dict.fromkeys(d, True)
    self.recv_time = dict.fromkeys(d, now)


class Car:
  """A motorway with three lanes, we drive in the middle or at the median."""
  def __init__(self, level, lane=1):
    self.serv, self.now, self.lane = Serv(level), 100.0, lane

    def event(which):
      e = log.Event.new_message()
      return e.init(which)
    cs, cc, mv = event('carState'), event('carControl'), event('modelV2')
    cs.vEgo, cs.vCruise, cs.cruiseState.enabled, cs.tbtRearInputsAvailable = 25.0, 90, True, True
    cs.canValid, cs.tbtRightRearBlocked = True, False
    cs.leftLongDist = cs.rightLongDist = 0.0
    cc.latActive = cc.longActive = True
    mv.meta.laneChangeState, mv.meta.laneChangeDirection = 'off', 'none'
    mv.position.x, mv.position.y = [0.0, 60.0, 120.0], [0.0, 0.0, 0.0]
    rs = event('radarState')
    ahead = rs.init('leadsLeft', 1)[0]  # far ahead and faster, so the side radar is known to work
    ahead.status, ahead.dRel, ahead.vRel, ahead.radarTrackId = True, 110.0, 3.0, 40
    self.sm = SM({'carState': cs, 'carControl': cc, 'radarState': rs, 'modelV2': mv, 'liveTracks': event('liveTracks'),
                  'carrotNavi': navi()}, self.now)
    self.look()

  def look(self):
    cs, mv = self.sm['carState'], self.sm['modelV2']
    cs.leftLaneLine, cs.rightLaneLine = 20 if self.lane == 0 else 10, 11 if self.lane == 2 else 10
    mv.laneLineProbs = [0.9 if self.lane else 0.1, 0.95, 0.95, 0.1 if self.lane == 2 else 0.9]
    lines, edges = mv.init('laneLines', 4), mv.init('roadEdges', 2)
    for line, y in (*zip(lines, (-5.4, -1.8, 1.8, 5.4), strict=True), (edges[0], -1.8 - 3.6 * self.lane - 0.8), (edges[1], 1.8 + 3.6 * (2 - self.lane) + 1.5)):
      line.x, line.y = [0.0, 10.0, 20.0, 60.0], [y] * 4
    mv.roadEdgeStds = [0.2, 0.2]

  def drive(self, seconds, atc="none", message=None, **turn):
    for name, value in turn.items():
      setattr(self.serv, name, value)
    if message is not None:
      self.sm['carrotNavi'] = message
      message.laneCurrent.meta.receivedMonoTimeNanos = int(self.now * 1e9)
    for _ in range(round(seconds / DT)):
      self.now += DT
      self.sm.recv_time = dict.fromkeys(self.sm, self.now)
      self.serv.debugText, self.serv.atcType = "길", atc
      self.serv._update_auto_overtake(self.sm, self.sm['carState'], self.now, True, False, False)
    return self.serv


RIGHT_FORK = (900, [STRAIGHT, STRAIGHT | RIGHT, RIGHT], (1, 2), ())


def test_level_1_only_shows():
  car = Car(1)
  serv = car.drive(2.0, "fork right", navi(RIGHT_FORK), xTurnInfo=4, xDistToTurn=900)
  assert serv.debugText == "길 차로:현재_2/3차로_(권장_차로)"
  assert serv.atcType == "fork right" and serv.carrotCmd == ""
  assert abs(serv.lane_guide.distance - 850) < 5  # driven down between two messages
  car = Car(0)
  assert car.drive(2.0, "fork right", navi(RIGHT_FORK)).debugText == "길" and not hasattr(car.serv, "lane_guide_move")


def test_level_2_holds_a_needless_right_change_and_nothing_else():
  car = Car(2)
  serv = car.drive(22.0, "fork right", navi((1400, [STRAIGHT, RIGHT, RIGHT], (1, 2), ())), xTurnInfo=4, xDistToTurn=900)
  assert serv.atcType == "fork right prepare" and serv.carrotCmd == ""
  assert car.drive(0.9, "fork right", xDistToTurn=300).atcType == "fork right prepare"  # not at once
  assert car.drive(0.2, "fork right", xDistToTurn=300).atcType == "fork right"  # these lanes belong to a later junction
  assert car.drive(1.0, "fork right", xDistToTurn=900).atcType == "fork right prepare"
  assert car.drive(0.1, "fork left").atcType == "fork left"  # changes to the left stay with the driver
  assert car.drive(0.3, "turn right").atcType == "turn right"
  car.sm['modelV2'].meta.laneChangeState = 'laneChangeStarting'
  assert car.drive(1.0, "fork right").atcType == "fork right"  # a running change is never touched
  car.sm['modelV2'].meta.laneChangeState = 'laneChangeFinishing'
  assert car.drive(0.1, "fork right").atcType == "fork right prepare"  # but no second one follows at once
  only_last = Car(2).drive(2.0, "fork right", navi((900, [STRAIGHT, STRAIGHT, RIGHT], (2,), ())), xTurnInfo=4, xDistToTurn=900)
  assert only_last.atcType == "fork right"
  assert Car(2).drive(22.0, "fork right", navi((1400, *RIGHT_FORK[1:])), xTurnInfo=4, xDistToTurn=900).atcType == "fork right"


@pytest.mark.parametrize("level", [1, 2, 3])
def test_without_usable_lane_data_the_turn_control_stays_as_it_is(level):
  for message in (navi(), navi((900, [STRAIGHT] * 6, (5,), ()))):
    serv = Car(level).drive(4.0, "fork right", message, xTurnInfo=4, xDistToTurn=900)
    assert (serv.atcType, serv.carrotCmd) == ("fork right", "")
  car = Car(level)
  car.drive(1.0, "fork right", navi(RIGHT_FORK), xTurnInfo=4, xDistToTurn=900)
  car.sm.alive['carrotNavi'] = False
  assert car.drive(0.1, "fork right").atcType == "fork right"


def test_level_3_asks_for_one_lane_and_holds_the_left_turn_control_back():
  car = Car(3)
  message = navi((600, [LEFT, STRAIGHT, STRAIGHT], (0,), ()))
  serv = car.drive(4.0, "fork left prepare", message, xTurnInfo=3)
  assert serv.debugText.startswith("길 차로:차로_이동") and serv.carrotCmd == ""  # not yet long enough beside that lane
  serv = car.drive(4.5, "fork left", xTurnInfo=3)
  assert (serv.carrotCmd, serv.carrotArg, serv.atcType) == ("OVERTAKE", "LEFT", "fork left prepare")
  assert serv.debugText == "길 차로:차로_이동:_왼쪽"
  car.sm['carState'].leftBlindspot = True
  assert car.drive(0.1, "fork left").carrotArg == "ABORT"
  assert car.drive(1.0, "fork left").carrotArg == "NONE"
  serv.lane_guide_level = 0  # switched off in the settings
  serv = car.drive(1.0, "fork left")
  assert (serv.atcType, serv.debugText) == ("fork left", "길")


def test_the_painted_arrows_reach_the_decision():
  """Our lane only leads right, and one more lane is counted on the right: held although that lane has just begun."""
  for ours, held in ((RIGHT, True), (STRAIGHT | RIGHT, False)):
    car = Car(2)
    serv = car.drive(4.0, "fork right", navi((900, [STRAIGHT, ours, RIGHT], (1, 2), ())), xTurnInfo=4, xDistToTurn=900)
    assert serv.lane_guide.point.turns == (STRAIGHT, ours, RIGHT) and serv.lane_guide_ego.right.beside_m < 500
    assert (serv.atcType == "fork right prepare") == held


def turn_cues(car, *phases):
  """What selfdrived makes the voice and the indicator for the turn of: "turn" after anything but " prepare"."""
  last, cues = "", []
  for frames, atc, distance in phases:
    for _ in range(frames):
      now = car.drive(DT, atc, xDistToTurn=distance).atcType
      if now != last and "prepare" not in now and "prepare" not in last and "turn" in now and "turn" not in last:
        cues.append(now)
      last = now
  return cues, last


def test_the_turn_is_still_announced_after_the_turn_control_was_held():
  car = Car(2)
  car.drive(4.0, "atc right", navi((300, [STRAIGHT, RIGHT, RIGHT], (1, 2), ())), xTurnInfo=2, xDistToTurn=300)
  assert car.serv.atcType == "atc right prepare"
  assert turn_cues(car, (3, "atc right", 180), (6, "turn right", 60)) == (["turn right"], "turn right")
  assert turn_cues(Car(1), (3, "atc right", 180), (1, "turn right", 60)) == (["turn right"], "turn right")  # never held: at once


def test_too_slow_for_our_own_change_the_left_turn_control_still_asks_the_driver():
  car = Car(3)
  message = navi((400, [LEFT, STRAIGHT, STRAIGHT], (0,), ()))
  assert car.drive(2.0, "atc left", message, xTurnInfo=1, xDistToTurn=400).atcType == "atc left prepare"
  car.sm['carState'].vEgo = 38 / 3.6
  assert car.drive(0.5, "atc left").atcType == "atc left prepare"
  car.sm['carState'].vEgo = 36 / 3.6
  assert car.drive(0.5, "atc left").atcType == "atc left" and car.serv.lane_guide_wanted == "left"
  car.sm['carState'].vEgo = 39 / 3.6
  assert car.drive(0.5, "atc left").atcType == "atc left"


def test_the_left_turn_control_takes_over_where_our_change_has_not_begun_in_time():
  car = Car(3)
  car.sm['carState'].leftBlindspot = True  # ours cannot begin
  serv = car.drive(1.0, "fork left", navi((400, [LEFT, STRAIGHT, STRAIGHT], (0,), ())), xTurnInfo=3, xDistToTurn=400)
  assert serv.atcType == "fork left prepare" and serv.lane_guide.distance > 9 * 25 + 20
  serv = car.drive(6.0, "fork left")
  assert serv.atcType == "fork left" and serv.lane_guide_wanted == "left"
  car = Car(3)
  car.drive(4.0, "fork left", navi((500, [LEFT, STRAIGHT, STRAIGHT], (0,), ())), xTurnInfo=3, xDistToTurn=500)
  serv = car.drive(7.0, "fork left")  # ours has begun: it is not disturbed
  assert (serv.carrotCmd, serv.carrotArg, serv.atcType) == ("OVERTAKE", "LEFT", "fork left prepare")
  assert serv.lane_guide.distance < 9 * 25 + 20


def test_unreadable_inputs_change_nothing():
  car = Car(3)
  car.sm['modelV2'] = None
  serv = car.drive(3.0, "fork right", navi(RIGHT_FORK), xTurnInfo=4, xDistToTurn=900)
  assert (serv.atcType, serv.carrotCmd) == ("fork right", "")


@pytest.mark.parametrize("lane,count,edge,outer", [
  (0, 3, True, .9), (2, 3, True, .9), (0, 0, False, .9), (0, 3, True, .15), (0, 3, False, .1), (1, 3, True, .9),
])
def test_motorway_middle_lane_stays_put_during_long_yellow_run(lane, count, edge, outer):
  car = Car(3, 1)
  cs, mv = car.sm['carState'], car.sm['modelV2']
  cs.vehicleNaviCurrentLane, cs.vehicleNaviLaneCount = lane, count
  car.drive(5., message=navi((1200, [STRAIGHT] * 3, (1,), ())))
  cs.leftLaneLine = 20
  mv.laneLineProbs = [outer, .95, .95, .9]
  if not edge:
    mv.roadEdgeStds = [1., 1.]
  for frame in range(360):
    cs.laneLineInfoMonoTime = int(car.now * 1e9)
    s = car.drive(DT)
    assert s.lane_guide.lane == (1, 1) and s.lane_guide.need == 0, frame
    assert s.lane_guide_wanted is None and s.carrotArg not in ("RIGHT", "LEFT"), frame
  car.look()
  cs.laneLineInfoMonoTime = 0
  assert car.drive(3.).lane_guide.lane == (1, 1)


def test_yellow_with_no_prior_lane_is_ambiguous_but_median_is_still_first():
  for pos in (0, 1):
    car = Car(3, pos)
    car.sm['carState'].leftLaneLine = 20
    s = car.drive(8., message=navi((1100, [STRAIGHT] * 3, (1,), ())))
    if pos == 0:
      assert s.lane_guide.lane == (0, 0) and s.lane_guide.need == 1
    else:
      assert s.lane_guide.lane is None and s.lane_guide_wanted is None
      assert s.carrotArg not in ("LEFT", "RIGHT")
      car.look()
      assert car.drive(3.).lane_guide.lane == (1, 1)


@pytest.mark.parametrize("raw", [20, 21])
def test_sudden_median_without_crossing_does_not_send_us_right(raw):
  car = Car(3, 1)
  car.drive(3., message=navi((1350, [STRAIGHT] * 3, (1,), ())))
  car.lane = 0
  car.look()  # The road edge and colour change but there is no lane crossing.
  car.sm["carState"].leftLaneLine = raw
  for _ in range(300):
    s = car.drive(DT)
    assert s.lane_guide.need == 0 and s.lane_guide_wanted is None
    assert s.carrotArg != "RIGHT"


def test_crossing_from_middle_to_first_is_still_counted():
  car = Car(1, 1)
  car.drive(3., message=navi((1300, [STRAIGHT] * 3, (1,), ())))
  model = car.sm['modelV2']
  assert car.serv.lane_guide.lane == (1, 1)
  for left, right in [(-0.3, 3.3), (-3.3, 0.3)]:
    model.laneLines[1].y, model.laneLines[2].y = [left] * 4, [right] * 4
    car.drive(DT)
  assert car.serv.lane_guide_step == -1
  car.lane = 0
  car.look()
  assert car.drive(8.).lane_guide.lane == (0, 0)
