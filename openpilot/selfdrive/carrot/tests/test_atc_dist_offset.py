"""lfa2 ATC distance offset: slowing and lane changes use all of it, turn steering and guidance at most 30 m."""
from types import SimpleNamespace

import pytest

pytest.importorskip("numpy")
from openpilot.selfdrive.carrot.carrot_serv import ATC_DIST_OFFSET_MAX_M, ATC_STEER_OFFSET_MAX_M, CarrotServ


def make(offset, *, stock=False):
  serv = object.__new__(CarrotServ)
  serv.__dict__.update(
    vehicle_navi_tbt_active=stock, vehicleNaviAtcSeparateSettings=stock,
    autoTurnDistOffset=0 if stock else offset, vehicleNaviAtcDistOffset=offset if stock else 0,
    autoTurnControlSpeedTurn=20, autoTurnControlTurnEnd=6, vehicleNaviAtcTurnSpeed=20, vehicleNaviAtcTurnEnd=6,
    autoTurnMapChange=0, vehicleNaviAtcMapChange=0, nRoadLimitSpeed=50, nTBTNextRoadWidth=10,
    atc_activate_count=0, atc_paused=False, autoNaviSpeedDecelRate=0.8)
  return serv


SM = {"carState": SimpleNamespace(steeringPressed=False, steeringTorque=0.0)}


def stage(serv, dist, turn=1):
  return serv.update_auto_turn(50, SM, turn, dist)[:2]


def test_full_offset_moves_slowing_and_lane_change_earlier():
  base, far = make(0), make(100)
  assert stage(base, 290)[1] == "turn left prepare" and stage(far, 290)[1] == "atc left"
  assert stage(far, 290, 4)[1] == "fork right" and stage(base, 290, 4)[1] == "fork right prepare"
  assert stage(far, 200)[0] == pytest.approx(stage(base, 100)[0])


@pytest.mark.parametrize("offset", [30, 60, 100])
def test_turn_steering_never_starts_more_than_thirty_metres_early(offset):
  serv = make(offset)
  assert stage(make(0), 61)[1] == "atc left" and stage(make(0), 60)[1] == "turn left"
  assert stage(serv, 91)[1] == "atc left"
  assert stage(serv, 90)[1] == "turn left"


@pytest.mark.parametrize("stock", [False, True])
def test_published_distance_uses_the_steering_limit(stock):
  assert (ATC_DIST_OFFSET_MAX_M, ATC_STEER_OFFSET_MAX_M) == (100, 30)
  assert make(100, stock=stock)._atc_offset_dist(200, 1) == 100
  assert make(100, stock=stock)._atc_offset_dist(200, 1, ATC_STEER_OFFSET_MAX_M) == 170
  assert make(20, stock=stock)._atc_offset_dist(200, 1, ATC_STEER_OFFSET_MAX_M) == 180
  assert make(100, stock=stock)._atc_offset_dist(200, -1) == 200
