"""Red lamps in a tunnel: a short plan to stop does not brake, a light right behind the tunnel still does."""
from collections import defaultdict
from types import SimpleNamespace as NS

import numpy as np
import pytest

from openpilot.cereal import car as car_msg, custom
from openpilot.selfdrive.carrot import red_light_stop
from openpilot.selfdrive.carrot.carrot_functions import XState
from openpilot.selfdrive.carrot.red_light_stop import TUNNEL_FRAMES, in_tunnel
from openpilot.selfdrive.carrot.tests.test_red_light_stop import planner  # noqa: F401

T = np.linspace(0., 1., 33)


def plan(v0, v_end, x):
  return [float(t * x) for t in T], [float(v0 + t * (v_end - v0)) for t in T]


def drive(planner, kph, frames, v_end=1., x=110.):  # noqa: F811
  v = kph / 3.6
  return [planner(v_ego=v, trajectory=plan(v, v_end, x)).xState == XState.e2eStop for _ in range(frames)]


@pytest.fixture
def tunnel(monkeypatch):
  monkeypatch.setattr(red_light_stop, "in_tunnel", lambda sm: True)


@pytest.mark.parametrize("kph", [50., 70., 80., 88.])
def test_a_short_plan_to_stop_brakes_outside_but_not_in_a_tunnel(planner, monkeypatch, kph):  # noqa: F811
  drive(planner, kph, 20, v_end=kph / 3.6, x=kph / 3.6 * 10.)
  monkeypatch.setattr(red_light_stop, "in_tunnel", lambda sm: True)
  assert not any(drive(planner, kph, TUNNEL_FRAMES - 2))
  drive(planner, kph, 40, v_end=kph / 3.6, x=kph / 3.6 * 10.)
  monkeypatch.setattr(red_light_stop, "in_tunnel", lambda sm: False)
  assert any(drive(planner, kph, TUNNEL_FRAMES - 2))


def test_a_light_behind_the_tunnel_is_braked_for(planner, tunnel):  # noqa: F811
  drive(planner, 70., 20, v_end=19.4, x=194.)
  stops = drive(planner, 70., 60)
  assert TUNNEL_FRAMES <= stops.index(True) <= TUNNEL_FRAMES + 12 and all(stops[stops.index(True):])


def test_a_plan_that_only_slows_down_in_a_tunnel_never_stops(planner, tunnel):  # noqa: F811
  assert not any(drive(planner, 80., 120, v_end=9., x=150.))


def test_a_stop_that_began_before_the_tunnel_goes_on(planner, monkeypatch):  # noqa: F811
  assert drive(planner, 60., 40)[-1]
  monkeypatch.setattr(red_light_stop, "in_tunnel", lambda sm: True)
  assert all(drive(planner, 60., 20))


class Sm(dict):
  def __init__(self, tunnel=False, road="", virtual=False, alive=True):
    nav = custom.CarrotNaviState.new_message(connected=True)
    nav.vehicle.virtualGps = virtual
    super().__init__(carState=car_msg.CarState.new_message(naviTunnel=tunnel), carrotMan=NS(szPosRoadName=road), carrotNavi=nav)
    self.valid = defaultdict(lambda: True)
    self.alive = defaultdict(lambda: alive)


@pytest.mark.parametrize("sm,expected", [
  (Sm(), False), (Sm(road="중앙로"), False), (Sm(tunnel=True), True), (Sm(road="남산1호터널"), True), (Sm(road="시청지하차도"), True),
  (Sm(virtual=True), True), (Sm(road="남산1호터널", virtual=True, alive=False), False), ({}, False)])
def test_what_tells_a_tunnel(sm, expected):
  assert in_tunnel(sm) is expected


@pytest.mark.parametrize("value,expected", [(0, False), (1, True), (3, False)])
def test_the_tunnel_flag_of_the_stock_navigation(monkeypatch, value, expected):
  from opendbc.car import Bus
  from opendbc.car.hyundai.values import CAR
  from openpilot.selfdrive.carrot.tests.test_vehicle_navi_curve_junction import _make_hyundai_state, _step
  cs, parsers, packer = _make_hyundai_state(monkeypatch, CAR.HYUNDAI_IONIQ_5_PE)
  frame = packer.make_can_msg("HDA_INFO_4A3", parsers[Bus.pt].bus, {"LinkClass": 1, "TunnelExist": value})
  assert not getattr(_step(cs, parsers, 1.0), "naviTunnel", False)
  assert _step(cs, parsers, 1.1, [(Bus.pt, frame)]).naviTunnel is expected
  assert not _step(cs, parsers, 9.0).naviTunnel  # the message is gone
