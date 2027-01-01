"""The added passing speed must be felt: which setting counts, a lost command, and the acceleration to get there."""
from dataclasses import replace
from types import SimpleNamespace as NS

import pytest

from openpilot.selfdrive.carrot.auto_overtake import BOOST_TRIES
from openpilot.selfdrive.carrot.auto_overtake_accel import pass_accel
from openpilot.selfdrive.carrot.carrot_functions import CarrotPlanner
from openpilot.selfdrive.carrot.tests import test_auto_overtake as ao
from openpilot.selfdrive.carrot.tests.test_auto_overtake_serv import Serv

KPH = 1 / 3.6
ON = NS(carrotCmd="BOOST", carrotArg="10")


@pytest.mark.parametrize("common,stock,used", [(10, 0, (10, 10)), (0, 7, (7, 7)), (10, 5, (10, 5)), (0, 0, (0, 0))])
def test_a_speed_chosen_in_one_menu_counts_for_both_guidances(common, stock, used):
  serv = Serv()
  values = {"AutoOvertakeBoost": common, "VehicleNaviAtcOvertakeBoost": stock}
  serv._get_int_param = lambda name, default: values.get(name, default)
  serv._get_bool_param = lambda name, default: default
  serv.read_auto_overtake_params()
  assert (serv.auto_overtake_settings[3], serv.auto_overtake_settings_vnavi[3]) == used


def passing(**inputs):
  planner = ao.make()
  _, inp = ao.complete_change(planner, ao.start_overtake(planner), "left")
  return planner, replace(inp, lead_status=False, right_leads=((30., -3.),), **inputs)


def test_a_command_that_cruise_missed_is_repeated_until_the_set_speed_rises():
  planner, inp = passing()
  _, boosts, inp = ao.run(planner, inp, 2.5)
  assert boosts == [10, 10, 10] and planner.speed_note == "·가속대기"
  _, boosts, inp = ao.run(planner, replace(inp, v_cruise_kph=110.), 3.)
  assert boosts == [] and planner.speed_note == "·+10"
  _, boosts, _ = ao.run(planner, replace(inp, v_cruise_kph=100.), 3.)
  assert boosts == []  # lowered by the driver


def test_the_command_is_not_repeated_for_ever():
  planner, inp = passing()
  _, boosts, _ = ao.run(planner, inp, 12.)
  assert boosts == [10] * BOOST_TRIES


@pytest.mark.parametrize("change", [{"brake_pressed": True}, {"v_cruise_kph": 90.}, {"v_cruise_kph": 105.}])
def test_the_driver_ends_the_repetition(change):
  planner, inp = passing()
  _, boosts, inp = ao.run(planner, inp, .3)
  assert boosts == [10]
  _, boosts, _ = ao.run(planner, replace(inp, **change), 2.5)
  assert 10 not in boosts


def test_a_setting_of_zero_is_shown():
  planner = ao.make()
  planner.boost_kph = 0.
  assert planner.speed_note == "·+0"


@pytest.mark.parametrize("kph,limit,expected", [(80, .5, 1.1), (110, .4, .95), (140, .35, .8), (160, .35, .8), (80, 1.5, 1.5)])
def test_low_acceleration_settings_are_raised_to_the_defaults(kph, limit, expected):
  assert pass_accel(kph * KPH, limit, ON) == pytest.approx(expected)


@pytest.mark.parametrize("command", [None, NS(), NS(carrotCmd="BOOST", carrotArg="0"), NS(carrotCmd="BOOST", carrotArg=""),
                                     NS(carrotCmd="BOOST", carrotArg="-5"), NS(carrotCmd="OVERTAKE", carrotArg="RIGHT")])
def test_without_the_added_speed_nothing_changes(command):
  assert pass_accel(25., .5, command) == .5


def test_it_fades_out_behind_a_car_in_the_passing_lane():
  def limit(d, v):
    return pass_accel(25., .5, ON, NS(status=True, dRel=d, vLead=v))
  full = pass_accel(25., .5, ON)
  assert limit(100., 30.) == full and limit(45., 25.) == .5
  assert .5 < limit(70., 25.) < full
  assert limit(70., 20.) == .5  # slower: room is needed to brake
  assert pass_accel(25., .5, ON, NS(status=False, dRel=0., vLead=0.)) == full


def test_the_planner_uses_it_and_a_junction_still_limits():
  planner = object.__new__(CarrotPlanner)
  for i in range(7):
    setattr(planner, f"cruiseMaxVals{i}", .5)
  planner.myDrivingMode, planner.myHighModeFactor, planner.mySafeFactor = 3, 1., 1.
  planner.vehicle_navi_junction_accel_limited = False
  assert planner.get_carrot_accel(25.) == pytest.approx(.5)
  planner.pass_inputs = (ON, NS(status=False))
  assert planner.get_carrot_accel(25.) > 1.
  planner.vehicle_navi_junction_accel_limited = True
  assert planner.get_carrot_accel(25.) == .8
