from dataclasses import replace
from types import SimpleNamespace as NS

import pytest

from openpilot.cereal import log
from openpilot.selfdrive.carrot.tests import test_auto_overtake as ao
from openpilot.selfdrive.carrot.tests import test_auto_overtake_serv as serv
from openpilot.selfdrive.controls.tests.test_desire_helper_auto_overtake import TestDesireHelperAutoOvertake as Harness, make_car_state


HAZARDS = [
  {'rear_d': 3.2}, {'front_d': 4.}, {'rear_d': float('nan')}, {'front_d': float('inf')},
  {'leads': ((-2., 0.),)}, {'leads': ((0., 4.),)}, {'near': ((-5., 0.),)}, {'near': ((.05, 1.),)}, {'bsd': True},
]


def fault(side, values):
  return {side + '_' + key: value for key, value in values.items()}


@pytest.mark.parametrize('hazard', HAZARDS)
@pytest.mark.parametrize('phase', ['idle', 'signalling', 'first', 'moving'])
def test_side_car_blocks_pass_through_first_moving_frame(phase, hazard):
  planner = ao.make()
  if phase == 'idle':
    out, _, _ = ao.run(planner, ao.eligible(**fault('left', hazard)), 6.)
    assert out.lane == 'NONE'
    return
  inp = replace(ao.start_overtake(planner), lc_state=ao.LC_PRE if phase == 'signalling' else ao.LC_STARTING, lc_dir='left')
  if phase == 'moving':
    _, _, inp = ao.run(planner, inp, .3)
  out, boosts, _ = ao.run(planner, replace(inp, **fault('left', hazard)), ao.DT)
  assert out.lane == 'ABORT' and not boosts


@pytest.mark.parametrize('hazard', HAZARDS + [{'cars': ((-1., 0.),)}])
@pytest.mark.parametrize('emergency', [False, True])
def test_return_never_uses_occupied_lane(hazard, emergency):
  planner, inp = ao.passing_with_lines()
  inp = replace(inp, right_leads=(), lead_status=emergency, lead_v=-20. if emergency else 0., lead_d=50.)
  inp = replace(inp, **fault('right', hazard))
  for _ in range(200):
    out, _, inp = ao.run(planner, inp, ao.DT)
    assert out.lane not in ('RIGHT', 'RIGHT_NOW')


@pytest.mark.parametrize('bad', ['radar_ok', 'bsd_ok'])
@pytest.mark.parametrize('raised', [True, False])
def test_sensor_failure_inhibits_or_restores_boost(bad, raised):
  planner = ao.make()
  _, inp = ao.complete_change(planner, ao.start_overtake(planner), 'left')
  inp = replace(inp, lead_status=False, right_leads=((30., -3.),))
  if raised:
    inp = ao.boost(planner, inp)
  _, boosts, inp = ao.run(planner, replace(inp, **{bad: False}), 1.4)
  assert boosts == ([0] if raised else [])
  _, boosts, _ = ao.run_cruise(planner, replace(inp, **{bad: True}, v_cruise_kph=100.), 3.)
  assert boosts == [10]  # and again once the sensors are back


@pytest.mark.parametrize('bad', ['radar_ok', 'bsd_ok'])
def test_a_few_bad_frames_keep_the_boost(bad):
  planner = ao.make()
  _, inp = ao.complete_change(planner, ao.start_overtake(planner), 'left')
  inp = ao.boost(planner, replace(inp, lead_status=False, right_leads=((30., -3.),)))
  for _ in range(5):
    _, boosts, inp = ao.run(planner, replace(inp, **{bad: False}), .4)
    assert boosts == []
    _, boosts, inp = ao.run(planner, replace(inp, **{bad: True}), .4)
    assert boosts == []


@pytest.mark.parametrize('at_start', [True, False])
def test_boost_comes_back_behind_a_camera_zone(at_start):
  planner = ao.make()
  _, inp = ao.complete_change(planner, ao.start_overtake(planner), 'left')
  inp = replace(inp, lead_status=False, right_leads=((30., -3.),))
  if not at_start:
    inp = ao.boost(planner, inp)
  _, boosts, inp = ao.run(planner, replace(inp, enforcement=True), 3.)
  assert boosts == ([] if at_start else [0]) and planner.speed_note == '·단속구간'
  _, boosts, _ = ao.run_cruise(planner, replace(inp, enforcement=False, v_cruise_kph=100.), 3.)
  assert boosts == [10]


@pytest.mark.parametrize('command', ['LEFT', 'RIGHT', 'RIGHT_NOW'])
@pytest.mark.parametrize('phase', ['start', 'moving'])
@pytest.mark.parametrize('issue', ['bsd', 'oem', 'front', 'rear', 'primary', 'secondary', 'fault', 'can', 'brake', 'unavailable', 'blocked'])
def test_last_gate(command, phase, issue):
  h = Harness()
  h.setup_method()
  h.helper.right.__dict__.update({k: v for k, v in h.helper.left.__dict__.items() if k != 'name'})
  h.carrot_man.carrotArg = command
  side = 'left' if command == 'LEFT' else 'right'
  car, radar = make_car_state(), log.RadarState.new_message()
  lines = [NS(y=[v]) for v in (-5.4, -1.7, 1.7, 5.4)]
  def step():
    h.helper.update(car, NS(laneLines=lines), True, .1, h.carrot_man, radar, atc_valid=True)
    return h.helper.lane_change_state
  assert step() == log.LaneChangeState.preLaneChange
  if phase == 'moving':
    assert step() == log.LaneChangeState.laneChangeStarting
  if issue in ('bsd', 'oem', 'front', 'rear'):
    name, value = {'bsd': ('Blindspot', True), 'oem': ('BlindspotOem', True), 'front': ('LongDist', 2.),
                   'rear': ('RearLongDist', 3.2)}[issue]
    setattr(car, side + name, value)
  elif issue in ('primary', 'secondary'):
    lead = getattr(radar, 'lead' + side.title()) if issue == 'primary' else radar.init('leads' + side.title(), 1)[0]
    lead.status, lead.dRel, lead.vRel = True, -2., 0.
  elif issue == 'fault':
    radar.radarErrors.radarFault = True
  elif issue == 'blocked':
    car.stockSccLeadUnavailable = True
  elif issue == 'can':
    car.canValid = False
  elif issue == 'brake':
    car.brakePressed = True
  else:
    car.tbtRearInputsAvailable = False
  assert step() not in (log.LaneChangeState.laneChangeStarting, log.LaneChangeState.laneChangeFinishing)


@pytest.mark.parametrize('side', ['left', 'right'])
def test_raw_track_behind_front_bumper_is_not_dropped(side):
  cs, sm, _, _ = serv.make_inputs()
  serv.add_tracks(sm, [(-3., 3.5 if side == 'left' else -3.5, 90., 'corner235')])
  app = serv.Serv()
  app._init_auto_overtake()
  inp = app._overtake_input(sm, cs, 100., True, False, False)
  assert any(d == -3. for d, _ in getattr(inp, side + '_near'))


@pytest.mark.parametrize('source', ['carState', 'carControl', 'radarState', 'liveTracks', 'modelV2'])
@pytest.mark.parametrize('age', [-1., .36, 1.])
def test_old_or_future_input_invalidates_radar(source, age):
  cs, sm, _, _ = serv.make_inputs()
  sm.recv_time[source] = 100. - age
  app = serv.Serv()
  app._init_auto_overtake()
  assert not app._overtake_input(sm, cs, 100., True, False, False).radar_ok


def test_hidden_car_blocks_expedited_return():
  planner, inp = ao.passing_with_lines()
  inp = replace(inp, lead_status=True, lead_v=-20., lead_d=50., right_leads=())
  out, _, _ = ao.run(planner, inp, .6)
  assert planner.beside['right'].hidden and out.lane == 'NONE'


@pytest.mark.parametrize('hazard', HAZARDS)
@pytest.mark.parametrize('moving', [False, True])
def test_right_first_rechecks_target(hazard, moving):
  from openpilot.selfdrive.carrot.tests import test_auto_overtake_right as right
  planner = right.make()
  out, _, inp = right.run(planner, replace(right.drive(planner), **right.SLOW_LEAD), 5.2)
  assert out.lane == 'RIGHT'
  inp = replace(inp, lc_state=ao.LC_STARTING if moving else ao.LC_PRE, lc_dir='right')
  out, boosts, _ = ao.run(planner, replace(inp, **fault('right', hazard)), ao.DT)
  assert out.lane == 'ABORT' and not boosts


def test_late_completion_after_veto_does_not_enable_passing_speed():
  planner = ao.make()
  inp = replace(ao.start_overtake(planner), lc_state=ao.LC_STARTING, lc_dir="left", left_bsd=True)
  out, _, inp = ao.run(planner, inp, ao.DT)
  assert out.lane == "ABORT"
  _, _, inp = ao.run(planner, replace(inp, left_bsd=False, lc_state=ao.LC_FINISHING), .1)
  _, boosts, _ = ao.run(planner, replace(inp, lc_state=ao.LC_OFF, lc_dir="none", lead_status=False, right_leads=((30., -3.),)), 1.)
  assert not boosts


@pytest.mark.parametrize('hazard', [{'right_bsd': True}, {'right_rear_d': 3.2}, {'radar_ok': False}])
def test_cancelled_return_reserves_slot_for_abort_then_retries_restore(hazard):
  planner = ao.make()
  _, inp = ao.complete_change(planner, ao.start_overtake(planner), 'left')
  inp = ao.boost(planner, replace(inp, lead_status=False, right_leads=((30., -3.),)))
  _, inp = ao.fall_back(planner, inp)
  out, _, inp = ao.run(planner, inp, 3.2)
  assert out.lane == 'RIGHT'
  out, boosts, inp = ao.run(planner, replace(inp, lc_state=ao.LC_PRE, lc_dir='right', **hazard), ao.DT)
  assert out.lane == 'ABORT' and not boosts
  out, boosts, _ = ao.run(planner, replace(inp, lc_state=ao.LC_OFF, lc_dir='none'), 1.5)
  assert out.lane == 'NONE' and boosts == [0]


def test_confirmed_radar_block_reaches_overtake_planner():
  cs, sm, _, _ = serv.make_inputs()
  app = serv.Serv()
  app._init_auto_overtake()
  assert app._overtake_input(sm, cs, 100., True, False, False).radar_ok
  cs.stockSccLeadUnavailable = True
  assert not app._overtake_input(sm, cs, 100., True, False, False).radar_ok


@pytest.mark.parametrize("seconds", [0., .25, .6])
def test_return_aborted_if_lane_end_detected_before_crossing(seconds):
  planner, inp = ao.passing_with_lines()
  out, _, inp = ao.run(planner, replace(inp, right_leads=(), lane=1), 9.)
  assert out.lane == "RIGHT"
  inp = replace(inp, lc_state=ao.LC_STARTING, lc_dir="right")
  if seconds:
    _, _, inp = ao.run(planner, inp, seconds)
  out, _, _ = ao.run(planner, replace(inp, home_end_m=80.), ao.DT)
  assert out.lane == "ABORT"
