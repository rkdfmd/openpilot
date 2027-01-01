"""lfa2: a red light noticed sooner, kept through short dropouts and braked for evenly."""
from collections import defaultdict
from types import SimpleNamespace as NS

import numpy as np
import pytest

from openpilot.cereal import car as car_msg, log
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.carrot import carrot_functions as module
from openpilot.selfdrive.carrot.carrot_functions import CarrotPlanner, TrafficState, XState
from openpilot.selfdrive.carrot.red_light_stop import CONFIRM_FRAMES, GAP_FRAMES, KNOWN_MAX, SEEN_BP, SETTLE_FRAMES, SAY_FRAMES, EvenStop, FlashWatch, RedLightWatch, beyond_plan, fast_road, \
  distance_ratio, full_distance
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.carrot.traffic_stop import TrafficStopModelLeadMatcher

LONG, GAP = SEEN_BP[1], GAP_FRAMES[1]
NO_LEAD = NS(status=False, dRel=0., vLead=0., aLeadK=0.)


def car(v_lead=16., a_lead=0., d_rel=30.):
  return NS(status=True, dRel=d_rel, vLead=v_lead, aLeadK=a_lead)


def see(watch, frames=CONFIRM_FRAMES, *, sign=False, v0=16., v_end=2., x=100., side=0., a_ego=0., lead=NO_LEAD, stopping=False):
  for _ in range(frames):
    red = watch.update(sign, v0, v_end, x, side, a_ego, lead, stopping)
  return red


def test_a_car_that_drives_on_does_not_hide_the_red_light():
  watch = RedLightWatch()
  assert not see(watch, CONFIRM_FRAMES - 1, lead=car())
  assert see(watch, 1, lead=car())
  assert watch.lead_goes_on


@pytest.mark.parametrize("lead", [car(v_lead=4.), car(a_lead=-1.), car(v_lead=3.5, d_rel=80.)])
def test_a_car_that_stops_too_keeps_the_lead_control(lead):
  watch = RedLightWatch()
  assert not see(watch, 40, lead=lead)
  assert not watch.lead_goes_on


@pytest.mark.parametrize("lead", [car(a_lead=-1.3), car(v_lead=2.9), NO_LEAD])
def test_lead_control_returns_when_the_car_brakes_or_is_gone(lead):
  watch = RedLightWatch()
  see(watch, lead=car())
  see(watch, 1, lead=lead)
  assert not watch.lead_goes_on


@pytest.mark.parametrize("change", [{'v_end': 9.}, {'x': 150.}, {'side': 6.}, {'v0': 5., 'v_end': 0., 'x': 20.}])
def test_only_a_plan_to_stop_ahead_counts(change):
  assert not see(RedLightWatch(), 40, lead=car(), **change)


@pytest.mark.parametrize("kph,expected", [(85., True), (90., True), (95., False)])
def test_red_light_above_82_kph(kph, expected):
  assert see(RedLightWatch(), v0=kph / 3.6, x=150.) is expected


@pytest.mark.parametrize("kph,x,expected", [(45., 122., False), (60., 145., True), (60., 155., False), (80., 185., True), (80., 195., False)])
def test_a_red_light_counts_as_far_as_the_plan_can_show_it(kph, x, expected):
  assert see(RedLightWatch(), v0=kph / 3.6, x=x) is expected


def test_a_stop_beyond_the_plan_is_farther_away():
  plan = lambda v, a: np.concatenate([np.full(28, 16.), v - a * (np.array(ModelConstants.T_IDXS[28:]) - 10.)])
  assert beyond_plan(plan(8., 2.)) == pytest.approx(16.)
  assert beyond_plan(plan(16., 1.)) == 40.
  assert beyond_plan(plan(8., 0.5)) == 0. and beyond_plan(plan(0., 2.)) == 0.


def test_distance_is_shortened_less_far_away_and_can_be_restored():
  short = [x * distance_ratio(x, 0.76) for x in range(0, 230)]
  assert short[50] == pytest.approx(38.) and short[120] == pytest.approx(91.2) and short[190] > 170.
  assert all(b > a for a, b in zip(short, short[1:]))
  assert all(full_distance(d, 0.76) == pytest.approx(x, rel=.02) for x, d in enumerate(short) if x > 50)


def test_present_braking_that_the_model_continues_is_no_red_light():
  assert not see(RedLightWatch(), 40, a_ego=-1.4, x=16. ** 2 / 2.8)
  assert see(RedLightWatch(), a_ego=-1.4, x=16. ** 2 / 4.)


def test_own_braking_does_not_end_the_stop():
  assert see(RedLightWatch(), a_ego=-1.4, x=16. ** 2 / 2.8, stopping=True, lead=car())


def test_the_stop_goes_on_at_low_speed_while_the_other_car_is_still_near():
  assert see(RedLightWatch(), v0=4., v_end=1., x=15., stopping=True, lead=car(d_rel=16.))
  assert not see(RedLightWatch(), v0=4., v_end=1., x=15., lead=car(d_rel=16.))


def test_answer_of_the_original_check_is_kept():
  assert RedLightWatch().update(True, 10., 8., 30., 0., 0., NO_LEAD) is True


def seen(frames):
  watch = RedLightWatch()
  assert not any(watch.hold(True, True) for _ in range(frames))
  return watch


def test_hold_bridges_a_short_loss_only():
  watch = seen(LONG)
  assert all(watch.hold(True, False) for _ in range(GAP))
  assert not watch.hold(True, False)       # the light turned green


def test_a_short_false_plan_is_not_held():
  assert not seen(18).hold(True, False)    # 0.9 s
  watch = seen(22)                         # 1.1 s: only a part of the gap
  assert 0 < sum(watch.hold(True, False) for _ in range(GAP)) < GAP


def test_hold_lasts_until_the_distance_has_settled():
  watch = seen(LONG)
  assert watch.hold(True, False)
  answers = [watch.hold(True, True) for _ in range(SETTLE_FRAMES + 1)]
  assert answers[:SETTLE_FRAMES - 1] == [True] * (SETTLE_FRAMES - 1) and not answers[-1]


@pytest.mark.parametrize("away,resumes", [(5, True), (KNOWN_MAX, False)])
def test_a_light_that_comes_back_soon_continues_the_stop(away, resumes):
  watch = seen(KNOWN_MAX)
  for _ in range(GAP + 1):
    watch.hold(True, False)
  assert not any(watch.hold(False, False) for _ in range(away))  # the stop was released
  assert watch.hold(True, True) == watch.resumed == resumes
  watch.hold(True, True)
  assert not watch.resumed                 # the distance is taken over once


def test_a_lost_stop_is_not_held_later():
  watch = seen(18)
  assert not watch.hold(True, False)       # released, so there is no distance left
  assert not any(watch.hold(True, True) for _ in range(40))


@pytest.mark.parametrize("frames,stopping", [(18, True), (40, False)])
def test_no_hold_without_a_confirmed_stop(frames, stopping):
  assert not seen(frames).hold(stopping, False)


def test_even_stop_does_not_brake_harder_without_the_light():
  even = EvenStop()
  for _ in range(5):
    before = even.apply(0., -.2, 16., 60.)
  assert before < -.2 and even.apply(0., -.2, 16., 60., lost=True) == before
  assert EvenStop().apply(0., -.2, 16., 60., lost=True) == 0.


@pytest.mark.parametrize("target", [1., 0., -1., -3.5])
def test_even_stop_only_adds_braking(target):
  even = EvenStop()
  for distance in np.arange(110., 5., -1.):
    assert even.apply(target, -.2, 14., distance) <= target


def test_even_stop_begins_at_once_and_smoothly():
  even, last, v, x, answers = EvenStop(), 0., 16.7, 115., []
  while x > 20.:
    a = even.apply(0., last, v, x)
    assert a >= last - 2. * DT_MDL - 1e-6
    x, v, last = x - v * DT_MDL, v + a * DT_MDL, a
    answers.append(a)
  assert answers[20] < -.9
  assert min(answers) > -1.7


def test_even_stop_leaves_a_far_stop_and_the_last_meters():
  assert EvenStop().apply(.3, 0., 10., 120.) == .3
  assert EvenStop().apply(.3, 0., 8., 14.) == .3
  assert EvenStop().apply(.3, 0., 8., float('nan')) == .3


STOP_PLAN = np.interp(np.arange(33), [0, 24, 32], [16., 0., 0.])
GO_PLAN = np.full(33, 16.)


def flash(watch, lit, dark, times, plan=STOP_PLAN):
  """Return for each lit time whether a stop was accepted in it."""
  taken = []
  for _ in range(times):
    taken.append(any([not watch.update(True, plan) for _ in range(lit)]))
    for _ in range(dark):
      watch.update(False, GO_PLAN)
  return taken


@pytest.mark.parametrize("lit,dark", [(10, 10), (14, 6), (14, 14), (20, 8), (20, 20)])
def test_a_flashing_light_is_ignored_after_two_flashes(lit, dark):
  assert not any(flash(FlashWatch(), lit, dark, 12)[2:])


def test_a_flashing_light_that_stays_on_is_a_red_light():
  watch = FlashWatch()
  flash(watch, 10, 10, 6)
  assert [watch.update(True, STOP_PLAN) for _ in range(40)].index(False) < 30


def test_a_steady_light_that_gets_lost_later_stays_a_red_light():
  watch = FlashWatch()
  assert flash(watch, 40, 10, 1) == [True]
  assert all(flash(watch, 10, 10, 6))


@pytest.mark.parametrize("dropouts", [((9, 5), (18, 3), (7, 6), (20, 4), (12, 2)), ((22, 7), (26, 9), (10, 5), (23, 6), (8, 12), (18, 10))])
def test_uneven_dropouts_are_no_flashing(dropouts):
  watch = FlashWatch()
  for lit, dark in dropouts:
    assert not any(watch.update(True, STOP_PLAN) for _ in range(lit))
    for _ in range(dark):
      watch.update(False, GO_PLAN)


@pytest.mark.parametrize("end,ignored", [([9., 8.], False), ([8., 8.], True), ([7., 9.], True), ([2., 2.], False)])
def test_a_plan_that_only_slows_down_is_no_stop(end, ignored):
  watch = FlashWatch()
  plan = np.interp(np.arange(33), [0, 28, 32], [16., *end])
  assert [watch.update(True, plan) for _ in range(20)][-1] is ignored


def test_the_stop_is_announced_once_and_only_when_certain():
  watch = RedLightWatch()
  said = []
  for _ in range(SAY_FRAMES + 30):
    watch.hold(True, True)
    said.append(watch.say_stop(True, True))
  assert said.index(True) == SAY_FRAMES - 1 and sum(said) == 1
  watch.hold(False, False)
  assert not watch.say_stop(False, False) and not watch.said


class Messages(dict):
  def __init__(self, **messages):
    super().__init__(**messages)
    self.seen = self.valid = self.alive = defaultdict(bool)
    self.logMonoTime = self.recv_time = defaultdict(int)

  def all_checks(self, *_args, **_kwargs):
    return True


@pytest.fixture
def planner(monkeypatch):
  values = {'MyDrivingMode': 3, 'TrafficLightDetectMode': 2}
  monkeypatch.setattr(module, 'Params', lambda: NS(get_int=lambda key: values.get(key, 0), get_float=lambda key: 100., get_bool=lambda key: False))
  monkeypatch.setattr(module, 'get_carrot_man', lambda sm: None)
  carrot = CarrotPlanner()
  carrot._traffic_stop_model_lead_matcher = TrafficStopModelLeadMatcher()

  def step(lead=NO_LEAD, red=True, v_ego=16.7, distance=100., trajectory=None, active=True, sound="none"):
    end = (2., distance) if red else (16.7, 167.)
    times = np.linspace(0., 1., 33)
    cs = car_msg.CarState.new_message(vEgo=v_ego, vEgoCluster=v_ego, vCluRatio=1.)
    model = log.ModelDataV2.new_message()
    model.position.x = [float(t * end[1]) for t in times]
    model.position.y = [0.] * 33
    model.velocity.x = [float(v_ego + t * (end[0] - v_ego)) for t in times]
    if trajectory is not None:
      model.position.x, model.velocity.x = trajectory
    model.meta.desireState = [1.] + [0.] * 7
    radar = log.RadarState.new_message()
    if lead.status:
      radar.leadOne = {'status': True, 'radar': True, 'radarTrackId': 1, 'dRel': lead.dRel, 'vLead': lead.vLead, 'aLeadK': lead.aLeadK}
    carrot.update(Messages(carState=cs, modelV2=model, radarState=radar, selfdriveState=log.SelfdriveState.new_message(active=active, alertSound=sound),
                           carControl=car_msg.CarControl.new_message()), 60., 'acc')
    return carrot
  return step


def test_planner_stops_behind_a_car_that_drives_through(planner):
  for _ in range(20):
    carrot = planner(car())
  assert carrot.xState == XState.e2eStop and carrot.stop_dist < 110.


def test_planner_follows_a_car_that_brakes_for_the_same_light(planner):
  for _ in range(20):
    carrot = planner(car())
  assert carrot.xState == XState.e2eStop
  carrot = planner(car(v_lead=12., a_lead=-1.5))
  assert carrot.xState == XState.lead and carrot.stop_dist >= 1000.


def test_planner_keeps_braking_through_a_dropout_and_leaves_on_green(planner):
  for _ in range(LONG + 6):
    carrot = planner()
  distance = carrot.stop_dist
  for _ in range(6):
    carrot = planner(red=False)
    assert carrot.xState == XState.e2eStop and carrot.stop_dist < distance + 1.
  for _ in range(10):
    carrot = planner()
    assert carrot.stop_dist < distance + 1.
  for _ in range(20):
    carrot = planner(red=False)
  assert carrot.xState == XState.e2eCruise and carrot.trafficState == TrafficState.green


def test_planner_takes_up_the_stop_again_when_the_light_comes_back(planner):
  for _ in range(KNOWN_MAX):
    carrot = planner()
  distance = carrot.stop_dist
  for _ in range(14):
    carrot = planner(red=False)
  assert carrot.xState == XState.e2eCruise
  for _ in range(6):
    carrot = planner()
  assert carrot.xState == XState.e2eStop and carrot.stop_dist < distance + 1.


@pytest.mark.parametrize("kph", [60, 80, 90, 92])
def test_recovered_stop_distance_across_far_range(kph):
  ratio = 1. - .003 * kph
  for distance in (49., 50., 119., 120., 135., 150., 160., 170., 200.):
    shortened = distance * distance_ratio(distance, ratio)
    assert full_distance(shortened, ratio) == pytest.approx(distance, abs=.01)


@pytest.mark.parametrize("limit, kph, app, expected", [(110, 85, 2, True), (100, 61, 1, True), (80, 85, 2, False), (110, 50, 2, False), (110, 85, 0, False)])
def test_no_traffic_lights_on_a_motorway_without_a_road_class(limit, kph, app, expected):
  class SM(dict):
    alive = valid = {"carrotMan": True}
  sm = SM(carrotMan=NS(activeCarrot=app, nRoadLimitSpeed=limit), carState=NS(vEgo=kph / 3.6))
  assert fast_road(sm) is expected
  sm.valid = {"carrotMan": False}
  assert not fast_road(sm) and not fast_road({})


def test_motorway_break_requires_new_confirmation(planner, monkeypatch):
  from openpilot.selfdrive.carrot import signal_road_policy
  for _ in range(40):
    before = planner(car())
  assert before.red_light.lead_goes_on
  monkeypatch.setattr(signal_road_policy, 'signal_detection_suspended', lambda sm: True)
  for _ in range(80):
    planner(red=False)
  monkeypatch.setattr(signal_road_policy, 'signal_detection_suspended', lambda sm: False)
  after = planner(car())
  assert after.xState == XState.lead
  assert not after.red_light.lead_goes_on
  assert after.red_light.frames == 1
  for _ in range(CONFIRM_FRAMES - 1):
    after = planner(car())
  assert after.xState == XState.e2eStop


def test_distance_filter_uses_current_plan_extension(planner):
  for _ in range(12):
    carrot = planner(v_ego=24., distance=151.)
  assert carrot.xState == XState.e2eStop and carrot.red_light.beyond > 0.
  samples = []
  carrot.update_stop_dist = lambda d: samples.append(d) or d
  planner(red=False)
  assert samples == pytest.approx([167. * 31 / 32], abs=.001)


@pytest.mark.parametrize("lead", [NO_LEAD, car(), car(d_rel=135.)])
def test_confirmed_stop_notice_does_not_wait_for_through_traffic(planner, lead):
  for _ in range(60):
    p = planner(lead)
    if module.EventName.trafficStopping in p.events.names:
      break
  assert p.xState == XState.e2eStop and module.EventName.trafficStopping in p.events.names
  assert module.EventName.trafficStopping not in planner(lead, sound="stopping").events.names
  assert not any(module.EventName.trafficStopping in planner().events.names for _ in range(40))


def test_notice_is_independent_of_an_unrelated_cooldown(planner, monkeypatch):
  monkeypatch.setattr(module, "time", NS(time=lambda: 100., monotonic=lambda: 100.))
  p = planner()
  p.last_event_time = 99.
  assert any(module.EventName.trafficStopping in planner().events.names for _ in range(26))


@pytest.mark.parametrize("blocked", [dict(active=False), dict(sound="warningImmediate")])
def test_notice_not_consumed_while_warning_cannot_play(planner, blocked):
  for _ in range(40):
    assert module.EventName.trafficStopping not in planner(**blocked).events.names
  assert module.EventName.trafficStopping in planner().events.names


def test_braking_lead_does_not_announce_a_light(planner):
  for _ in range(60):
    p = planner(car(v_lead=4., a_lead=-1.5))
    assert p.xState == XState.lead and module.EventName.trafficStopping not in p.events.names


def test_repeat_stop_still_has_its_own_cooldown(planner, monkeypatch):
  clock = NS(now=100.)
  monkeypatch.setattr(module, "time", NS(time=lambda: clock.now, monotonic=lambda: clock.now))
  assert any(module.EventName.trafficStopping in planner().events.names for _ in range(30))
  for _ in range(40):
    planner(red=False)
  clock.now += 4.
  for _ in range(35):
    assert module.EventName.trafficStopping not in planner().events.names
  clock.now += 1.1
  assert module.EventName.trafficStopping in planner().events.names


def test_stop_event_delivery_window_is_bounded(planner):
  frames = [i for i in range(90) if module.EventName.trafficStopping in planner().events.names]
  assert frames == list(range(frames[0], frames[0] + 3))


@pytest.mark.parametrize('speed', [40., 60., 75., 80., 85., 90., 91.])
@pytest.mark.parametrize('frames', [1, 3, 5, 8, 10])
def test_confirmed_stop_survives_a_short_go_plan(planner, speed, frames):
  def step(red):
    return planner(red=red, v_ego=speed / 3.6, distance=speed * 1.7)
  for _ in range(55):
    p = step(True)
  assert p.xState == XState.e2eStop
  distance = p.stop_dist
  for _ in range(frames):
    p = step(False)
    assert p.xState == XState.e2eStop and p.stop_dist <= distance + 1.
  for _ in range(8):
    assert step(True).xState == XState.e2eStop
  for _ in range(35):
    p = step(False)
  assert p.xState == XState.e2eCruise


@pytest.mark.parametrize("kph,expected", [(91.99, True), (92., False), (92.01, False)])
def test_far_stop_speed_boundary_in_model_message(planner, kph, expected):
  for _ in range(30):
    p = planner(v_ego=kph / 3.6, distance=185.)
  assert (p.xState == XState.e2eStop) == expected


@pytest.mark.parametrize("kph,distance", [(60., 140.), (80., 180.), (90., 200.)])
def test_early_stop_precedes_notice(planner, kph, distance):
  def step():
    return planner(v_ego=kph / 3.6, distance=distance)

  for _ in range(CONFIRM_FRAMES - 1):
    assert step().xState != XState.e2eStop
  p = step()
  assert p.xState == XState.e2eStop
  assert module.EventName.trafficStopping not in p.events.names
  for _ in range(SAY_FRAMES - 1):
    assert module.EventName.trafficStopping not in step().events.names
  assert module.EventName.trafficStopping in step().events.names


def test_muted_stop_cancelled_before_warning_clears(planner):
  for _ in range(38):
    planner(car(), sound="warningImmediate")
  for _ in range(25):
    planner(car(), red=False, sound="warningImmediate")
  for _ in range(10):
    assert module.EventName.trafficStopping not in planner(red=False).events.names


def crossing_plan(speed, end_speed, duration):
  times = np.array(ModelConstants.T_IDXS)
  t = np.minimum(times, duration)
  a = (end_speed - speed) / duration
  return (speed * t + .5 * a * t**2 + end_speed * (times - t)).tolist(), (speed + a * t).tolist()


@pytest.mark.parametrize('kph', [25., 40., 60., 80.])
@pytest.mark.parametrize('lit,dark', [(8, 8), (10, 10), (14, 6), (20, 8)])
@pytest.mark.parametrize('roll_ratio', [1., .8])
def test_flash_cannot_reenter_on_dark_frames(planner, kph, lit, dark, roll_ratio):
  speed = kph / 3.6
  stop = crossing_plan(speed, 0., 6.)
  through = crossing_plan(speed, speed * roll_ratio, 4.)
  for _ in range(30):
    planner(v_ego=speed, trajectory=through)
  for cycle in range(5):
    for plan in [stop] * lit + [through] * dark:
      p = planner(v_ego=speed, trajectory=plan)
      if cycle >= 2:
        assert p.red_light.flash.flashing
        assert p.trafficState != TrafficState.red
        assert module.EventName.trafficStopping not in p.events.names
        if not p.red_light.holding:
          assert p.stop_dist >= 300.
  for _ in range(45):
    p = planner(v_ego=speed, trajectory=stop)
  assert p.xState == XState.e2eStop and p.stop_dist < 300.


@pytest.mark.parametrize('kph', [25., 30., 40., 50., 60., 80.])
def test_slowing_to_cross_does_not_trigger_on_recovery(planner, kph):
  v = kph / 3.6
  through = crossing_plan(v, v, 4.)
  slow = crossing_plan(v, max(3.6, v * .4), 6.)
  for plan in [through] * 30 + ([slow] * 10 + [through] * 10) * 5:
    p = planner(v_ego=v, trajectory=plan)
    assert p.xState != XState.e2eStop and p.stop_dist >= 300.


def test_hold_and_stronger_braking_survive_a_through_frame():
  watch, even = seen(LONG), EvenStop()
  before = even.apply(0., -.3, 16., 60.)
  watch.update(False, 16., 16., 160., 0., 0., NO_LEAD, stopping=True, v_plan=GO_PLAN)
  assert watch.through_plan and watch.hold(True, False)
  assert even.apply(0., -.3, 16., 55., lost=watch.through_plan) == before
  assert even.apply(-3.5, -.3, 16., 55., lost=watch.through_plan) == -3.5
  assert not watch.say_stop(True, True)
  watch.update(True, 16., 0., 60., 0., 0., NO_LEAD, stopping=True, v_plan=STOP_PLAN)
  assert not watch.through_plan and watch.say_stop(True, True)


def test_single_through_prediction_does_not_cancel_active_stop():
  watch = RedLightWatch()
  assert watch.update(True, 16., 1., 65., 0., 0., NO_LEAD, stopping=True, v_plan=GO_PLAN)
  assert watch.through_plan
  assert not watch.update(True, 16., 1., 65., 0., 0., NO_LEAD, stopping=False, v_plan=GO_PLAN)


def test_both_sentences_with_a_car_ahead(planner, monkeypatch):
  clock = NS(now=100.)
  monkeypatch.setattr(module, "time", NS(time=lambda: clock.now, monotonic=lambda: clock.now))
  heard = []

  def drive(seconds, **kw):
    for _ in range(int(seconds / .05)):
      clock.now += .05
      p = planner(**kw)
      heard.extend(n for n in p.events.names if n in (module.EventName.trafficStopping, module.EventName.trafficSignGreen))
    return p
  standing = car(d_rel=25., v_lead=0., a_lead=0.)
  drive(3., lead=car(d_rel=40., v_lead=14.), red=False, v_ego=14.)
  p = drive(2., lead=standing, distance=20., v_ego=7., trajectory=([float(x) for x in np.linspace(0., 20., 33)], [float(v) for v in np.linspace(7., 0., 33)]))
  assert p.xState == XState.lead and heard and set(heard) == {module.EventName.trafficStopping}
  heard.clear()
  drive(6., lead=car(d_rel=5., v_lead=0., a_lead=0.), distance=1., v_ego=0.)
  assert not heard
  drive(2., lead=car(d_rel=7., v_lead=3., a_lead=1.), red=False, v_ego=1.5)
  assert set(heard) == {module.EventName.trafficSignGreen} and len(heard) <= 3
