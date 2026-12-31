from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.cereal import car, log
from openpilot.selfdrive.carrot.tests.test_red_light_stop import NO_LEAD, car as through_car, planner  # noqa: F401
from openpilot.selfdrive.ui import soundd
from openpilot.selfdrive.selfdrived.events import Events, EventName, ET
from openpilot.selfdrive.selfdrived.alertmanager import AlertManager
from openpilot.system.ui.lib.multilang import Multilang


def test_stopping_notice_survives_event_transport(monkeypatch):
  ko = Multilang()
  ko._language = "ko"
  ko.setup()
  monkeypatch.setattr('openpilot.selfdrive.selfdrived.events.tr', ko.tr)
  planner, receiver = Events(), Events()
  planner.add(EventName.trafficStopping)
  plan = log.LongitudinalPlan.new_message()
  plan.events = planner.to_msg()
  receiver.add_from_msg(plan.events)
  manager = AlertManager()
  manager.add_many(0, receiver.create_alerts([ET.WARNING]))
  manager.process_alerts(0, set())
  alert = manager.current_alert
  assert alert.alert_text_1 == "정지합니다"
  assert alert.alert_size == log.SelfdriveState.AlertSize.small
  assert alert.audible_alert == car.CarControl.HUDControl.AudibleAlert.stopping
  manager.process_alerts(100, set())
  assert manager.current_alert.alert_text_1 == "정지합니다"
  manager.process_alerts(200, set())
  assert not manager.current_alert.alert_text_1


@pytest.mark.parametrize("lead", [NO_LEAD, through_car(), through_car(d_rel=135.)])
@pytest.mark.parametrize("lost", [0, 1, 2])
def test_korean_stop_voice_reaches_pcm_once(planner, monkeypatch, lead, lost):
  """A 20 Hz plan, 100 Hz alert manager and 20 Hz sound updates, with the real Korean recording."""
  voice = soundd.AudibleAlert.stopping
  monkeypatch.setattr(soundd, "sound_list", {voice: soundd.sound_list[voice]})
  player = soundd.Soundd.__new__(soundd.Soundd)
  player.lang = "ko"
  player.load_sounds()
  player.current_alert = soundd.AudibleAlert.none
  player.current_alert_type = ""
  player.current_sound_frame = 0
  player.current_volume = 1.
  player.carrot_count_down = 100
  expected = player.loaded_sounds[voice]
  assert len(expected) > soundd.SAMPLE_RATE * .8 and np.max(np.abs(expected)) > .2

  class Messages(dict):
    updated = {"selfdriveState": True, "carrotMan": False}

  sm = Messages(selfdriveState=log.SelfdriveState.new_message(active=True), carrotMan=SimpleNamespace(leftSec=100))
  manager = AlertManager()
  blocks = []
  for step in range(95):
    ss = sm["selfdriveState"]
    result = planner(lead, sound=str(ss.alertSound))
    plan = log.LongitudinalPlan.new_message()
    plan.events = result.events.to_msg()
    if lost and EventName.trafficStopping in result.events.names:
      lost -= 1
      plan.events = []
    for frame in range(step * 5, step * 5 + 5):
      receiver = Events()
      receiver.add_from_msg(plan.events)
      manager.add_many(frame, receiver.create_alerts([ET.WARNING]))
      manager.process_alerts(frame, set())
    ss.alertType = manager.current_alert.alert_type
    ss.alertSound = manager.current_alert.audible_alert
    player.get_audible_alert(sm)
    out = np.zeros((soundd.SAMPLE_RATE // 20, 1), dtype=np.float32)
    player.callback(out, len(out), None, None)
    blocks.append(out[:, 0])
  assert not lost
  audio = np.concatenate(blocks)
  start = next(i for i, block in enumerate(blocks) if np.any(block)) * len(blocks[0])
  np.testing.assert_array_equal(audio[start:start + len(expected)], expected)
  assert not np.any(audio[start + len(expected):])
