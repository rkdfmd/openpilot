from openpilot.cereal import car, log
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
