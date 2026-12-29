import sys
from types import SimpleNamespace

import pytest

pytest.importorskip("pyray")
from openpilot.selfdrive.ui.onroad import overtake_status as mod


def test_status_is_read_from_the_road_name():
  assert mod.overtake_status("경부고속도로 추월대기:분기2km이내") == "추월 대기: 분기2km이내"
  assert mod.overtake_status("추월준비") == "추월 준비"
  assert mod.overtake_status("경부고속도로 추월준비 차선모드:레인리스") == "레인리스"
  assert mod.overtake_status("경부고속도로 복귀대기:오른쪽차선11") == "복귀 대기: 오른쪽차선11"
  assert mod.overtake_status("경부고속도로 복귀준비") == "복귀 준비"
  assert mod.overtake_status("경부고속도로 자동추월:켜짐") == "자동추월 켜짐"
  assert mod.overtake_status("경부고속도로 추월종료:설정꺼짐") == "추월 종료: 설정꺼짐"
  assert mod.overtake_status("경부고속도로 추월불가:1차로") == "추월 불가: 1차로"
  assert mod.overtake_status("경부고속도로 OT:left") == "추월: 왼쪽 이동"
  assert mod.overtake_status("경부고속도로 OT:pass") == "추월 중"
  assert mod.overtake_status("경부고속도로 추월준비:오른쪽") == "추월 준비: 오른쪽"
  assert mod.overtake_status("경부고속도로 추월중:느린차45m") == "추월 중: 느린차45m"
  assert mod.overtake_status("경부고속도로 OT:moveright") == "추월: 오른쪽 이동"
  assert mod.overtake_status("경부고속도로 추월완료:오른쪽차로유지") == "추월 완료: 오른쪽 차로 유지"
  assert mod.overtake_status("경부고속도로 추월완료:원래차로") == "추월 완료: 원래 차로 복귀"
  assert mod.overtake_status("경부고속도로") == mod.overtake_status("") == ""


def test_draws_without_a_destination_and_hides_stale_data(monkeypatch):
  drawn, colors = [], []
  text_draw = SimpleNamespace(draw_text_ui_style=lambda text, x, y, size, color, **k: (drawn.append(text), colors.append(color)))
  monkeypatch.setitem(sys.modules, "openpilot.system.ui.lib.text_draw", text_draw)

  class SM(dict):
    alive = {"carrotMan": True}
    valid = {"carrotMan": True}

  sm = SM(carrotMan=SimpleNamespace(szPosRoadName="추월대기:차선정보없음"))
  rect = SimpleNamespace(x=0, y=0, width=2160, height=1080)
  mod.draw_overtake_status(rect, sm, None)
  assert drawn == ["추월 대기: 차선정보없음"]
  sm["carrotMan"].szPosRoadName = "추월준비:왼쪽(오른쪽재시도대기)"  # about to start: green
  mod.draw_overtake_status(rect, sm, None)
  assert drawn.pop() == "추월 준비: 왼쪽(오른쪽재시도대기)" and colors[-1] == mod.rl.GREEN != colors[0]
  sm.alive = {"carrotMan": False}
  mod.draw_overtake_status(rect, sm, None)
  assert len(drawn) == 1


def test_lane_guidance_is_a_sentence_with_underscores():
  assert mod.overtake_status("강남대로 차로:현재_2/4차로,_권장_1차로_(왼쪽_1칸)") == "현재 2/4차로, 권장 1차로 (왼쪽 1칸)"
  assert mod.overtake_status("차로:차로_이동_대기:_왼쪽_뒤차") == "차로 이동 대기: 왼쪽 뒤차"
