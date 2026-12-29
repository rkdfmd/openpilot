"""lfa2 AutoOvertake and lane guidance status line for the comma 3/3X onroad screen.

The road-name row is hidden without a destination, covered by camera guidance and shortened to fit the route card,
so the status that carrot_serv appends to szPosRoadName is drawn on its own line as well.
"""
import pyray as rl

STATES = {"left": "추월: 왼쪽 이동", "moveright": "추월: 오른쪽 이동", "pass": "추월 중", "right": "추월: 복귀"}
DONE = {"오른쪽차로유지": "오른쪽 차로 유지", "원래차로": "원래 차로 복귀"}


def overtake_status(road_name: str) -> str:
  """Status text from carrotMan.szPosRoadName, or "" when AutoOvertake has nothing to say."""
  last = road_name.rsplit(" ", 1)[-1]
  if last.startswith("OT:"):
    return STATES.get(last[3:], "")
  if last.startswith("자동추월:"):
    return f"자동추월 {last[5:]}"
  if last.startswith("차선모드:"):
    return last[5:]
  if last.startswith("차로:"):  # lane guidance: a whole sentence, blanks as underscores
    return last[3:].replace("_", " ")
  if last.startswith("추월불가:"):
    return f"추월 불가: {last[5:]}"
  if last.startswith("추월종료:"):
    return f"추월 종료: {last[5:]}"
  if last.startswith("추월완료:"):
    return f"추월 완료: {DONE.get(last[5:], last[5:])}"
  if last.startswith("추월준비:"):
    return f"추월 준비: {last[5:]}"
  if last.startswith("추월중:"):
    return f"추월 중: {last[4:]}"
  for word in ("추월", "복귀"):
    if last == word + "준비":
      return word + " 준비"
    if last.startswith(word + "대기:"):
      return f"{word} 대기: {last[5:]}"
  return ""


def draw_overtake_status(rect: rl.Rectangle, sm, font) -> None:
  try:
    if not (sm.alive['carrotMan'] and sm.valid['carrotMan']):
      return
    text = overtake_status(str(sm['carrotMan'].szPosRoadName or ""))
  except (AttributeError, KeyError):
    return  # like the rest of the HUD, missing data never stops rendering
  if not text:
    return
  from openpilot.system.ui.lib.text_draw import draw_text_ui_style
  color = rl.Color(255, 200, 60, 255) if any(word in text.split("(")[0] for word in ("대기", "종료", "꺼짐", "불가")) else rl.GREEN
  draw_text_ui_style(text, rect.x + rect.width / 2, rect.y + rect.height * .32, 50, color, font=font,
                     border_width=2.0, shadow_offset=4.0)
