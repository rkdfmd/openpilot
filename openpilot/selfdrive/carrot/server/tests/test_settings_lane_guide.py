"""Settings catalogue checks for the lfa2 lane guidance (kept apart from upstream test_settings_schema.py)."""
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[4]


def test_lane_guide_shows_only_until_the_driver_chooses_more():
  settings = json.loads((ROOT / "selfdrive/carrot_settings.json").read_text(encoding="utf-8"))
  by_name = {p["name"]: p for p in settings["params"]}
  item = by_name["LaneGuideMode"]
  assert (item["min"], item["max"], item["default"], item["control"], item["risk"]) == (0, 3, 1, "select", "high")
  assert all(len(item["options"][language]) == 4 for language in ("ko", "en", "zh"))
  assert item["group"] == by_name["AutoTurnControl"]["group"] and set(item["related"]) <= set(by_name)
  for text in (item["descr"], item["edescr"], item["cdescr"]):
    assert "25" in text and all(f"\n{mode}: " in "\n" + text for mode in range(4))
  assert '{"LaneGuideMode", {PERSISTENT, INT, "1"}}' in (ROOT / "common/params_keys.h").read_text(encoding="utf-8")
