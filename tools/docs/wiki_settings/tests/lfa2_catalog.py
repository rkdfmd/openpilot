"""Settings that only this fork (lfa2) has.

test_generate.py and test_ci_check.py write down how many settings upstream has, and upstream changes those lines
whenever it adds a setting. Both files stay exactly as upstream wrote them, so merging upstream never conflicts there:
conftest.py gives them the catalog without the settings below, and test_lfa2_catalog.py checks the whole catalog.

Adding or removing a setting of ours: change this list, not the numbers in upstream's tests.
"""
import json
from pathlib import Path

CATALOG = Path(__file__).resolve().parents[4] / "openpilot" / "selfdrive" / "carrot_settings.json"

LFA2_SETTINGS = frozenset({
  "AutoTurnDistOffset",
  "AutoOvertake",
  "AutoOvertakeSpeedDiff",
  "AutoOvertakeTime",
  "AutoOvertakeBoost",
  "AutoOvertakeReturnDelay",
  "AutoOvertakeEnforcement",
  "AutoOvertakeRightFirst",
  "VehicleNaviAtcOvertake",
  "VehicleNaviAtcOvertakeSpeedDiff",
  "VehicleNaviAtcOvertakeTime",
  "VehicleNaviAtcOvertakeBoost",
  "VehicleNaviAtcOvertakeReturnDelay",
  "VehicleNaviAtcOvertakeEnforcement",
  "VehicleNaviAtcOvertakeRightFirst",
  "VehicleNaviAtcDistOffset",
  "LatEnabledKeep",
  "LaneGuideMode",
})


def without_lfa2(node):
  """The same catalog with our settings, the menu entries and the links to them taken out."""
  if isinstance(node, dict):
    return {key: without_lfa2(value) for key, value in node.items()}
  if isinstance(node, list):
    return [without_lfa2(item) for item in node if not _is_ours(item)]
  return node


def _is_ours(item):
  name = item.get("name") if isinstance(item, dict) else item
  return isinstance(name, str) and name in LFA2_SETTINGS


def write_upstream_catalog(folder):
  path = Path(folder) / CATALOG.name
  catalog = json.loads(CATALOG.read_text(encoding="utf-8"))
  path.write_text(json.dumps(without_lfa2(catalog), ensure_ascii=False, indent=2), encoding="utf-8", newline="\n")
  return path
