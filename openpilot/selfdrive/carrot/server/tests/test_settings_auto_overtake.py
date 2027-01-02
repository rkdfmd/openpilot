"""Settings catalogue checks for the lfa2 AutoOvertake feature (kept apart from upstream test_settings_schema.py)."""
import json
from pathlib import Path

import pytest

from openpilot.selfdrive.carrot.auto_overtake_lane import RightLane

SETTINGS_PATH = Path(__file__).resolve().parents[3] / "carrot_settings.json"
PARAMS_KEYS_PATH = Path(__file__).resolve().parents[4] / "common" / "params_keys.h"


@pytest.fixture(scope="module")
def settings():
  with SETTINGS_PATH.open(encoding="utf-8") as f:
    return json.load(f)


@pytest.fixture(scope="module")
def params(settings):
  return settings["params"]


def test_auto_overtake_is_opt_in_with_detail_settings(settings, params):
  by_name = {p["name"]: p for p in params}
  master = by_name["AutoOvertake"]
  assert (master["min"], master["max"], master["default"]) == (0, 1, 0)
  assert master["control"] == "toggle" and master["risk"] == "high"
  assert not master.get("detail_parent")
  children = {"AutoOvertakeSpeedDiff": (3, 20, 4), "AutoOvertakeTime": (2, 15, 5), "AutoOvertakeBoost": (0, 20, 0),
              "AutoOvertakeReturnDelay": (2, 6, 3), "AutoOvertakeEnforcement": (0, 2, 0)}
  params_keys = PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  assert '{"AutoOvertake", {PERSISTENT, BOOL, "0"}}' in params_keys
  for name, (low, high, default) in children.items():
    item = by_name[name]
    assert (item["min"], item["max"], item["default"]) == (low, high, default)
    # The extra speed has its own row below the switch; the others are on its detail screen.
    assert item.get("detail_parent") == (None if name == "AutoOvertakeBoost" else "AutoOvertake") and item["group"] == master["group"]
    assert f'{{"{name}", {{PERSISTENT, INT, "{default}"}}}}' in params_keys
  boost = by_name["AutoOvertakeBoost"]
  assert (boost["unit"], boost["control"]) == (1, "slider") and "AutoOvertakeBoost" in master["related"]
  right = by_name["AutoOvertakeRightFirst"]
  assert (right["min"], right["max"], right["default"], right["control"], right["risk"]) == (0, 1, 1, "toggle", "high")
  assert right["detail_parent"] == "AutoOvertake" and right["group"] == master["group"]
  assert '{"AutoOvertakeRightFirst", {PERSISTENT, BOOL, "1"}}' in params_keys
  for key in ("descr", "edescr", "cdescr"):
    distances = right[key].splitlines()[3]
    assert len(right[key].splitlines()) == 6
    assert all(f"{m / 1000:g}" in distances for m in (RightLane.SEEN_M, RightLane.ADDED_M))
    assert [line.split(": ", 1)[0] for line in by_name["AutoOvertakeEnforcement"][key].splitlines()] == ["0", "1", "2"]
  # Yellow, solid and unknown lines never start a pass.
  assert all(term in master["descr"] for term in ("노란선", "실선", "60km/h"))


def test_stock_navi_auto_overtake_mirrors_the_general_settings(settings, params):
  by_name = {p["name"]: p for p in params}
  vnavi = next(group for category in settings["menu"] for group in category.get("groups", [])
               for group in group.get("groups", [group]) if group.get("id") == "VNAVI_TBT")
  params_keys = PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  for suffix in ("", "SpeedDiff", "Time", "Boost", "ReturnDelay", "Enforcement", "RightFirst"):
    general, stock = by_name["AutoOvertake" + suffix], by_name["VehicleNaviAtcOvertake" + suffix]
    assert stock["name"] in vnavi["params"]
    assert stock["group"] == by_name["VehicleNaviAtcSeparateSettings"]["group"]
    for key in ("min", "max", "default", "unit", "control", "options", "display_unit"):
      assert stock.get(key) == general.get(key), (stock["name"], key)
    assert stock.get("detail_parent") == (None if suffix in ("", "Boost") else "VehicleNaviAtcOvertake")
    kind = "BOOL" if suffix in ("", "RightFirst") else "INT"
    assert f'{{"{stock["name"]}", {{PERSISTENT, {kind}, "{general["default"]}"}}}}' in params_keys
  assert "VehicleNaviAtcSeparateSettings" in by_name["VehicleNaviAtcOvertake"]["related"]
  assert "VehicleNaviAtcOvertake" in by_name["AutoOvertake"]["related"]


def test_lane_keeping_memory_is_on_by_default_beside_auto_engage(settings, params):
  by_name = {p["name"]: p for p in params}
  item = by_name["LatEnabledKeep"]
  assert (item["min"], item["max"], item["default"], item["control"]) == (0, 1, 1, "toggle")
  start = next(group for category in settings["menu"] for section in category["groups"]
               for group in section.get("groups", []) if group["id"] == "BASIC_START")["params"]
  assert start[start.index("AutoEngage") + 1] == "LatEnabledKeep"
  assert "LatEnabledKeep" in by_name["AutoEngage"]["related"] and "AutoEngage" in item["related"]
  params_keys = PARAMS_KEYS_PATH.read_text(encoding="utf-8")
  assert '{"LatEnabledKeep", {PERSISTENT, BOOL, "1"}}' in params_keys
  assert '{"LatEnabledLast", {PERSISTENT, BOOL}}' in params_keys and "LatEnabledLast" not in by_name
