BOOST_KEYS = ("AutoOvertakeBoost", "VehicleNaviAtcOvertakeBoost")
MIGRATED_KEY = "AutoOvertakeBoostReset"
SPEED_DIFF_KEYS = ("AutoOvertakeSpeedDiff", "VehicleNaviAtcOvertakeSpeedDiff")
SPEED_DIFF_MIGRATED_KEY = "AutoOvertakeSpeedDiff4"


def _replace_once(params, marker, keys, former, value):
  """Replace a former default once. Another value is the driver's own, and so is every one that is chosen afterwards."""
  if params.get_bool(marker):
    return
  for key in keys:
    if params.get(key) is not None and params.get_int(key) in former:
      params.put_int(key, value)
  params.put_bool(marker, True)


def migrate_auto_overtake_params(params):
  # Nothing is added to the set speed of a pass by default, but devices have a former default (10 or 5 km/h) stored.
  _replace_once(params, MIGRATED_KEY, BOOST_KEYS, (5, 10), 0)
  # A car 4 km/h slower is passed already; it was 5.
  _replace_once(params, SPEED_DIFF_MIGRATED_KEY, SPEED_DIFF_KEYS, (5,), 4)
