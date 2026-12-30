BOOST_KEYS = ("AutoOvertakeBoost", "VehicleNaviAtcOvertakeBoost")
MIGRATED_KEY = "AutoOvertakeBoostReset"


def migrate_auto_overtake_params(params):
  """Nothing is added to the set speed of a pass by default, but devices have a former default (10 or 5 km/h) stored.

  Replace it once. Another value is the driver's own, and so is every one that is chosen afterwards.
  """
  if params.get_bool(MIGRATED_KEY):
    return
  for key in BOOST_KEYS:
    if params.get(key) is not None and params.get_int(key) in (5, 10):
      params.put_int(key, 0)
  params.put_bool(MIGRATED_KEY, True)
