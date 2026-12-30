BOOST_KEYS = ("AutoOvertakeBoost", "VehicleNaviAtcOvertakeBoost")
MIGRATED_KEY = "AutoOvertakeBoostMigrated"


def migrate_auto_overtake_params(params):
  """The default passing boost went from 10 to 5 km/h, but every device has the former default stored.

  Replace it once. Another value is the driver's own, and so is a 10 that is chosen afterwards.
  """
  if params.get_bool(MIGRATED_KEY):
    return
  for key in BOOST_KEYS:
    if params.get(key) is not None and params.get_int(key) == 10:
      params.put_int(key, 5)
  params.put_bool(MIGRATED_KEY, True)
