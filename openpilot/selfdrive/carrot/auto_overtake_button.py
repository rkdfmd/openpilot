"""lfa2 AutoOvertake on/off from the steering wheel: a long LFA press, handled in car/cruise.py.

Every other wheel press already has a job while driving (RES/SET, gap and cancel, short and long, and a short LFA press).
The long LFA press only toggled the lane-mode speed condition, so it is reused while an AutoOvertake setting is on.
The state is cleared at every start: AutoOvertake is off until the driver switches it on for this drive.
"""
OVERTAKE_ACTIVE_PARAM = "AutoOvertakeActive"
OVERTAKE_SETTINGS = ("AutoOvertake", "VehicleNaviAtcOvertake")


def toggle_auto_overtake(params) -> bool:
  """Toggle for this drive. False when no AutoOvertake setting is on, so the button keeps its normal action."""
  if not any(params.get_bool(name) for name in OVERTAKE_SETTINGS):
    return False
  params.put_bool_nonblocking(OVERTAKE_ACTIVE_PARAM, not params.get_bool(OVERTAKE_ACTIVE_PARAM))
  return True
