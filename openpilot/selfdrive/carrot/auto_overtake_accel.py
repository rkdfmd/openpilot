"""lfa2 AutoOvertake: enough acceleration for the added passing speed.

The added speed only raises the set speed. With low CruiseMaxVals the car gained so little that the slower car was passed
before the driver's own set speed was even reached: a pass from 80 km/h took the same with 0 and with +10 km/h.
While the added speed is on, the car may therefore accelerate at least as much as with the default CruiseMaxVals.
"""
import numpy as np

KPH = 1 / 3.6
PASS_ACCEL_V = (60 * KPH, 80 * KPH, 110 * KPH, 140 * KPH)
PASS_ACCEL = (1.3, 1.1, 0.95, 0.8)  # the defaults of CruiseMaxVals3 to 6
LEAD_GAP_S = (2.0, 3.5)             # none of it behind a car this close, all of it from here on
LEAD_CLOSING_S = 4.0                # a slower car ahead counts as this much closer


def added_speed_on(carrot_man) -> bool:
  """carrot_serv keeps "BOOST <km/h>" in the command slot for as long as it wants the added speed."""
  arg = str(getattr(carrot_man, "carrotArg", ""))
  return getattr(carrot_man, "carrotCmd", "") == "BOOST" and arg.isdecimal() and int(arg) > 0


def pass_accel(v_ego, limit, carrot_man=None, lead=None):
  """The acceleration limit during a pass, never below the driver's own one."""
  if not added_speed_on(carrot_man):
    return limit
  more = float(np.interp(v_ego, PASS_ACCEL_V, PASS_ACCEL)) - limit
  if more <= 0.0:
    return limit
  share = 1.0
  if lead is not None and lead.status:
    gap = float(lead.dRel) - LEAD_CLOSING_S * max(0.0, v_ego - float(lead.vLead))
    share = float(np.interp(gap / max(v_ego, 1.0), LEAD_GAP_S, (0.0, 1.0)))
  return limit + more * share
