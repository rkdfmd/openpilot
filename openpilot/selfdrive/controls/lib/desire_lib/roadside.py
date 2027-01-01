"""Guard rails, walls and signs beside the next lane are no cars in it.

The side lists of radarState reach 5.25 m from the model path, and that path moves into the next lane during the change.
A rail then counted as a car right beside us: the return was announced, and withdrawn or cancelled on its way.
Only things that stand still while we drive fast, and only by their place beyond our own visible lane line.
"""
from bisect import bisect_left
import math

from openpilot.selfdrive.controls.lib.desire_lib.hidden_car import CLOSE_M

MIN_SPEED = 14.0        # m/s
STILL_MPS = 1.5
LINE_MIN_PROB = 0.5
RANGE_M = 70.0
LANE_M = 3.5            # without a visible outer line
# Within CLOSE_M it is behind us before we get there. Farther ahead it may be a car that stands half on the shoulder.
NEAR_M, FAR_M = -0.5, 0.9


def _line_y(model, index, x):
  if not (len(model.laneLineProbs) > index and model.laneLineProbs[index] >= LINE_MIN_PROB):
    return None
  line = model.laneLines[index]
  xs, ys = list(line.x), list(line.y)
  if len(xs) != len(ys) or len(xs) < 2:
    return None
  i = min(max(bisect_left(xs, x), 1), len(xs) - 1)
  y = ys[i - 1] + (ys[i] - ys[i - 1]) * (max(x, xs[0]) - xs[i - 1]) / (xs[i] - xs[i - 1])
  return y if math.isfinite(y) else None


def roadside(lead, v_ego, model):
  d, y, v_rel = float(lead.dRel), float(lead.yRel), float(lead.vRel)
  if not (lead.status and v_ego >= MIN_SPEED and abs(v_ego + v_rel) <= STILL_MPS and abs(d) <= RANGE_M and math.isfinite(y)):
    return False
  left = y > 0.0
  own, outer = (_line_y(model, index, d) for index in ((1, 0) if left else (2, 3)))
  if own is None:
    return False
  sign = -1.0 if left else 1.0  # model lateral is right positive, radar lateral left positive
  lane = LANE_M if outer is None else max(LANE_M, sign * (outer - own))
  return sign * (-y - own) >= lane + (NEAR_M if abs(d) <= CLOSE_M else FAR_M)


class _NoLead:
  status = False
  dRel = yRel = vRel = vLead = dPath = 0.0
  radarTrackId = -1


class CarsBeside:
  """radarState without what stands beside the road in its side lists."""

  def __init__(self, radar, v_ego, model):
    self._radar = radar
    for side in ("Left", "Right"):
      leads = [l for l in getattr(radar, "leads" + side) if not roadside(l, v_ego, model)]
      nearest = getattr(radar, "lead" + side)
      if roadside(nearest, v_ego, model):
        nearest = min((l for l in leads if l.status), key=lambda l: abs(l.dRel), default=_NoLead)
      setattr(self, "leads" + side, leads)
      setattr(self, "lead" + side, nearest)

  def __getattr__(self, name):
    return getattr(self._radar, name)


def cars_beside(radar, v_ego, model):
  try:
    return CarsBeside(radar, float(v_ego), model)
  except (AttributeError, IndexError, TypeError, ValueError, ZeroDivisionError):
    return radar  # unreadable: everything counts
