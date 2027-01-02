"""Near-field veto shared by the lane request and its consumer."""
import math

from openpilot.selfdrive.controls.lib.desire_lib.hidden_car import CLOSE_M


def marking_current(cs, now):
  # Some platforms do not publish a marking clock. Never reuse a dated but expired CAN sample.
  stamp = getattr(cs, "laneLineInfoMonoTime", 0)
  return not stamp or 0. <= now - stamp * 1e-9 < .35


def close_corner(front, rear):
  # Display slots use zero for absent. Never discard a short range just
  # because this sensor has not yet reported a longer one on this drive.
  return any(not math.isfinite(d) or d < 0. or 0. < d <= CLOSE_M for d in (front, rear))


def close_track(d, relative_speed):
  # Radar dRel is signed. Zero is a valid track at the front bumper.
  return not (math.isfinite(d) and math.isfinite(relative_speed)) or abs(d) <= CLOSE_M


def sensor_fault(radar):
  errors = radar.radarErrors
  return errors.canError or errors.radarFault or errors.wrongConfig or errors.radarUnavailableTemporary


def side_warning(cs, side):
  return (getattr(cs, side + 'Blindspot') or getattr(cs, side + 'BlindspotOem', False)
          or (side == 'right' and cs.tbtRightRearBlocked))


def side_veto(cs, radar, side):
  """Recheck fresh vehicle data independently of the navigation command slot."""
  try:
    if (not cs.canValid or not cs.tbtRearInputsAvailable or cs.brakePressed or sensor_fault(radar) or
        getattr(cs, "stockSccLeadUnavailable", False) or side_warning(cs, side)):
      return True
    if close_corner(getattr(cs, side + 'LongDist'), getattr(cs, side + 'RearLongDist')):
      return True
    tracks = (getattr(radar, 'lead' + side.title()), *getattr(radar, 'leads' + side.title()))
    return any(track.status and close_track(track.dRel, track.vRel) for track in tracks)
  except (AttributeError, TypeError, ValueError):
    return True
