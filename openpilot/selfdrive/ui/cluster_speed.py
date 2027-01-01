"""Speeds of other cars in the units of our own speedometer (lfa2).

The big number on screen is the car's own cluster speed, which reads 2-4 % more than the real speed. The radar gives real
speeds, so a car that drives exactly as fast as we do was shown 2-3 km/h slower. Display only: control keeps real speeds.
The modern screen does the same in onroad_native/crates/components/src/road/radar_target.rs.
"""
import math

MIN_SPEED = 5.0          # m/s; below this one km/h on the cluster is too large a share
RATIO = (0.9, 1.1)


def cluster_ratio(car_state) -> float:
  v_ego, shown = float(car_state.vEgo), float(car_state.vEgoCluster)
  if not (math.isfinite(v_ego) and math.isfinite(shown)) or v_ego < MIN_SPEED or shown <= 0.0:
    return 1.0
  return min(max(shown / v_ego, RATIO[0]), RATIO[1])


def screen_speed_ratio(sm) -> float:
  """Ratio for this frame. Real speeds stay as they are while there is no carState."""
  try:
    return cluster_ratio(sm["carState"])
  except KeyError:
    return 1.0
