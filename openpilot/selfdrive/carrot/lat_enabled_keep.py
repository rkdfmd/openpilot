"""lfa2: lane keeping stays on or off across an ignition cycle, used in car/cruise.py.

With AutoEngage 0 every drive began with lane keeping off, whatever the driver had chosen before.
The driver's last state is stored while driving and becomes the state at the next start. AutoEngage 1 and 2 still start with it on.
"""
KEEP_PARAM = "LatEnabledKeep"
LAST_PARAM = "LatEnabledLast"


class LatKeepMixin:
  _lat_enabled_saved = None  # class default: test helpers skip __init__

  def _lat_enabled_at_start(self) -> bool:
    self._lat_enabled_saved = self.params.get_bool(LAST_PARAM)
    return self.params.get_int("AutoEngage") > 0 or (self._lat_enabled_saved and self.params.get_bool(KEEP_PARAM))

  def _save_lat_enabled(self):
    """Once per step, after the buttons. Writes only when the state changed."""
    if self._lat_enabled != self._lat_enabled_saved:
      self._lat_enabled_saved = self._lat_enabled
      self.params.put_bool_nonblocking(LAST_PARAM, self._lat_enabled)
