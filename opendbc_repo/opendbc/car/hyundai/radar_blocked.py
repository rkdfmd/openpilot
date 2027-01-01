"""lfa2: the car says that its front radar is blocked (snow, ice, dirt) and that its own SCC is not available.

The SCC_CONTROL that openpilot sends in place of the original always carries SysFailState 0, or the car would not
accelerate. The original value got lost there: openpilot drove on with nothing but the camera to see the car ahead and
told nobody. The driver has to take over, as with the car's own SCC.
"""
from opendbc.car.hyundai.canfd_signals import fresh_values

FAILED = (2, 3)            # SCC_CONTROL SysFailState: 2 temporarily unavailable (snow on the radar), 3 service required
SCC_RADAR_BLOCKED = 2      # CCNC 0x162 FAULT_SCC "disabled, radar blocked"
FSS_RADAR_BLOCKED = 3      # CCNC 0x162 FAULT_FSS "forward safety limited, radar blocked"
CONFIRM_NS = 500_000_000
CLEAR_NS = 5_000_000_000   # a radar that comes and goes is no radar


class RadarBlocked:
  def __init__(self):
    self.since = None
    self.good_since = self.last_update = None
    self.cluster_fault = False
    self.blocked = False

  def update(self, camera, now):
    scc = fresh_values(camera, "SCC_CONTROL", 0x1A0, 32, now)
    cluster = fresh_values(camera, "CCNC_0x162", 0x162, 32, now, 500_000_000)
    cluster_bad = cluster is not None and (int(cluster["FAULT_SCC"]) == SCC_RADAR_BLOCKED or
                                          int(cluster["FAULT_FSS"]) == FSS_RADAR_BLOCKED)
    bad = cluster_bad or (scc is not None and int(scc["SysFailState"]) in FAILED)
    # Time without observations cannot confirm a fault or clear a latched one.
    if self.last_update is None or not 0 <= now - self.last_update <= 150_000_000:
      self.since = self.good_since = None
    self.last_update = now
    if bad:
      self.good_since = None
      self.since = now if self.since is None else self.since
      self.blocked |= now - self.since >= CONFIRM_NS
      self.cluster_fault |= self.blocked and cluster_bad
    else:
      self.since = None
      # The cluster is optional. If it reported the blockage, require its
      # recovery too, not just an SCC frame with a normal status.
      if not self.blocked or scc is None or (self.cluster_fault and cluster is None):
        self.good_since = None
      elif self.good_since is None:
        self.good_since = now
      elif now - self.good_since >= CLEAR_NS:
        self.blocked = self.cluster_fault = False
        self.good_since = None
    return self.blocked
