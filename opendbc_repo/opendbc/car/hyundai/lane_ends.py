"""lfa2: where the road ahead has fewer lanes, from the lane counts of the stock navigation map.

SEGMENT (0x4B9 / 0x099) tells the lane count of a stretch of road up to 2 km before we get there, POSITION (0x4B4 / 0x363)
the one of the road we are on. A public Sportage recording: "3 lanes" from 1998 m ahead, 7 s later "2 lanes" from 1994 m
ahead, the short third lane of an interchange. Which of the lanes ends is not said, so this may only advise against a
lane, never for one. It travels in carState.vehicleNaviExitPoints with a source number of its own.
"""
SOURCE = 3                 # 1 and 2 are the exit stubs and tapers of carstate.py
UNKNOWN_OFFSET = 8191
KNOWN = range(1, 11)       # 0 and 15 stand for unknown
SAME_M = 15.0              # a refreshed stretch may move a little
MAX_AGE_NS = 2_000_000_000
MAX_STRETCHES = 32


class LaneEnds:
  def __init__(self):
    self.stretches = []    # (where it begins on the odometer, lanes), sorted
    self.path = None
    self.seen_at = 0
    self.here = 0          # lanes on the road we are on, 0 = unknown

  def update(self, cp, segment_msg, position_msg, odometer):
    now = getattr(cp, "_last_update_nanos", 0)
    stamp = max(cp.ts_nanos.get(segment_msg, {}).values(), default=0)
    if stamp > self.seen_at:
      self.seen_at = stamp
      values = cp.vl_all.get(segment_msg, {})
      rows = zip(*(values.get(f"BYTE_{i + 1}", ()) for i in range(8)), strict=False)
      for row in rows:
        self._add(int.from_bytes(bytes(int(v) for v in row), "little"), odometer)
    stamp = max(cp.ts_nanos.get(position_msg, {}).values(), default=0)
    count = int(cp.vl[position_msg]["MAP_LANE_COUNT"]) if 0 < stamp and now - stamp <= MAX_AGE_NS else 0
    self.here = count if count in KNOWN else 0
    if not 0 < stamp or now - stamp > MAX_AGE_NS:
      self.stretches = []  # the navigation is off or restarting

  def _add(self, raw, odometer):
    offset, path, route, lanes = raw & 0x1fff, raw >> 13 & 0x3f, raw >> 22 & 3, raw >> 36 & 15
    if route == 2:
      self.stretches, self.path = [], None  # a new route: the road ahead may be another one
    if offset == UNKNOWN_OFFSET or route == 3 or path == 63 or lanes not in KNOWN:
      return
    if path != self.path and self.path is not None:
      self.stretches = []
    self.path = path
    begin = odometer + offset
    self.stretches = sorted([s for s in self.stretches if abs(s[0] - begin) >= SAME_M] + [(begin, lanes)])[-MAX_STRETCHES:]

  def points(self, odometer):
    """The nearest place ahead with fewer lanes than here, as an entry of vehicleNaviExitPoints."""
    passed = [s for s in self.stretches if s[0] <= odometer]
    self.stretches = passed[-1:] + [s for s in self.stretches if s[0] > odometer]
    here = passed[-1][1] if passed else self.here
    return [{"source": SOURCE, "side": 0, "distance": float(begin - odometer), "length": 0.0}
            for begin, lanes in self.stretches if begin > odometer and lanes < here][:1]
