"""lfa2 long LFA press, handled in car/cruise.py while an AutoOvertake setting is on.

Every other wheel press already has a job while driving (RES/SET, gap and cancel, short and long, and a short LFA press).
The long LFA press only toggled the lane-mode speed condition. With AutoOvertake on, the hold time decides:
released before 3 s it switches AutoOvertake, held for 3 s it toggles lane mode / laneless as before.
AutoOvertake is cleared at every start: it is off until the driver switches it on for this drive.
"""
OVERTAKE_ACTIVE_PARAM = "AutoOvertakeActive"
OVERTAKE_SETTINGS = ("AutoOvertake", "VehicleNaviAtcOvertake")
LANE_MODE_HOLD_FRAMES = 300  # 3 s of carState at 100 Hz


def overtake_configured(params) -> bool:
  return any(params.get_bool(name) for name in OVERTAKE_SETTINGS)


def toggle_auto_overtake(params) -> bool:
  """Toggle for this drive. False when no AutoOvertake setting is on, so the button keeps its normal action."""
  if not overtake_configured(params):
    return False
  params.put_bool_nonblocking(OVERTAKE_ACTIVE_PARAM, not params.get_bool(OVERTAKE_ACTIVE_PARAM))
  return True


class LfaHoldMixin:
  def _toggle_lane_mode(self):
    self.useLaneLineSpeedApply = max(1, self.useLaneLineSpeed) if self.useLaneLineSpeedApply == 0 else 0

  def _lfa_hold(self, CS, lfa, held, button_type):
    """Handle a physical long LFA press; `held` is the hold counter before this frame. Returns the remaining button.

    The action waits for the release or for 3 s, so one press never does both.
    """
    if not held or held < self.button_long_time:
      return button_type
    reached_long = button_type == lfa and self.long_pressed
    released = any(b.type == lfa and not b.pressed for b in CS.buttonEvents)
    switch = released and self.button_long_time < held < LANE_MODE_HOLD_FRAMES
    lane_mode = not released and self.button_cnt == LANE_MODE_HOLD_FRAMES
    if not (reached_long or switch or lane_mode) or not overtake_configured(self.params):
      return button_type
    if switch:
      toggle_auto_overtake(self.params)
    elif lane_mode:
      self._toggle_lane_mode()
    return 0
