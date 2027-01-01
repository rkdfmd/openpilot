"""lfa2 AutoOvertake: the set speed that a pass raises for a while, handled in car/cruise.py.

carrot_serv only asks for it: "BOOST <km/h>" raises the set speed by that much, "BOOST 0" ends it. The driver's own set
speed is kept here, in the same 100 Hz step as the pedals and buttons, so no timing of the brake, RES, an accelerator tap
or a lost command leaves the raised speed behind. When carrot_serv restored it with a second set-speed command, RES after
braking during a pass still resumed at the raised speed.
"""
BOOST_MAX_FRAMES = 13000   # 130 s; carrot_serv ends a boost after 120 s at the latest
FAULT_FRAMES = 150         # carrot_serv ends it after 1 s without sensors; a single odd frame must not
BRAKED_FRAMES = 1000       # for 10 s after braking, a speed above the driver's own one still comes from the boost
ENGAGED_AGAIN_FRAMES = 20  # carControl follows the brake a few frames later
SAME_KPH = 0.5
BOOST_VALUES = {str(kph): kph for kph in range(21)}  # canonical commands from the two settings, including restore


class PassBoostMixin:
  pass_cmd_index = 0
  pass_raised_kph = 0.0    # the raised set speed, 0 = none
  pass_own_kph = 0.0       # the driver's own one, also kept for a while after braking ended the boost
  pass_frames = 0
  pass_fault_frames = 0

  def _pass_boost(self, CS, CC):
    """Once per frame, after the set speed of this frame is known."""
    new_command = self.carrot_cmd_index != self.pass_cmd_index and self.carrot_cmd == "BOOST"
    boost = BOOST_VALUES.get(self.carrot_arg) if new_command else None
    self.pass_cmd_index = self.carrot_cmd_index
    self.pass_frames += 1
    engaged = CC.enabled and not CS.brakePressed
    aborted = self.carrot_cmd == "OVERTAKE" and self.carrot_arg == "ABORT"
    self.pass_fault_frames = 0 if CS.canValid and CS.tbtRearInputsAvailable else self.pass_fault_frames + 1
    # The grace period only holds an existing boost over a brief dropout.
    # The vehicle's confirmed radar fault has already been debounced.
    sensors_ok = self.pass_fault_frames < FAULT_FRAMES and not getattr(CS, "stockSccLeadUnavailable", False)
    speed = self.v_cruise_kph

    if self.pass_raised_kph and abs(speed - self.pass_raised_kph) > SAME_KPH:
      if self._gas_tok and engaged:
        # The tap steps the set speed up. It counts for the driver's own speed, and the boost stays on top of it.
        self.pass_own_kph, self.pass_raised_kph = self._v_cruise_desired(CS, self.pass_own_kph), speed
      else:
        self.pass_own_kph = self.pass_raised_kph = 0.0  # the driver or a road limit set another speed: keep it

    if self.pass_raised_kph:
      # An empty command slot: carrot_serv stopped or started anew, and nobody would end the boost.
      if boost == 0 or aborted or not engaged or not sensors_ok or not self.carrot_cmd or self.pass_frames > BOOST_MAX_FRAMES:
        if abs(self._v_cruise_kph_at_brake - self.pass_raised_kph) <= SAME_KPH:
          self._v_cruise_kph_at_brake = self.pass_own_kph
        speed = self.pass_own_kph
        self.pass_own_kph, self.pass_raised_kph, self.pass_frames = 0.0 if engaged else speed, 0.0, 0
    elif boost and engaged and sensors_ok and not self.pass_fault_frames and speed + SAME_KPH < self._cruise_speed_max:
      self.pass_own_kph, self.pass_frames = speed, 0
      speed = self.pass_raised_kph = min(speed + boost, self._cruise_speed_max)
    elif self.pass_own_kph:
      if self._brake_pressed_count == -1:
        speed = min(speed, self.pass_own_kph)  # releasing the brake sets the current speed, which is still the raised one
      if self.pass_frames > BRAKED_FRAMES or (engaged and self._brake_pressed_count < -ENGAGED_AGAIN_FRAMES):
        self.pass_own_kph = 0.0

    if speed != self.v_cruise_kph:
      self.v_cruise_kph = self.v_cruise_cluster_kph = speed
