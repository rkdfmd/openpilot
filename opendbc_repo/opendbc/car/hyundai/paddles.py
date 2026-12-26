"""lfa2: the [-] / [+] paddles of the CAN-FD cars whose cruise buttons come in 0x1AA (Sorento, Sportage, Tucson, ...).

They have their own 8 byte message 0x180 on the car's bus, at 50 Hz. The two bits of 0x45 that carstate reads for
paddles never move on these cars, so no pull was ever noticed. Public recordings show it: a Sorento Hybrid with a [-]
pull and a Sportage Hybrid with four [+] pulls of about 0.1 s in 0x180, each followed by manual mode or a shift.

On the other models SCC is let go while a paddle is pulled, so that the car takes the pull. Here:
- [-] shifts down with SCC on: nothing is let go for it.
- [+]: a car that takes it goes for the next gear within 0.04 s, then nothing is let go either. If it does not, SCC is
  let go for the rest of the pull and one second more, so that a second pull gets through as well, or until the pull
  that is taken ends. Not below 10 km/h, where the car takes no shift, not while openpilot brakes, and not for a
  paddle that is stuck.
"""
import math

from opendbc.car import DT_CTRL
from opendbc.car.hyundai.values import HyundaiFlags

# The DBC knows this address as a 32 byte message of the camera. Checksum and counter sit in the same place, the
# paddles are read from the 8 byte one.
MSG, ADDR, SIZE = "CAM_0x180", 0x180, 8
LEFT, RIGHT = 1, 2                        # [-], [+]: the values of carstate's paddle_button
PULLED = {0x80: LEFT, 0x40: RIGHT}        # byte 6; both at once: the car shifts neither way
MAX_AGE_NS = 150_000_000

WAIT_S = 0.06
AFTER_S = 1.0
PULL_MAX_S = 1.5
MIN_SPEED = 10 / 3.6
BRAKING = -0.5                            # m/s2


def register_paddles(cp, CP):
  """Listen for 0x180 without asking for it: a car that does not send it stays valid."""
  if CP.flags & HyundaiFlags.CANFD_ALT_BUTTONS and ADDR not in cp.addresses:
    cp._add_message(MSG, math.nan, ignore_counter=True)
  return cp


class Paddles:
  def __init__(self):
    self.rest = False      # 0x180 has shown both paddles at rest: a pull in it can be believed
    self.used = False      # and a pull: this is where the car sends them
    self.pull_s = 0.0      # how long [+] is pulled
    self.gear = 0          # the gear when that pull began
    self.left_s = 0.0      # SCC may be let go for this much longer
    self.let_go = False

  def read(self, cp, paddle_button):
    """carstate's paddle_button: a pull in 0x180, else as it was read."""
    dat = cp.dat.get(ADDR, b"")
    age = cp._last_update_nanos - cp.ts_nanos.get(MSG, {}).get("COUNTER", 0)
    bits = dat[6] & 0xc0 if len(dat) == SIZE and 0 <= age <= MAX_AGE_NS else 0
    self.rest = self.rest or (len(dat) == SIZE and bits == 0)
    pulled = PULLED.get(bits, 0) if self.rest else 0
    self.used = self.used or pulled != 0
    self._window(pulled, cp.vl["GEAR"]["GEAR_STEP1"] if "GEAR" in cp.vl else 0)
    return pulled or paddle_button

  def _window(self, pulled, gear):
    """gear: the one the car is going for."""
    if pulled == RIGHT and self.pull_s == 0:
      self.gear = gear
    self.pull_s = self.pull_s + DT_CTRL if pulled == RIGHT else 0.0
    self.left_s = AFTER_S if 0 < self.pull_s <= PULL_MAX_S else max(0.0, self.left_s - DT_CTRL)
    if pulled == LEFT or (gear > self.gear and not (self.let_go and pulled == RIGHT)):
      self.left_s = 0.0
    self.let_go = self.left_s > 0 and (self.let_go or not 0 < self.pull_s <= WAIT_S)


def scc_let_go(CS, accel):
  """Is SCC off for a paddle right now? accel: what openpilot asks for."""
  paddles = getattr(CS, "paddles", None)
  if paddles is None or not paddles.used:
    return CS.paddle_button_prev != 0 or getattr(CS, "paddle_hold_frames", 0) != 0
  return paddles.let_go and CS.out.vEgo > MIN_SPEED and accel > BRAKING
