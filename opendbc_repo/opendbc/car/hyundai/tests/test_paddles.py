import math
from types import SimpleNamespace

import pytest

from opendbc.can import CANParser
from opendbc.car import Bus
from opendbc.car.hyundai.carstate import CarState
from opendbc.car.hyundai.hyundaicanfd import create_acc_control_scc2, hkg_can_fd_checksum
from opendbc.car.hyundai.paddles import ADDR, LEFT, RIGHT, Paddles, register_paddles
from opendbc.car.hyundai.values import CAR, HyundaiFlags

DBC = "hyundai_canfd_generated"
GEAR = 0x45
# as the cars sent them (public recordings): Sorento Hybrid [-], Sportage Hybrid [+]
AT_REST = ("e6b01f0000000000", "f82f200000000000", "066fb60000000000", "afe1850000000000")
MINUS = ("13b5210000008000", "667d220000008000", "d835270000008000")
PLUS = ("4946b70000004000", "e690bc0000004000", "22118b0000004000")


def signed(address, data):
  data = bytearray(data)
  data[0:2] = hkg_can_fd_checksum(address, None, data).to_bytes(2, "little")
  return bytes(data)


class Car:
  """0x180 at 50 Hz and 0x45 at 100 Hz into the parser and the paddles, as carstate does it."""
  def __init__(self, flags=HyundaiFlags.CANFD_ALT_BUTTONS, size=8, gear=4):
    self.cp = register_paddles(CANParser(DBC, [("GEAR", math.nan)], 0), SimpleNamespace(flags=flags))
    self.paddles, self.size, self.gear, self.n, self.bits = Paddles(), size, gear, 0, 0

  def frames(self):
    gear = bytearray(24)
    gear[2], gear[19] = self.n % 256, self.gear << 2
    out = [(GEAR, signed(GEAR, gear), 0)]
    if self.bits is not None and self.n % 2 == 0:
      data = bytearray(self.size)
      data[2], data[6] = self.n // 2 % 256, self.bits
      out.append((ADDR, signed(ADDR, data), 0))
    return out

  def run(self, seconds, bits=0):
    """The paddle and whether SCC was let go, for every 0.01 s."""
    self.bits, out = bits, []
    for _ in range(round(seconds * 100)):
      self.n += 1
      self.cp.update([(self.n * 10_000_000, self.frames())])
      out.append((self.paddles.read(self.cp, 0), self.paddles.let_go))
    return out


def let_go(steps):
  return sum(released for _, released in steps) / 100


def test_recorded_pulls():
  car = Car()
  for n, (raw, paddle) in enumerate([(AT_REST[0], 0)] + [(raw, LEFT) for raw in MINUS] + [(AT_REST[2], 0)] +
                                    [(raw, RIGHT) for raw in PLUS] + [(AT_REST[3], 0)]):
    car.cp.update([((n + 1) * 20_000_000, [(ADDR, bytes.fromhex(raw), 0)])])
    assert car.paddles.read(car.cp, 0) == paddle, raw
  assert car.cp.can_valid


@pytest.mark.parametrize("car", [
  Car(flags=0),             # cruise buttons in 0x1CF: the paddles are in there too
  Car(size=32),             # the camera's message of the same number
])
def test_other_cars_keep_their_paddles(car):
  assert {paddle for paddle, _ in car.run(0.5, 0x40)} == {0}
  assert car.paddles.read(car.cp, LEFT) == LEFT and not car.paddles.used


def test_message_is_optional():
  car = Car()
  assert {paddle for paddle, _ in car.run(3, None)} == {0} and car.cp.can_valid
  CP = SimpleNamespace(carFingerprint=CAR.KIA_SORENTO_HEV_4TH_GEN, flags=HyundaiFlags.CANFD | HyundaiFlags.CANFD_ALT_BUTTONS,
                       extFlags=0, safetyConfigs=[SimpleNamespace(safetyParam=0)])
  parser = CarState.get_can_parsers_canfd(None, CP)[Bus.pt]
  assert parser.message_states[ADDR].ignore_alive and parser.message_states[ADDR].ignore_counter


def test_pull_ends_when_the_message_stops():
  car = Car()
  car.run(0.2)
  assert car.run(0.1, 0x80)[-1][0] == LEFT
  assert car.run(0.3, None)[-1][0] == 0


def test_plus_that_is_taken_leaves_scc_alone():
  car = Car()
  car.run(0.2)
  steps = car.run(0.04, 0x40)
  car.gear += 1             # the Sportage went for the next gear 0.02-0.04 s after the first message
  steps += car.run(0.1, 0x40) + car.run(2)
  assert RIGHT in {paddle for paddle, _ in steps} and let_go(steps) == 0


def test_plus_that_is_not_taken_lets_scc_go_until_it_is():
  car = Car()
  car.run(0.2)
  pull = car.run(0.14, 0x40)
  assert not pull[3][1] and pull[-1][1]
  assert all(released for _, released in car.run(0.5) + car.run(0.03, 0x40))   # let go when the second pull begins
  car.gear += 1
  assert all(released for _, released in car.run(0.1, 0x40)) and let_go(car.run(2)) < 0.03   # back when it is released


def test_time_scc_is_let_go():
  car = Car()
  car.run(0.2)
  assert let_go(car.run(0.14, 0x40) + car.run(3)) == pytest.approx(1.08, abs=0.03)
  assert let_go(car.run(10, 0x40)) == pytest.approx(2.44, abs=0.03)            # held or stuck: SCC comes back
  assert let_go(car.run(3)) == 0


def test_minus_and_both_at_once():
  car = Car()
  car.run(0.2)
  assert let_go(car.run(0.2, 0x80) + car.run(1)) == 0
  assert {paddle for paddle, _ in car.run(0.2, 0xc0)[2:]} == {0}
  assert car.run(0.2, 0x40)[-1][1] and not car.run(0.05, 0x80)[-1][1]          # down after all


def test_paddle_stuck_from_the_start_is_not_a_pull():
  car = Car()
  assert {paddle for paddle, _ in car.run(3, 0x40)} == {0} and not car.paddles.used


def scc_mode(paddles, v_kph=80.0, accel=0.3, paddle=0):
  CS = SimpleNamespace(
    scc_control={"ACC_ObjRelSpd": 0.0, "InfoDisplay": 0}, softHoldActive=0, paddle_button_prev=paddle, paddle_hold_frames=0,
    paddles=paddles, out=SimpleNamespace(aEgo=0.0, vEgo=v_kph / 3.6, brakeHoldActive=False, parkingBrake=False,
                                         cruiseState=SimpleNamespace(available=True)))
  packer = SimpleNamespace(make_can_msg=lambda name, bus, values: values.copy())
  msg, _ = create_acc_control_scc2(packer, SimpleNamespace(ECAN=0), True, 0.0, accel, False, False, 30.0,
                                   SimpleNamespace(leadDistanceBars=2, leadVisible=False),
                                   SimpleNamespace(carrot_cruise=0, jerk_u=1.0, jerk_l=5.0), CS)
  return msg["ACCMode"]


def test_scc_message():
  car = Car()
  car.run(0.2)
  assert scc_mode(car.paddles) == 1
  car.run(0.2, 0x40)
  assert scc_mode(car.paddles, paddle=RIGHT) == 0
  assert scc_mode(car.paddles, paddle=RIGHT, v_kph=8) == 1
  assert scc_mode(car.paddles, paddle=RIGHT, accel=-1.0) == 1
  car.run(0.2, 0x80)
  assert scc_mode(car.paddles, paddle=LEFT) == 1
  # cars that send their paddles elsewhere: SCC off for both, as before
  assert scc_mode(Paddles(), paddle=LEFT) == scc_mode(Paddles(), paddle=RIGHT) == scc_mode(None, paddle=LEFT) == 0
