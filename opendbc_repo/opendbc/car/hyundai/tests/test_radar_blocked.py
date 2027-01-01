"""lfa2: a front radar blocked by snow must not be driven with unnoticed."""
import math

import pytest

from opendbc.can import CANPacker, CANParser
from opendbc.car.hyundai.radar_blocked import RadarBlocked

DBC = "hyundai_canfd_generated"
STEP = 20_000_000


class Car:
  def __init__(self):
    self.packer = CANPacker(DBC)
    self.parser = CANParser(DBC, [("SCC_CONTROL", math.nan), ("CCNC_0x162", math.nan)], 2)
    self.monitor, self.now = RadarBlocked(), 1_000_000_000

  def drive(self, seconds, scc=None, cluster=None):
    for _ in range(round(seconds * 1e9 / STEP)):
      self.now += STEP
      frames = []
      if scc is not None:
        frames.append(self.packer.make_can_msg("SCC_CONTROL", 2, {"SysFailState": scc}))
      if cluster is not None:
        frames.append(self.packer.make_can_msg("CCNC_0x162", 2, cluster))
      self.parser.update([(self.now, frames)])
      out = self.monitor.update(self.parser, self.now)
    return out


@pytest.mark.parametrize("bad", [{"scc": 2}, {"scc": 3}, {"scc": 0, "cluster": {"FAULT_SCC": 2}}, {"scc": 0, "cluster": {"FAULT_FSS": 3}}])
def test_blocked_radar_is_reported_within_a_second_and_until_it_works_again(bad):
  car = Car()
  assert not car.drive(3.0, scc=0)
  assert not car.drive(0.3, **bad)
  assert car.drive(0.5, **bad)
  assert car.drive(3.0, scc=0, cluster={})
  assert not car.drive(3.0, scc=0, cluster={})


@pytest.mark.parametrize("fine", [{"scc": 0}, {"scc": 1}, {"scc": 0, "cluster": {"FAULT_SCC": 1}}, {"scc": 0, "cluster": {"FAULT_FSS": 2}}, {}])
def test_other_states_and_missing_messages_do_not_stop_the_car(fine):
  assert not Car().drive(5.0, **fine)


def test_short_reading_is_ignored_and_silence_does_not_clear():
  car = Car()
  for _ in range(5):
    assert not car.drive(0.2, scc=2)
    assert not car.drive(0.2, scc=0)
  assert car.drive(1.0, scc=2)
  assert car.drive(10.0)


def test_radar_that_comes_and_goes_stays_blocked():
  car = Car()
  assert car.drive(1.0, scc=2)
  for _ in range(5):
    assert car.drive(4.0, scc=0)
    assert car.drive(0.1, scc=2)


@pytest.mark.parametrize("good_before_gap", [0., 3.])
def test_silence_is_not_part_of_healthy_recovery(good_before_gap):
  car = Car()
  assert car.drive(1., scc=2)
  if good_before_gap:
    assert car.drive(good_before_gap, scc=0)
  assert car.drive(7.)
  assert car.drive(4.9, scc=0)
  assert not car.drive(.2, scc=0)


def test_separate_fault_samples_do_not_count_silence_as_confirmation():
  car = Car()
  assert not car.drive(.1, scc=2)
  assert not car.drive(2.)
  assert not car.drive(.1, scc=2)
  assert car.drive(.6, scc=2)


@pytest.mark.parametrize('field,code', [('FAULT_SCC', 2), ('FAULT_FSS', 3)])
def test_missing_cluster_does_not_clear_its_fault(field, code):
  car = Car()
  assert car.drive(1., scc=0, cluster={field: code})
  assert car.drive(7., scc=0)
  assert car.drive(4.9, scc=0, cluster={})
  assert not car.drive(.2, scc=0, cluster={})


def test_missing_update_interval_cannot_clear_block():
  car = Car()
  assert car.drive(1., scc=3)
  assert car.drive(1., scc=0)
  car.now += 10_000_000_000
  assert car.drive(.5, scc=0)
  assert not car.drive(5., scc=0)
