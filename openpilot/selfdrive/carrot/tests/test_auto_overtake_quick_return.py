"""The return starts as soon as the passed car measurably falls back, and not for any other darkness beside us."""
import pytest

from openpilot.selfdrive.carrot.auto_overtake_tracks import FallingBack

DT = 0.05
V = 30.0


def fall(rate, *, rear=True, bsd_s=1.0, seconds=5.0, speed=None, v_ego=V):
  """Time and distance behind us at which the return may go, None: only after the set delay."""
  watch, track, t = FallingBack(), [], 0.0
  for _ in range(int(bsd_s / DT)):
    t += DT
    watch.update(t, v_ego, True, rear, [], V - rate)
  for i in range(int(seconds / DT)):
    t += DT
    d = 3.0 + rate * i * DT
    track = [x for x in [*track, (t, d)] if t - x[0] <= 0.5] if rear and d < 24.5 else []
    watch.update(t, v_ego, False, rear, track, v_ego - rate if speed is None else speed)
    if watch.sure:
      return i * DT, d
  return None


@pytest.mark.parametrize("rate", [4.0, 6.0, 8.0, 12.0])
def test_measured_by_the_rear_sensor(rate):
  _, d = fall(rate)
  assert 13.0 <= d < 13.0 + 0.3 * rate + 0.5


@pytest.mark.parametrize("rate", [0.5, 1.0, 0.0, -2.0])
def test_a_car_that_hardly_falls_back_is_waited_for(rate):
  assert fall(rate) is None


def test_slowly_falling_back_needs_more_distance_first():
  assert fall(2.0, seconds=10.0)[1] >= 16.0


@pytest.mark.parametrize("rate", [5.0, 8.0])
def test_estimated_from_its_speed_without_a_rear_sensor(rate):
  _, d = fall(rate, rear=False)
  assert d >= 12.0


@pytest.mark.parametrize("change", [{"speed": 0.0}, {"speed": V}, {"speed": float("nan")}, {"bsd_s": 0.0}, {"v_ego": float("nan")}])
def test_no_estimate_without_a_known_slower_car_beside_us(change):
  assert fall(6.0, rear=False, **change) is None


def test_the_blind_spot_starts_it_all_over():
  watch = FallingBack()
  for i in range(41):
    watch.update(i * DT, V, False, True, [(i * DT - 0.5, 10.0), (i * DT, 14.0)], 20.0)
  assert watch.sure
  watch.update(2.05, V, True, True, [], 20.0)
  assert not watch.sure


def watched(distances):
  """sure, for a distance behind us every frame."""
  watch, track, sure = FallingBack(), [], []
  for i, d in enumerate(distances):
    t = i * DT
    track = [x for x in [*track, (t, d)] if t - x[0] <= 0.5]
    watch.update(t, V, False, True, track, 20.0)
    sure.append(watch.sure)
  return sure


def test_coming_closer_again_ends_it():
  sure = watched([8.0 + 0.3 * i for i in range(40)] + [20.0 - 0.2 * i for i in range(30)])
  assert sure[39] and not sure[-1]


def test_a_noisy_distance_does_not_switch_it_on_and_off():
  noise = (0.0, 0.5, -0.4, 0.3, -0.6, 0.6, -0.2)
  sure = watched([8.0 + 0.15 * i + noise[i % 7] for i in range(100)])
  assert sum(a != b for a, b in zip(sure, sure[1:], strict=False)) == 1 and sure[-1]
