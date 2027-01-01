from types import SimpleNamespace as NS

import pytest

from openpilot.selfdrive.ui.cluster_speed import cluster_ratio, screen_speed_ratio


@pytest.mark.parametrize("v_ego, shown, ratio", [
  (97 / 3.6, 100 / 3.6, 100 / 97),
  (20.0, 20.0, 1.0),
  (20.0, 0.0, 1.0),            # no cluster speed on this car
  (3.0, 3.3, 1.0),
  (0.0, 0.0, 1.0),
  (20.0, 30.0, 1.1),
  (20.0, 10.0, 0.9),
  (float("nan"), 20.0, 1.0),
  (20.0, float("inf"), 1.0),
])
def test_ratio(v_ego, shown, ratio):
  assert cluster_ratio(NS(vEgo=v_ego, vEgoCluster=shown)) == pytest.approx(ratio)


def test_car_as_fast_as_us_shows_our_own_number():
  car = NS(vEgo=97 / 3.6, vEgoCluster=100 / 3.6)
  assert round(car.vEgo * cluster_ratio(car) * 3.6) == 100


def test_ratio_of_a_frame_with_and_without_car_state():
  assert screen_speed_ratio({"carState": NS(vEgo=97 / 3.6, vEgoCluster=100 / 3.6)}) == pytest.approx(100 / 97)
  assert screen_speed_ratio({}) == 1.0
