from types import SimpleNamespace as NS

import pytest

from openpilot.selfdrive.carrot.tests.test_signal_lead_handover import setup, update


@pytest.mark.parametrize("distance,present", [(149.0, True), (151.0, False), (195.0, False)])
def test_a_car_beyond_the_former_radar_range_says_nothing_about_our_signal(distance, present):
  p, sm = setup()
  sm["radarState"].leadOne = NS(status=True, dRel=distance)
  update(p, sm, 1.0)
  assert p.signal_lead_present is present
