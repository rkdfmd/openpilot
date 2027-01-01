from types import SimpleNamespace

import pytest

from opendbc.car.hyundai.radar_interface import SCC_TID, RadarInterface


@pytest.mark.parametrize("distance,seen", [(0.0, False), (80.0, True), (149.0, True), (195.0, True), (204.6, False)])
def test_the_stock_object_is_used_as_far_as_it_reaches(distance, seen):
  """204.6 m is how SCC_CONTROL says that there is no car."""
  interface = SimpleNamespace(canfd=True, v_ego=27.0, dRel_last=distance, vRel_last=-3.0, pts={SCC_TID: SimpleNamespace()},
                              rcp_scc=SimpleNamespace(vl={"SCC_CONTROL": {"ACC_ObjDist": distance, "ACC_ObjRelSpd": -3.0}}))
  RadarInterface._update_scc(interface, set())
  point = interface.pts[SCC_TID]
  assert point.measured is seen
  assert (point.dRel, point.vRel) == ((distance, -3.0) if seen else (0, 0))
