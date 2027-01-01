"""Guard rails beside the next lane are no cars in it (lfa2 AutoOvertake and route-guided changes)."""
from types import SimpleNamespace as NS

import pytest

from openpilot.selfdrive.controls.lib.desire_lib.roadside import cars_beside, roadside
from openpilot.selfdrive.controls.lib.desire_lib.side_guard import side_veto

V = 27.0


def model(probs=(0.9, 0.9, 0.9, 0.9), curve=0.0, outer=5.25):
  xs = [float(x) for x in range(0, 200, 5)]
  return NS(laneLineProbs=probs, laneLines=[NS(x=xs, y=[y + curve * x * x / 2 for x in xs]) for y in (-outer, -1.75, 1.75, outer)])


def lead(y, d=5.0, v=0.0, status=True):
  return NS(status=status, dRel=d, yRel=y, vRel=v - V, vLead=v, dPath=y, radarTrackId=5)


@pytest.mark.parametrize("y, d, expected", [
  (-5.6, 5.0, True), (5.6, 5.0, True), (-5.6, -3.0, True),
  (-3.5, 5.0, False), (-4.4, 5.0, False),      # stands in the next lane
  (-5.6, 40.0, False), (-6.6, 40.0, True),     # far ahead it may be a car half on the shoulder
  (-9.0, 90.0, False), (float("nan"), 5.0, False),
])
def test_place_beside_the_lane(y, d, expected):
  assert roadside(lead(y, d), V, model()) == expected


def test_only_what_stands_still_while_we_drive_fast():
  assert not roadside(lead(-6.0, v=10.0), V, model())
  assert not roadside(lead(-6.0, v=10.0) , 10.0, model())
  assert not roadside(NS(status=True, dRel=5.0, yRel=-6.0, vRel=-10.0, vLead=0.0), 10.0, model())


def test_needs_our_own_line_and_minds_a_wider_lane():
  assert not roadside(lead(-6.0), V, model(probs=(0.9, 0.9, 0.2, 0.9)))
  assert roadside(lead(-5.6), V, model(probs=(0.9, 0.9, 0.9, 0.1)))
  assert not roadside(lead(-5.6), V, model(outer=6.5))


def test_follows_the_curve():
  bend = 1 / 400
  assert not roadside(lead(-3.5 - bend * 60 ** 2 / 2, 60.0), V, model(curve=bend))  # in the next lane of a right curve
  assert roadside(lead(-7.0 - bend * 60 ** 2 / 2, 60.0), V, model(curve=bend))


def car():
  return NS(canValid=True, tbtRearInputsAvailable=True, brakePressed=False, tbtRightRearBlocked=False, leftBlindspot=False, rightBlindspot=False,
            leftLongDist=0., rightLongDist=0., leftRearLongDist=0., rightRearLongDist=0.)


def radar(*right):
  none = lead(0., status=False)
  nearest = min(right, key=lambda l: l.dRel, default=none)
  return NS(leadLeft=none, leadRight=nearest, leadsLeft=[], leadsRight=list(right), leadOne=none,
            radarErrors=NS(canError=False, radarFault=False, wrongConfig=False, radarUnavailableTemporary=False))


def test_rail_does_not_veto_and_a_car_behind_it_in_the_list_still_does():
  rail, near = lead(-5.8, 4.0), lead(-3.5, 9.0, v=V)
  assert side_veto(car(), radar(rail), "right")
  assert not side_veto(car(), cars_beside(radar(rail), V, model()), "right")
  both = cars_beside(radar(rail, near), V, model())
  assert both.leadRight is near and side_veto(car(), both, "right")
  assert both.leadOne.status is False  # everything else unchanged


def test_unreadable_model_changes_nothing():
  r = radar(lead(-5.8))
  assert cars_beside(r, V, None) is r and cars_beside(r, V, NS()) is r
