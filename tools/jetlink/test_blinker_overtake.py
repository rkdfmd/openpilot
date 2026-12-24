"""AutoOvertake lamp request (autoTurnSignal) through the shared automatic indicator policy."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from blink_policy import AutomaticSignals, Policy  # noqa: E402


def test_pass_and_return_each_hold_one_lamp_request():
  automatic, policy = AutomaticSignals(), Policy()
  now, seen, held = 10., [], []
  # lead time + change left, passing, lead time + change right, back in lane
  for lane, seconds in ((None, 1.), ('left', 8.), (None, 12.), ('right', 8.), (None, 1.)):
    for _ in range(int(seconds / .05)):
      now += .05
      auto = automatic.update(now, 2, True, 0., 'none', 'fork right prepare', 'none', lane, use_travel=True, travel=(0, 0.), distance=500.)
      _, hold = policy.update(now, 2, True, [], 28., 0., 'drive', False, auto, True)
      hold = policy.acknowledged(now, hold['id'] if hold else None)
      held.append((lane, hold['direction'] if hold else None))
      if hold and hold['id'] not in seen:
        seen.append(hold['id'])
  assert all(lane == direction for lane, direction in held)
  assert len(seen) == 2


def test_mode_one_never_lights_a_lane_change():
  policy, automatic = Policy(), AutomaticSignals()
  for i in range(40):
    now = 10. + i * .05
    auto = automatic.update(now, 1, True, 0., 'none', 'none', 'none', 'left' if i > 5 else None, use_travel=True, travel=(0, 0.), distance=500.)
    _, hold = policy.update(now, 1, True, [], 28., 0., 'drive', False, auto, True)
    assert hold is None
