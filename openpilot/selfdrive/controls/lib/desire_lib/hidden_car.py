"""A car beside us that no sensor shows, for lfa2 AutoOvertake and route-guided lane changes.

The front radar loses a neighbour a few metres ahead of our bumper, and the blind-spot sensor reports it only from about
the middle of our car on, later still when we are the faster one. At nearly our speed a car stays in between for a long
time: there "nothing beside us" only means "nothing seen". It is remembered until a sensor shows it again, until it must
have come out of there at its last known speed, or for a minute at most: three while we hold our speed. Cars whose corner radar works have no such gap.

Positions are those of its rear end, in metres ahead of our front bumper.
"""
import math

RANGE_M = 40.0          # follow the nearest car from here on
CLOSE_M = 12.0          # lost by the radar at this distance or less, it may be right beside us
DROPOUT_S = 1.0         # farther away, the sensors have only lost it for a moment
BEHIND_M = -12.0        # here it is out of the gap even if the blind-spot sensor never reported it
SAME_CAR_M = 6.0        # the next car in that lane cannot be this close behind or ahead of it
AWAY_M = 4.6            # this far to the side of our path it is on its way into the lane beyond, or comes from there
STATIONARY_MPS = 3.0    # guardrails and signs
BSD_FRONT_M = -1.5      # the blind spot starts here
BSD_LENGTH_M = 14.0     # and this is the way of a car through all of it
BSD_FLICKER_S = 1.0
OUT_M = 9.0             # a car that drives out at the front is here at the latest when the sensor lets go of it
REAR_M = 12.0           # the rear distance of a car that has just fallen back out of the blind spot; it reaches 25 m
REAR_INSIDE_M = 7.0     # and the one that it had in there; the next car behind has never been that close
REAR_JUMP_M = 3.0
REAR_LATE_S = 1.0
PASSES_US_S = 0.3       # no car gets past us in less time than this
SURE_MPS = 2.0          # the sensor may never report a car that we overtake faster than this
BSD_ONLY_MPS = 3.5      # without rear distances it does not do so every time: rely on it no farther than this
REPORTS_MAX_MPS = 5.5   # a car that we overtake faster than this cannot take up our speed before it is behind us
TAKE_UP_MPS2 = 1.5      # nor does one that would have to speed up harder than this
DRIFT_MPS = 0.5         # it does not keep its speed exactly
TREND_S = 1.0           # it was speeding up before we lost sight of it: assume that it goes on up to our speed
TREND_MIN = 0.3         # m/s2
STAYS_MPS = 4.7         # on average slower than this through the blind spot, it may stop beside us (braking at 1 m/s2)
LIMIT_S = 60.0
STEADY_LIMIT_S = 180.0   # two cars that both hold their speed can stay side by side much longer
STEADY_MPS = 2.0        # our own speed has varied by less than this
BRIEF_S = 0.15          # no car turns up right beside us and is gone again in less time: a wrong radar point
UNSURE_S = 30.0         # it has probably left, and the sensors of this car did not show it


class HiddenCar:
  """One side. `hidden`: a car was right beside us and nothing has shown yet that it is gone."""
  def __init__(self, steady_limit=LIMIT_S):
    self.steady_limit = steady_limit  # a pass can wait longer than a route-guided change before its exit
    self.last = -math.inf
    self.last_v = 0.0
    self.reports_mps = 0.0      # the sensors at the back of this car have shown one that we overtook this fast
    self.reset()

  def reset(self):
    """We are in another lane."""
    # [position, speed, to the side, speed before, position when the speed was measured] of the nearest one ahead, followed on
    self.car = None
    self.seen = -math.inf
    self.first, self.freed = -math.inf, False  # since then, and whether it ended the wait for a hidden one
    self.came_out = False       # it was first seen close to us, not coming nearer from farther ahead
    self.inside = None          # [position, speed] of a car in the blind spot
    self.bsd = False
    self.bsd_since = 0.0
    self.rear = self.rear_min = math.inf  # distance of the nearest car behind, now and at the least
    self.rear_at = -math.inf    # a car was close behind at this time
    self.behind_at = -math.inf  # the one in the blind spot was still behind our car
    self.ghost = None           # [position, speed] of the hidden one
    self.gain = 0.0             # it was speeding up by this much, m/s2
    self.since = 0.0
    self.left_bsd = False       # it came out of the blind spot
    self.stays = False          # so slowly that it may have stopped beside us
    self.keeps_up = False       # it can have taken up our speed before the blind spot
    self.limit = LIMIT_S
    self.speeds = (0.0, 0.0)    # our slowest and fastest since then
    self.lost_slower = 0.0      # and by how much it was slower than us

  @property
  def hidden(self):
    return self.ghost is not None

  def _hide(self, now, position, speed, gain=0.0, left_bsd=False, stays=False, keeps_up=False, limit=LIMIT_S):
    self.ghost, self.since, self.gain, self.limit = [position, speed], now, gain, limit
    self.left_bsd, self.stays, self.keeps_up = left_bsd, stays, keeps_up
    self.speeds = (math.inf, -math.inf)
    self.lost_slower = self.last_v - speed

  def update(self, now, v_ego, ahead, bsd, rear=0.0, front=0.0, lead=None, radar_ok=True):
    """ahead: (distance, relative speed[, distance to the side of our path]) of the cars seen in that lane; rear, front:
    corner distances of the car itself, 0 = nothing; lead: (distance, speed) of the car ahead in our own lane."""
    elapsed, self.last = min(max(now - self.last, 0.0), 0.5), now
    if not math.isfinite(v_ego):
      return
    self.last_v = v_ego
    for car in (self.car, self.inside, self.ghost):
      if car:
        car[0] += (car[1] - v_ego) * elapsed
    if self.inside and self.bsd:
      self.inside[0] = min(max(self.inside[0], BSD_FRONT_M - BSD_LENGTH_M), BSD_FRONT_M)
    if self.ghost and self.ghost[1] < v_ego:
      self.ghost[1] = min(self.ghost[1] + self.gain * elapsed, v_ego)
    cars = [(d, v_ego + vr, abs(side[0]) if side else 0.0, d) for d, vr, *side in ahead
            if math.isfinite(d) and math.isfinite(vr) and 0.0 <= d < RANGE_M and v_ego + vr > STATIONARY_MPS]
    if 0.0 < front < CLOSE_M and not any(d < CLOSE_M for d, *_ in cars):
      cars.append((front, self.car[1] if self.car else v_ego, 0.0, None))  # it sees closer than the radar, without a speed
    # Only a car that turns up close ahead has come out of the gap. Another one may well close in from farther ahead.
    lost, appeared = self._follow_car(now, elapsed, v_ego, min(cars, default=None), radar_ok)
    # Turning up close behind where no car was, it was beside us before. Right after a nearer one it is the next car.
    turned_up = 0.0 < rear < REAR_M and now - self.rear_at > DROPOUT_S
    if 0.0 < rear < REAR_M + REAR_JUMP_M:
      self.rear_at = now
    self.rear_min = 0.0 if turned_up else min(self.rear_min, rear) if abs(rear - self.rear) < REAR_JUMP_M else rear
    self.rear = rear if rear > 0.0 else math.inf
    fell_back = 0.0 < rear < REAR_M and self.rear_min < REAR_INSIDE_M
    if fell_back:
      self.behind_at = now
    if turned_up:
      self._learn(v_ego, rear)
    self._follow_ghost(now, v_ego, appeared or turned_up or fell_back and self.left_bsd and now - self.since < REAR_LATE_S)

    if lost and lost[2] < AWAY_M and not self._moved_in_front(lost, lead):
      gain = (lost[1] - lost[3]) / TREND_S
      gain = gain if gain > TREND_MIN else 0.0
      slower = v_ego - lost[1]
      self._hide(now, lost[0], lost[1], gain, keeps_up=slower <= 0.0 or slower ** 2 <= 2 * TAKE_UP_MPS2 * (lost[4] - BSD_FRONT_M),
                 limit=LIMIT_S if gain or rear > 0.0 or slower < SURE_MPS else UNSURE_S)
    if bsd:
      flicker = self.left_bsd and now - self.since < BSD_FLICKER_S
      # Another car may light it while the hidden one cannot have got there yet.
      other = self.ghost is not None and self.ghost[0] - DRIFT_MPS * (now - self.since) > BSD_FRONT_M + 1.0
      if not self.bsd and not flicker:
        # None: it comes from behind and has never shown its speed
        self.inside = [self.car[0], self.car[1]] if self.car and self.car[0] < CLOSE_M else None
        self.bsd_since = now
      if self.ghost and not other:
        if not flicker:
          self._learn(v_ego, rear)
          self.inside = self.ghost
        self.ghost = None
    # Dark while the car was still behind us: it has fallen back or changed lanes there.
    elif self.bsd and not self.ghost and now - self.behind_at > PASSES_US_S and not (self.car and self.came_out and self.car[0] < OUT_M):
      inside = self.inside
      if inside is None:
        inside = (BSD_FRONT_M, v_ego + BSD_LENGTH_M / max(now - self.bsd_since, 0.5))
      elif inside[0] > BSD_FRONT_M - BSD_LENGTH_M / 3 or inside[1] > v_ego + DRIFT_MPS:
        # Back out at the front, or we are the slower one by now: unless it was much slower than us a moment ago.
        inside = (BSD_FRONT_M, max(inside[1], min(v_ego, inside[1] + TAKE_UP_MPS2 * (now - self.bsd_since))))
      self._hide(now, *inside, left_bsd=True, stays=inside[1] - v_ego < STAYS_MPS, limit=LIMIT_S if rear > 0.0 else UNSURE_S)
    self.bsd = bsd

  def _follow_car(self, now, elapsed, v_ego, nearest, radar_ok):
    """The nearest car ahead: (the one just lost close to us, whether one has just turned up close to us)."""
    lost = None
    if self.car and radar_ok and (nearest is None or nearest[0] > self.car[0] + SAME_CAR_M):
      if self.car[0] >= CLOSE_M and now - self.seen < DROPOUT_S:
        return None, False
      brief = self.came_out and not self.freed and self.seen - self.first < BRIEF_S
      lost, self.car = self.car if self.car[0] < CLOSE_M and not brief else None, None
    if nearest is None:
      return lost, False
    same = self.car is not None and abs(nearest[0] - self.car[0]) <= SAME_CAR_M
    before = self.car[3] if same else nearest[1]
    if not same:
      self.first, self.freed = now, self.ghost is not None
      driven = (nearest[1] - v_ego) * (now - self.since) if self.ghost else 0.0  # the radar may take a while to see it
      self.came_out = lost is None and min(nearest[0], nearest[0] - driven) < CLOSE_M and nearest[2] < AWAY_M
    measured = nearest[0] if nearest[3] is not None or not same else self.car[4]
    self.car, self.seen = [*nearest[:3], before + (nearest[1] - before) * min(elapsed / TREND_S, 1.0), measured], now
    return lost, not same and self.came_out

  def _learn(self, v_ego, rear):
    """The sensors at the back show the hidden car: so they do report one that we overtake this fast."""
    if self.ghost and not self.left_bsd:
      self.reports_mps = max(self.reports_mps, min(v_ego - self.ghost[1], REPORTS_MAX_MPS if rear > 0.0 else BSD_ONLY_MPS))

  def _follow_ghost(self, now, v_ego, seen):
    if self.ghost is None:
      return
    self.speeds = (min(self.speeds[0], v_ego), max(self.speeds[1], v_ego))
    # Lost at the front and never reported at the back, though the sensors there do show such a car: it is still beside us.
    lasting = self.limit == LIMIT_S or not self.left_bsd and self.lost_slower <= self.reports_mps
    limit = max(self.steady_limit, self.limit) if lasting and self.speeds[1] - self.speeds[0] < STEADY_MPS else self.limit
    slack = DRIFT_MPS * (now - self.since)
    # The sensors at the back would have reported it on the way there: as they did not, the car keeps up with us.
    unreported = self.keeps_up and not self.left_bsd and v_ego - self.ghost[1] <= max(SURE_MPS, self.reports_mps)
    behind = self.ghost[0] + slack < BEHIND_M and not unreported
    ahead = self.ghost[0] - slack > CLOSE_M and not self.stays
    if seen or behind or ahead or now - self.since > limit:
      self.ghost = None

  @staticmethod
  def _moved_in_front(car, lead):
    return lead is not None and abs(lead[0] - car[0]) < 5.0 and abs(lead[1] - car[1]) < 2.0
