import pytest

from openpilot.common.auto_overtake_params import (BOOST_KEYS, MIGRATED_KEY, SPEED_DIFF_KEYS, SPEED_DIFF_MIGRATED_KEY,
                                                  migrate_auto_overtake_params)


class Params:
  def __init__(self, **values):
    self.values = values

  def get(self, key):
    return self.values.get(key)

  def get_int(self, key):
    return self.values.get(key, 0)

  def get_bool(self, key):
    return self.values.get(key, False)

  def put_int(self, key, value):
    self.values[key] = value

  put_bool = put_int


@pytest.mark.parametrize("key", BOOST_KEYS)
@pytest.mark.parametrize("stored,expected", [(None, None), (0, 0), (3, 3), (5, 0), (10, 0), (15, 15), (20, 20)])
def test_only_a_former_default_is_replaced(key, stored, expected):
  params = Params(**({} if stored is None else {key: stored}))
  migrate_auto_overtake_params(params)
  assert params.get(key) == expected and params.get_bool(MIGRATED_KEY)


@pytest.mark.parametrize("key", BOOST_KEYS)
@pytest.mark.parametrize("chosen", [5, 10])
def test_a_boost_chosen_afterwards_stays(key, chosen):
  params = Params(**{key: 10})
  migrate_auto_overtake_params(params)
  params.put_int(key, chosen)
  migrate_auto_overtake_params(params)
  assert params.get(key) == chosen


@pytest.mark.parametrize("key", SPEED_DIFF_KEYS)
@pytest.mark.parametrize("stored,expected", [(None, None), (3, 3), (5, 4), (7, 7)])
def test_the_former_speed_difference_is_replaced_once(key, stored, expected):
  params = Params(**({MIGRATED_KEY: True} | ({} if stored is None else {key: stored})))
  migrate_auto_overtake_params(params)
  assert params.get(key) == expected and params.get_bool(SPEED_DIFF_MIGRATED_KEY)
  params.put_int(key, 5)
  migrate_auto_overtake_params(params)
  assert params.get(key) == 5
