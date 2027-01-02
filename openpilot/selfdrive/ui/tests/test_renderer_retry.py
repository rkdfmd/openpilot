"""lfa2: the modern screen comes back by itself (renderer_retry)."""
import pytest

from openpilot.selfdrive.ui import renderer_retry as retry
from openpilot.selfdrive.ui import renderer_select as rs
from openpilot.selfdrive.ui.tests.test_renderer_select import device, host  # noqa: F401


def start():
  rs._active = False
  retry.prepare()
  return rs.load_native() == 'host'


def drive(device, host, boot, off_while_drawing=True):  # noqa: F811
  device.reboot(boot)
  modern = start()
  if modern:
    host[-1].drawing(True)
    if not off_while_drawing:
      host[-1].finish()
  return modern


def test_ignition_off_soon_after_the_start_keeps_the_modern_screen(device, host):  # noqa: F811
  assert all(drive(device, host, f'b{i}') for i in range(3))


def test_without_it_the_next_boot_has_the_old_screen(device, host, monkeypatch):  # noqa: F811
  monkeypatch.setattr(retry, 'prepare', lambda: None)
  assert [drive(device, host, f'b{i}') for i in range(3)] == [True, False, True]


def test_always_going_off_gives_the_old_screen_every_fourth_boot_and_never_for_good(device, host):  # noqa: F811
  seen = [drive(device, host, f'b{i}') for i in range(40)]
  assert seen[:4] == [True, True, True, False]
  assert not any(seen[i:i + 5] == [True] * 5 for i in range(36))   # can always be updated
  assert not any(seen[i:i + 3] == [False] * 3 for i in range(38))  # and is never stuck


def test_a_normal_end_forgets_earlier_power_offs(device, host):  # noqa: F811
  for i in range(8):
    assert drive(device, host, f'a{i}')
    assert drive(device, host, f'b{i}')
    assert drive(device, host, f'c{i}', off_while_drawing=False)


def test_one_more_try_after_a_crash_in_the_same_boot(device, host):  # noqa: F811
  assert start()
  host[-1].drawing(True)
  rs.RUNNING.write_text('999999999')  # that process is gone
  assert start() and device.resets == 1
  host[-1].drawing(True)
  host[-1].record('broken')
  assert not start() and not start()
  device.reboot('boot-2')
  assert start()


def test_a_permanent_block_ends_after_one_boot(device, host):  # noqa: F811
  failures = rs.Failures()
  rs._write_json(failures._history_path, {'toggle': failures._toggle, 'commit': failures._commit, 'boots': rs.MAX_FAILED_BOOTS,
                                             'tried': 'x', 'failed': 'x', 'reason': 'r'})
  assert not start()
  device.reboot('boot-2')
  assert start()


def test_nothing_is_missing_in_renderer_select(device, host):  # noqa: F811
  """prepare() goes on without a second try after an error: a name that upstream drops would bring the old screen back unnoticed."""
  for boot in ('a', 'b', 'c', 'd'):
    drive(device, host, boot)
  assert not [line for line in device.logs if 'no second try' in line]


def test_a_new_version_starts_modern_at_once(device, host):  # noqa: F811
  for boot in ('a', 'b', 'c'):
    drive(device, host, boot)
  device.commit = 'b' * 40
  assert drive(device, host, 'updated')


def test_a_running_screen_is_left_alone(device, host):  # noqa: F811
  rs.RUNNING.write_text('1')
  assert not start() and rs.RUNNING.read_text() == '1' and not rs.BOOT_STATE.exists()


@pytest.mark.parametrize('value, env', [(0, None), (1, 'legacy'), (0, 'native')])
def test_off_and_forced_choices_touch_nothing(device, host, monkeypatch, tmp_path, value, env):  # noqa: F811
  device.value = value
  if env:
    monkeypatch.setenv(rs.ENV, env)
  retry.prepare()
  assert not (tmp_path / 'store').exists()


def test_a_disk_error_does_not_stop_the_screen(device, host, monkeypatch):  # noqa: F811
  monkeypatch.setattr(retry, '_forgive', lambda f: 1 / 0)
  assert start()
