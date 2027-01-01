"""lfa2: 모던 화면이 안 뜨고 구버전 화면으로 부팅되는 것을 줄인다. renderer_select 가 고르기 직전에 한 번 부른다.

renderer_select 는 모던 화면을 그린 지 5분 안에 전원이 끊기면 화면 탓으로 보고 다음 부팅을 구버전으로 하고, 두 번 이어지면
설정을 다시 쓸 때까지 구버전에 머문다. 차에서는 짧게 타고 시동을 끄는 것이 보통이라 그 기록만으로는 탓할 수 없다. 여기서는
- 그리다가 꺼진 것은 이어서 세 번째부터만 실패로 둔다.
- 계속 막힌 상태가 되면 구버전으로 한 번 부팅한 뒤 다시 시도한다.
- 한 부팅 안에서 화면이 죽으면 한 번은 다시 시도한다.
정말 모던 화면 때문에 꺼지는 기기도 세 번에 한 번은 구버전으로 떠서 업데이트할 수 있다.
"""
import os
from pathlib import Path

from openpilot.selfdrive.ui import renderer_select as select

MAX_POWER_OFFS = 3


def _path() -> Path:
  return select.store() / 'onroad_native.retry.json'


def _gone(pid_file: Path) -> bool:
  """A UI process that had the modern screen ended without giving it back."""
  try:
    pid = int(pid_file.read_text())
  except FileNotFoundError:
    return False
  except (OSError, ValueError):
    return True
  return pid == os.getpid() or not Path(f'/proc/{pid}').exists()


def _forgive(failures) -> list[str]:
  boot, notes = failures._boot, []
  if not boot:
    return notes
  own, history = failures._read(_path()), failures._read(failures._history_path)
  before, known = dict(own), dict(history)
  own['toggle'] = failures._toggle

  drawing = history.get('drawing')
  if drawing not in (None, boot):
    own['offs'] = own.get('offs', 0) + 1
    if own['offs'] < MAX_POWER_OFFS:
      history.pop('drawing')
      notes.append(f'the power went off while it was drawing ({own["offs"]})')
    else:
      own['offs'] = 0
  elif own.get('boot') != boot:
    own['offs'] = 0
  own['boot'] = boot

  if history.get('deaths', 0) >= select.MAX_DEVICE_DEATHS or history.get('boots', 0) >= select.MAX_FAILED_BOOTS:
    if own.setdefault('blocked', boot) != boot:
      for key in ('deaths', 'boots', 'failed'):
        history.pop(key, None)
      own.pop('blocked')
      notes.append('blocked, and one boot with the other screen is over')
  else:
    own.pop('blocked', None)

  if history != known:
    select._write_json(failures._history_path, history, sync=True)
  if own != before:
    select._write_json(_path(), own, sync=True)
  return notes


def _retry_now(failures) -> list[str]:
  """One more try after the first failure of this boot."""
  own = failures._read(_path())
  if not failures._boot or own.get('retried') == failures._boot:
    return []
  if _gone(select.RUNNING):
    failures.record('the UI process died', display_lost=True)
  state = failures._read(select.BOOT_STATE)
  history = failures._read(failures._history_path)
  # a boot that starts with the old screen because of the last one stays there
  if not state.get('failed') or history.get('failed') != failures._boot:
    return []
  select._write_json(_path(), own | {'toggle': failures._toggle, 'retried': failures._boot}, sync=True)
  select._write_json(select.BOOT_STATE, state | {'failed': ''})
  return [f'once more in this boot: {state["failed"]}']


def prepare() -> None:
  if select._requested_by_env() is not None or not select.native_requested():
    return
  from openpilot.common.swaglog import cloudlog
  try:
    failures = select.Failures()
    for note in _forgive(failures) + _retry_now(failures):
      cloudlog.warning(f'onroad renderer: trying native again: {note}')
  except Exception as e:
    cloudlog.warning(f'onroad renderer: no second try: {e}')
