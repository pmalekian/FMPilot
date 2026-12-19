"""FM Pilot: ManagerProcess.stop(block=False) never waits (ensure_running calls it every manager loop)."""
import os
import signal
import time
from multiprocessing import Process

from openpilot.system.manager.process import ManagerProcess


def _stubborn(ready):
  signal.signal(signal.SIGINT, signal.SIG_IGN)   # ignores the stop signal, like a process stuck in a slow close
  ready.set()
  while True:
    time.sleep(0.05)


class _Proc(ManagerProcess):
  name = "fm_test_stubborn"

  def start(self) -> None:
    from multiprocessing import Event
    ready = Event()
    self.proc = Process(target=_stubborn, args=(ready,), daemon=True)
    self.proc.start()
    assert ready.wait(5.0)                        # the handler is in place before any test signals it


def test_second_nonblocking_stop_does_not_wait_and_escalates():
  p = _Proc()
  p.start()
  try:
    t0 = time.monotonic()
    assert p.stop(block=False) is None          # first call: SIGINT, returns at once
    assert p.stop(block=False) is None          # second call used to join for up to 5 s
    assert time.monotonic() - t0 < 0.5
    assert p.shutting_down and p.proc.exitcode is None
    p.shutdown_start -= 6.0                     # as if 6 s had passed: escalate to SIGKILL, still not waiting
    t1 = time.monotonic()
    assert p.stop(block=False) is None
    assert time.monotonic() - t1 < 0.5
    deadline = time.monotonic() + 3.0
    while p.proc.exitcode is None and time.monotonic() < deadline:
      time.sleep(0.02)
    assert p.proc.exitcode == -signal.SIGKILL
    p.stop(block=False)                          # reaps it
    assert p.proc is None and not p.shutting_down
  finally:
    if p.proc is not None and p.proc.exitcode is None:
      os.kill(p.proc.pid, signal.SIGKILL)


def test_blocking_stop_unchanged():
  p = _Proc()
  p.start()
  t0 = time.monotonic()
  ret = p.stop(block=True)                       # SIGINT ignored -> 5 s join -> SIGKILL, as before
  assert ret == -signal.SIGKILL and time.monotonic() - t0 >= 4.9
  assert p.proc is None
