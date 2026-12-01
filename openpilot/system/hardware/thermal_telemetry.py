"""Best-effort thermal sysfs telemetry, never a blocking dependency of hardwared's health publisher.

On QCOM cuatro (comma four / mici), reading kernel thermal zones (PMIC SPMI + I2C board sensors)
can occasionally stall in uninterruptible sleep for ~4.6 s while consuming ~3 ms CPU. Running
thermal reads in a single daemon worker thread ensures deviceState always publishes on cadence
(preventing false commIssue / commIssueAvgFreq cruise disengagements) while holding the last
known temperatures during transient stalls so fan control and thermal protection stay continuous.
"""
from collections.abc import Callable
import threading
import time
from typing import Any


class ThermalTelemetry:
  def __init__(
    self,
    read: Callable[[], dict[str, Any]],
    interval: float,
    clock: Callable[[], float] = time.monotonic,
    stale_warn_s: float = 10.0,
  ):
    self._read = read
    self._interval = interval
    self._clock = clock
    self._stale_warn_s = stale_warn_s
    self._sample: tuple[float, dict[str, Any]] | None = None
    self._ready = threading.Event()
    self._warned_stale = False

  def wait_ready(self, timeout: float = 0.5) -> bool:
    return self._ready.wait(timeout)

  def value(self) -> dict[str, Any]:
    sample = self._sample
    if sample is None:
      return {}
    age = self._clock() - sample[0]
    if age > self._stale_warn_s:
      if not self._warned_stale:
        self._warned_stale = True
        try:
          from openpilot.common.swaglog import cloudlog
          cloudlog.warning(f"hardwared thermal telemetry stale for {age:.1f}s; holding last reading")
        except Exception:
          pass
    else:
      self._warned_stale = False
    # Shallow copy so capnp message assignment never mutates our cached snapshot.
    return dict(sample[1])

  def run(self, end_event: threading.Event) -> None:
    # One worker, not one thread per timed-out read. A stuck kernel sysfs read
    # cannot spawn unbounded workers or stall hardwared's 2 Hz deviceState loop.
    while not end_event.is_set():
      started = self._clock()
      try:
        reading = self._read()
        if isinstance(reading, dict):
          self._sample = (started, dict(reading))
          self._ready.set()
      except Exception:
        pass
      if end_event.wait(self._interval):
        break
