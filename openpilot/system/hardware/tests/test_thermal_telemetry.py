import threading
import time
import unittest

from openpilot.system.hardware.thermal_telemetry import ThermalTelemetry


class TestThermalTelemetry(unittest.TestCase):
  def test_returns_fresh_reading_and_holds_last_value_during_kernel_stall(self):
    now = [1.0]
    entered, release, end = threading.Event(), threading.Event(), threading.Event()
    calls = []

    def read():
      calls.append(1)
      if len(calls) == 1:
        return {"cpuTempC": [55.0, 56.0], "gpuTempC": [54.0], "memoryTempC": 50.0, "pmicTempC": [48.0]}
      entered.set()
      release.wait()
      return {"cpuTempC": [58.0, 59.0], "gpuTempC": [57.0], "memoryTempC": 52.0, "pmicTempC": [49.0]}

    telemetry = ThermalTelemetry(read, 0.01, lambda: now[0])
    worker = threading.Thread(target=telemetry.run, args=(end,), daemon=True)
    worker.start()
    try:
      self.assertTrue(telemetry.wait_ready(1.0))
      self.assertTrue(entered.wait(1.0))
      # Simulate a 4.65 s QCOM thermal sysfs stall: value() must return immediately with last valid temps
      now[0] = 5.65
      start = time.monotonic()
      for _ in range(500):
        snap = telemetry.value()
        self.assertEqual(snap["cpuTempC"], [55.0, 56.0])
        self.assertEqual(snap["memoryTempC"], 50.0)
      self.assertLess(time.monotonic() - start, 0.5)
      self.assertEqual(len(calls), 2)
      # Unblock kernel read: fresh temps arrive
      now[0] = 6.0
      release.set()
      deadline = time.monotonic() + 1.0
      while time.monotonic() < deadline and telemetry.value().get("memoryTempC") != 52.0:
        time.sleep(0.01)
      self.assertEqual(telemetry.value()["memoryTempC"], 52.0)
    finally:
      end.set()
      release.set()
      worker.join(1.0)
    self.assertFalse(worker.is_alive())

  def test_exception_preserves_last_good_reading_and_recovers(self):
    end = threading.Event()
    calls = []

    def read():
      calls.append(1)
      if len(calls) == 1:
        return {"memoryTempC": 61.0}
      if len(calls) == 2:
        raise OSError("sysfs read error")
      end.set()
      return {"memoryTempC": 62.0}

    telemetry = ThermalTelemetry(read, 0.005)
    telemetry.run(end)
    self.assertEqual(len(calls), 3)
    self.assertEqual(telemetry.value(), {"memoryTempC": 62.0})

  def test_empty_before_first_read_and_stopped_worker_does_not_read(self):
    end = threading.Event()
    end.set()

    def read():
      self.fail("read after shutdown")

    telemetry = ThermalTelemetry(read, 0.5)
    self.assertEqual(telemetry.value(), {})
    telemetry.run(end)


if __name__ == "__main__":
  unittest.main()
