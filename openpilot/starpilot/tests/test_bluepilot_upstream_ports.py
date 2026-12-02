"""Unit tests for BluePilot PR ports (#229 Lincoln Navigator MK4, #171 AngleSmoother, #345/#71 Ford GPS, #170 Silent Radar)."""
from __future__ import annotations

import math
from pathlib import Path
import random
import tempfile
import unittest

from opendbc.bluepilot_lateral.core.angle_smoothing import (
  AngleSmoother,
  MENU_DEFAULT,
  MENU_MAX,
  MENU_MIN,
)
from opendbc.bluepilot_lateral.core.values_ext import (
  ANGLE_GAIN_CANFD_BOF_CARS,
  FORD_HOST_ONLY_PLATFORMS,
  FORD_NO_PINION_PLATFORMS,
)
from opendbc.car.ford.fingerprints import FW_VERSIONS, FW_VERSION_GROUPS
from opendbc.car.ford.radar_interface import RadarInterface
from opendbc.car.ford.values import (
  CAR as FORD,
  FORD_ANGLE_CARS,
  FORD_CANFD_CARS,
  FORD_NEXTEER_T3T6_CD6_CARS,
)
from opendbc.car.fw_versions import match_fw_to_car
from opendbc.car.gps import parse_ford_can_gps
from opendbc.car.structs import CarParams
from openpilot.starpilot.car.ford.angle_smoothing_prefs import (
  read_angle_smoothing_prefs,
  write_angle_smoothing_prefs,
)
from openpilot.starpilot.galaxy.aviator_review import FORD_ANGLE_FINGERPRINTS, FORD_VEHICLE_LABELS


class TestBluePilotNavigator229(unittest.TestCase):
  def test_lincoln_navigator_registered_across_aviatorpilot_tables(self):
    self.assertIn(FORD.LINCOLN_NAVIGATOR_MK4, FORD_CANFD_CARS)
    self.assertIn(FORD.LINCOLN_NAVIGATOR_MK4, FORD_ANGLE_CARS)
    self.assertIn(FORD.LINCOLN_NAVIGATOR_MK4, FORD_NEXTEER_T3T6_CD6_CARS)
    self.assertIn("LINCOLN_NAVIGATOR_MK4", FORD_HOST_ONLY_PLATFORMS)
    self.assertIn("LINCOLN_NAVIGATOR_MK4", FORD_NO_PINION_PLATFORMS)
    self.assertIn("LINCOLN_NAVIGATOR_MK4", ANGLE_GAIN_CANFD_BOF_CARS)
    self.assertIn("LINCOLN_NAVIGATOR_MK4", FORD_ANGLE_FINGERPRINTS)
    self.assertEqual(FORD_VEHICLE_LABELS["LINCOLN_NAVIGATOR_MK4"], "Lincoln Navigator MK4")

  def test_fw_version_groups_exact_match_and_mismatch_protection(self):
    Ecu = CarParams.Ecu
    CarFw = CarParams.CarFw
    # Valid 2023 Navigator pair matches LINCOLN_NAVIGATOR_MK4 exactly
    nav_2023_fw = [
      CarFw(ecu=Ecu.eps, address=0x730, subAddress=0, brand="ford", fwVersion=b"NL14-14D003-AE".ljust(24, b"\x00")),
      CarFw(ecu=Ecu.abs, address=0x760, subAddress=0, brand="ford", fwVersion=b"PL14-2D053-AB".ljust(24, b"\x00")),
      CarFw(ecu=Ecu.fwdRadar, address=0x764, subAddress=0, brand="ford", fwVersion=b"ML3T-14D049-AL".ljust(24, b"\x00")),
      CarFw(ecu=Ecu.fwdCamera, address=0x706, subAddress=0, brand="ford", fwVersion=b"RJ6T-14H102-BAH".ljust(24, b"\x00")),
    ]
    exact, matches = match_fw_to_car(nav_2023_fw, "5LMJJ2LT0PEL00001", allow_fuzzy=False, log=False)
    self.assertTrue(exact)
    self.assertEqual(matches, {FORD.LINCOLN_NAVIGATOR_MK4})

    # Cross-paired 2023 EPS + 2022 camera MUST NOT match Navigator (protected by FW_VERSION_GROUPS)
    mismatched_fw = [
      CarFw(ecu=Ecu.eps, address=0x730, subAddress=0, brand="ford", fwVersion=b"NL14-14D003-AE".ljust(24, b"\x00")),
      CarFw(ecu=Ecu.abs, address=0x760, subAddress=0, brand="ford", fwVersion=b"PL14-2D053-AB".ljust(24, b"\x00")),
      CarFw(ecu=Ecu.fwdRadar, address=0x764, subAddress=0, brand="ford", fwVersion=b"ML3T-14D049-AL".ljust(24, b"\x00")),
      CarFw(ecu=Ecu.fwdCamera, address=0x706, subAddress=0, brand="ford", fwVersion=b"ML3T-14H102-ABT".ljust(24, b"\x00")),
    ]
    _, mismatched = match_fw_to_car(mismatched_fw, "1FMJU1JT0NEL00001", allow_fuzzy=False, log=False)
    self.assertNotIn(FORD.LINCOLN_NAVIGATOR_MK4, mismatched)
    self.assertIn(FORD.LINCOLN_NAVIGATOR_MK4, FW_VERSION_GROUPS)
    self.assertIn(FORD.LINCOLN_NAVIGATOR_MK4, FW_VERSIONS)


class TestBluePilotAngleSmoothing171(unittest.TestCase):
  def test_stock_contract_passthrough(self):
    s = AngleSmoother(dt=0.05)
    s.configure(True, MENU_MIN)
    rng = random.Random(7)
    for _ in range(200):
      pred = rng.uniform(-0.01, 0.01)
      b = rng.uniform(0.0, 0.6)
      k = rng.uniform(0.0, 0.02)
      pa = rng.uniform(-0.5, 0.5)
      raw_ent = rng.random() < 0.5
      self.assertEqual(s.prediction(pred), pred)
      self.assertEqual(s.blend(b), b)
      self.assertEqual(s.kappa_schedule(k), k)
      self.assertEqual(s.wire(pa), pa)
      self.assertEqual(s.entering(rng.uniform(-0.001, 0.001), raw_ent), raw_ent)

    s.configure(False, MENU_MAX)
    self.assertFalse(s.active)
    self.assertEqual(s.kappa_schedule(0.004), 0.004)
    self.assertEqual(s.wire(0.0001), 0.0001)

  def test_curve_entry_fast_and_release_damped_at_both_20hz_and_100hz(self):
    for dt in (0.05, 0.01):
      for menu in (1.5, 1.8, MENU_MAX):
        s = AngleSmoother(dt=dt)
        s.configure(True, menu)
        s.kappa_schedule(0.0)
        out = 0.0
        for i in range(round(0.3 / dt)):
          out = s.kappa_schedule(0.004)
          if i == round(0.2 / dt) - 1:
            self.assertGreaterEqual(out, 0.80 * 0.004)
        self.assertGreaterEqual(out, 0.90 * 0.004)

      # Release decays slower at stronger setting
      outs = {}
      for menu in (1.5, MENU_MAX):
        s = AngleSmoother(dt=dt)
        s.configure(True, menu)
        s.kappa_schedule(0.004)
        for _ in range(round(0.4 / dt)):
          out = s.kappa_schedule(0.0)
        outs[menu] = out
      self.assertGreater(outs[MENU_MAX], outs[1.5])
      self.assertGreater(outs[1.5], 0.0)

  def test_wire_hold_suppresses_sub_lsb_dither_and_releases_on_real_step(self):
    s = AngleSmoother(dt=0.01)
    s.configure(True, 2.0)  # strength 1.0 -> hold band 0.0005 rad
    self.assertEqual(s.wire(0.0100), 0.0100)
    self.assertEqual(s.wire(0.0103), 0.0100)
    self.assertEqual(s.wire(0.0097), 0.0100)
    self.assertEqual(s.wire(0.0110), 0.0110)

  def test_mid_curve_enable_and_prefs_persistence(self):
    s = AngleSmoother(dt=0.05)
    s.configure(True, MENU_MIN)
    s.kappa_schedule(0.005)
    s.configure(True, 2.0)
    self.assertEqual(s.kappa_schedule(0.005), 0.005)

    with tempfile.TemporaryDirectory() as tmp:
      root = Path(tmp)
      self.assertEqual(read_angle_smoothing_prefs(root), (True, MENU_DEFAULT))
      saved = write_angle_smoothing_prefs(enabled=True, menu=1.8, storage_root=root)
      self.assertEqual(saved, {"enabled": True, "menu": 1.8})
      self.assertEqual(read_angle_smoothing_prefs(root), (True, 1.8))
      write_angle_smoothing_prefs(enabled=False, menu=99.0, storage_root=root)
      self.assertEqual(read_angle_smoothing_prefs(root), (False, MENU_MAX))


class TestBluePilotFordGpsAndRadar(unittest.TestCase):
  def _sample_ford_nav(self):
    nav1 = {
      "GpsHsphLattSth_D_Actl": 2, "GpsHsphLongEast_D_Actl": 2,
      "GPS_Latitude_Degrees": 40.0, "GPS_Longitude_Degrees": 110.0,
      "GPS_Latitude_Minutes": 0.0, "GPS_Latitude_Min_dec": 0.0,
      "GPS_Longitude_Minutes": 0.0, "GPS_Longitude_Min_dec": 0.0,
    }
    nav2 = {
      "GpsUtcYr_No_Actl": 2026, "GpsUtcMnth_No_Actl": 12, "GpsUtcDay_No_Actl": 2,
      "GPS_UTC_hours": 14, "GPS_UTC_minutes": 0, "GPS_UTC_seconds": 0,
      "Gps_B_Falt": 0, "GPS_Actual_vs_Infer_pos": 0,
    }
    nav3 = {
      "GPS_dimension": 2, "GPS_Speed": 30.0, "GPS_Heading": 90.0,
      "GPS_Vdop": 1.0, "GPS_Hdop": 1.0, "GPS_Sat_num_in_view": 9,
      "GPS_MSL_altitude": 1000.0,
    }
    return nav1, nav2, nav3

  def test_ford_gps_rejects_inferred_and_year_fault_and_floors_accuracy(self):
    nav1, nav2, nav3 = self._sample_ford_nav()
    good = parse_ford_can_gps(nav1, nav2, nav3)
    self.assertIsNotNone(good)
    self.assertTrue(good["hasFix"])
    self.assertGreaterEqual(good["horizontalAccuracy"], 10.0)
    self.assertGreaterEqual(good["verticalAccuracy"], 15.0)

    # Dead-reckoned / inferred APIM position must NOT claim hasFix
    nav2["GPS_Actual_vs_Infer_pos"] = 1
    inferred = parse_ford_can_gps(nav1, nav2, nav3)
    self.assertIsNotNone(inferred)
    self.assertFalse(inferred["hasFix"])

    # Ford raw-31 year fault (2041) must be rejected completely
    nav2["GPS_Actual_vs_Infer_pos"] = 0
    nav2["GpsUtcYr_No_Actl"] = 2041
    self.assertIsNone(parse_ford_can_gps(nav1, nav2, nav3))

    # 2D fix uses 100 m vertical accuracy
    nav2["GpsUtcYr_No_Actl"] = 2026
    nav3["GPS_dimension"] = 1
    fix_2d = parse_ford_can_gps(nav1, nav2, nav3)
    self.assertTrue(fix_2d["hasFix"])
    self.assertEqual(fix_2d["verticalAccuracy"], 100.0)

  def test_silent_radar_bus_detector_with_working_latch(self):
    # Minimal mock CANParser so we can exercise RadarInterface.update() cleanly without hardware
    class _SilentParser:
      can_valid = True
      def update(self, _can):
        return set()

    ri = RadarInterface.__new__(RadarInterface)
    ri.rcp = _SilentParser()
    ri.updated_messages = set()
    ri.trigger_msg = 0x3D7
    ri.radar_absent_cnt = 0
    ri.radar_working = False
    ri._radar_absent_logged = False

    # Stays quiet for 499 frames, trips wrongConfig at frame 500
    for _ in range(499):
      self.assertIsNone(ri.update([]))
    err = ri.update([])
    self.assertIsNotNone(err)
    self.assertTrue(err.errors.wrongConfig)

    # Once radar_working latches True, silent frames must NOT trigger wrongConfig
    ri.radar_working = True
    ri.radar_absent_cnt = 0
    for _ in range(600):
      self.assertIsNone(ri.update([]))


if __name__ == "__main__":
  unittest.main()
