from types import SimpleNamespace
import unittest

from opendbc.car import structs
from openpilot.starpilot.car.ford.bluepilot import RADAR_MAX_AGE_NS, _extract_radar_leads
from openpilot.starpilot.longitudinal.extension import LongitudinalContext, LongitudinalExtension
from openpilot.starpilot.longitudinal.inputs import LongitudinalInputs
from openpilot.starpilot.longitudinal.toyota_output_policy import Lead

LongCtrlState = structs.CarControl.Actuators.LongControlState


class TestFordPcmResumeGuard(unittest.TestCase):
  def _ford_cp(self):
    return structs.CarParams(brand="ford", openpilotLongitudinalControl=True, autoResumeSng=True)

  def _standstill_cs(self):
    cs = structs.CarState(vEgo=0.0, standstill=True, canValid=True)
    cs.cruiseState.available = True
    cs.cruiseState.enabled = True
    cs.cruiseState.standstill = True
    cs.gearShifter = structs.CarState.GearShifter.drive
    return cs

  def test_fails_closed_without_fresh_leads_and_blocks_stopped_close_lead(self):
    ext = LongitudinalExtension(self._ford_cp())
    self.assertTrue(ext.ford_pcm_resume)
    cs = self._standstill_cs()

    for empty_leads in (None, ()):
      for _ in range(20):
        state = ext.transition(LongCtrlState.stopping, LongCtrlState.stopping, True, cs, 0.5, False,
                               (-3.5, 2.0), context=LongitudinalContext(leads=empty_leads))
        self.assertEqual(state, LongCtrlState.stopping)

    stopped_lead = Lead(present=True, distance_m=4.0, lateral_m=0.0, speed_mps=0.0, accel_mps2=0.0)
    clear_lead = Lead(present=False, distance_m=0.0, lateral_m=0.0, speed_mps=0.0, accel_mps2=0.0)
    for _ in range(20):
      state = ext.transition(LongCtrlState.stopping, LongCtrlState.stopping, True, cs, 0.5, False,
                             (-3.5, 2.0), context=LongitudinalContext(leads=(stopped_lead, clear_lead)))
      self.assertEqual(state, LongCtrlState.stopping)

    malformed = SimpleNamespace(present=True)
    for _ in range(20):
      state = ext.transition(LongCtrlState.stopping, LongCtrlState.stopping, True, cs, 0.5, False,
                             (-3.5, 2.0), context=LongitudinalContext(leads=(malformed, clear_lead)))
      self.assertEqual(state, LongCtrlState.stopping)

    ctx_clear = LongitudinalContext(leads=(clear_lead, clear_lead))
    cs_fcw = self._standstill_cs()
    cs_fcw.stockFcw = True
    for _ in range(20):
      state = ext.transition(LongCtrlState.stopping, LongCtrlState.stopping, True, cs_fcw, 0.5, False,
                             (-3.5, 2.0), context=ctx_clear)
      self.assertEqual(state, LongCtrlState.stopping)

    for _ in range(11):
      state = ext.transition(LongCtrlState.stopping, LongCtrlState.stopping, True, cs, 0.5, False,
                             (-3.5, 2.0), context=ctx_clear)
      self.assertEqual(state, LongCtrlState.stopping)
    state = ext.transition(LongCtrlState.stopping, LongCtrlState.stopping, True, cs, 0.5, False,
                           (-3.5, 2.0), context=ctx_clear)
    self.assertEqual(state, LongCtrlState.pid)

  def test_extract_radar_leads_enforces_freshness_window(self):
    now_ns = 10_000_000_000
    clear_rs = SimpleNamespace(
      radarErrors=SimpleNamespace(canError=False, radarFault=False, wrongConfig=False, radarUnavailableTemporary=False),
      leadOne=SimpleNamespace(present=False, dRel=0.0, vRel=0.0, vLead=0.0),
      leadTwo=SimpleNamespace(present=False, dRel=0.0, vRel=0.0, vLead=0.0),
    )

    class FakeRadarSM:
      def __init__(self, msg_ns, recv_s, *, seen=True, alive=True, valid=True):
        self.seen = {"radarState": seen}
        self.alive = {"radarState": alive}
        self.valid = {"radarState": valid}
        self.logMonoTime = {"radarState": msg_ns}
        self.recv_time = {"radarState": recv_s}

      def __getitem__(self, key):
        return clear_rs

    fresh_sm = FakeRadarSM(now_ns - 40_000_000, (now_ns - 20_000_000) / 1e9)
    self.assertEqual(_extract_radar_leads(fresh_sm, now_ns=now_ns), (True, None, None))

    stale_msg_sm = FakeRadarSM(now_ns - RADAR_MAX_AGE_NS - 1, (now_ns - 20_000_000) / 1e9)
    self.assertEqual(_extract_radar_leads(stale_msg_sm, now_ns=now_ns), (False, None, None))

    stale_recv_sm = FakeRadarSM(now_ns - 20_000_000, (now_ns - RADAR_MAX_AGE_NS - 1_000_000) / 1e9)
    self.assertEqual(_extract_radar_leads(stale_recv_sm, now_ns=now_ns), (False, None, None))

    missing_ts_sm = FakeRadarSM(None, None)
    self.assertEqual(_extract_radar_leads(missing_ts_sm, now_ns=now_ns), (False, None, None))

  def test_longitudinal_inputs_populates_ford_standstill_leads(self):
    cs = self._standstill_cs()
    stopped_lead = Lead(present=True, distance_m=4.0, lateral_m=0.0, speed_mps=0.0, accel_mps2=0.0)
    inputs = LongitudinalInputs.__new__(LongitudinalInputs)
    for name in (
      'ev9_long_enabled', 'blended_longitudinal_enabled', 'toyota_sienna_replay',
      'toyota_sienna_production', 'toyota_corolla_stop', 'toyota_pedal_resume',
      'ioniq6_start_enabled', 'gm_start_enabled', 'gm_volt_enabled', 'gm_euv_enabled',
      'bolt_cruise_settle', 'gm_cc_enabled', 'gm_cc_stop_enabled', 'gm_ascm_enabled',
      'gm_suburban_enabled', 'force_stop_distance_braking', 'takeoff_enabled',
    ):
      setattr(inputs, name, False)
    inputs.ford_pcm_resume = True
    inputs.gm_cc_evidence = None

    class FakeSM:
      def __getitem__(self, key):
        return {"carState": cs, "selfdriveState": SimpleNamespace(experimentalMode=False)}[key]

      def all_checks(self, _):
        return True

    inputs.messages = lambda: FakeSM()
    inputs._ford_leads = lambda: (stopped_lead,)
    self.assertIn('radarState', inputs.optional_services)
    ctx = inputs._vehicle_context(True)
    self.assertEqual(ctx.leads, (stopped_lead,))

  def test_issue33_experimental_standstill_releases_on_brisk_departing_radar_lead(self):
    """Issue #33 regression: when Chronos E2E hesitates at standstill (shouldStop=True, a_e2e=-0.6)
    behind a briskly departing radar+vision lead (even > 4 m/s, > 14 m, mpc.source=cruise, and during
    0->3 m/s rollout), evaluate_experimental_radar_pullup releases standstill cleanly while staying
    stopped on hard E2E stops (<= -1.0), close stopped leads, ForceStop holds, or off-lane leads."""
    from openpilot.cereal import log
    from openpilot.starpilot.longitudinal.lead_coast import evaluate_experimental_radar_pullup

    src = log.LongitudinalPlan.LongitudinalPlanSource

    def eval_case(*, standstill=True, v_ego=0.0, d_rel=18.0, v_lead=6.0, a_lead=0.5, y_rel=0.0,
                  e2e_a=-0.6, e2e_stop=True, mpc_a=0.8, mpc_source=src.cruise, launch_active=False,
                  force_stop=False, lead_two=None):
      lead_one = SimpleNamespace(present=True, radar=True, modelProb=0.95, dRel=d_rel,
                                 vLead=v_lead, aLeadK=a_lead, yRel=y_rel)
      return evaluate_experimental_radar_pullup(
        openpilot_longitudinal=True, radar_unavailable=False, radar_temp_unavail=False,
        mpc_solution_status=0, mpc_source=mpc_source, fcw=False, force_stop_blocked=force_stop,
        reset_state=False, brake_pressed=False, gas_pressed=False, standstill=standstill, v_ego=v_ego,
        output_a_target_mpc=mpc_a, output_should_stop_mpc=False, cruise_should_stop=False,
        output_a_target_e2e=e2e_a, output_should_stop_e2e=e2e_stop,
        lead_one=lead_one, lead_two=lead_two, launch_active=launch_active,
      )

    # 1. Briskly departing lead (18 m, 6 m/s, mpc.source=cruise) while E2E holds -0.6 / shouldStop=True -> releases!
    pullup, latched = eval_case(standstill=True, v_ego=0.0, d_rel=18.0, v_lead=6.0, mpc_source=src.cruise)
    self.assertTrue(pullup)
    self.assertTrue(latched)

    # 2. Next tick: rolling out at 0.8 m/s while E2E still hesitates -> keeps launching cleanly!
    pullup_roll, latched_roll = eval_case(standstill=False, v_ego=0.8, d_rel=20.0, v_lead=7.0,
                                          mpc_source=src.cruise, launch_active=latched)
    self.assertTrue(pullup_roll)
    self.assertTrue(latched_roll)

    # 3. Duplicate leadTwo at identical dRel (jitter <= 0.5 m) does not falsely block departure!
    dup_l2 = SimpleNamespace(present=True, dRel=17.9)
    pullup_dup, _ = eval_case(standstill=True, d_rel=18.0, v_lead=6.0, lead_two=dup_l2)
    self.assertTrue(pullup_dup)

    # 4. Distinct closer cut-in leadTwo DOES veto!
    cutin_l2 = SimpleNamespace(present=True, dRel=10.0)
    pullup_cutin, _ = eval_case(standstill=True, d_rel=18.0, v_lead=6.0, lead_two=cutin_l2)
    self.assertFalse(pullup_cutin)

    # 5. Hard E2E stop (<= -1.0), ForceStop, off-lane turning lead (|yRel| >= 1.1 m), and close stopped lead veto!
    self.assertFalse(eval_case(e2e_a=-1.2)[0])
    self.assertFalse(eval_case(force_stop=True)[0])
    self.assertFalse(eval_case(d_rel=12.0, v_lead=4.0, y_rel=1.4)[0])
    self.assertFalse(eval_case(d_rel=4.8, v_lead=0.0, a_lead=0.0, mpc_source=src.lead0)[0])
    # Rolling without prior standstill latch (approaching intersection at 2 m/s behind departing car) never arms!
    self.assertFalse(eval_case(standstill=False, v_ego=2.0, d_rel=18.0, v_lead=6.0, launch_active=False)[0])


if __name__ == '__main__':
  unittest.main()
