"""Exercise the real planner, MPC and Pre-AP controller without CAN transmission."""
import math
import time
import unittest
from types import SimpleNamespace as N
from unittest.mock import Mock, patch

import numpy as np
from cereal import messaging
from openpilot.selfdrive.controls.lib import longitudinal_planner as lp
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import LongitudinalMpc
from openpilot.selfdrive.controls.tests.test_preap_longcontrol import setup_controller
from openpilot.selfdrive.modeld.constants import ModelConstants


class Inputs(dict):
  def all_checks(self, service_list=None):
    return True


class TestCruiseGuard(unittest.TestCase):
  def scenario(self, experimental=False, preap=True):
    cp = N(brand="tesla" if preap else "honda", carFingerprint="TESLA_MODEL_S_PREAP" if preap else "OTHER",
           openpilotLongitudinalControl=True, pcmCruise=False, steerRatio=15., wheelbase=2.96,
           longitudinalActuatorDelay=.4, vEgoStopping=.1)
    sm = Inputs()
    for name in ("carState", "carControl", "controlsState", "selfdriveState", "radarState", "modelV2", "liveParameters"):
      sm[name] = getattr(messaging.new_message(name), name)
    sm.seen = dict.fromkeys(sm, True)
    sm.logMonoTime = dict.fromkeys(sm, time.monotonic_ns())
    sm["carState"].vEgo = 15.
    sm["carState"].vCruise = 54.
    sm["carControl"].longActive = True
    sm["carControl"].orientationNED = [0., 0., 0.]
    sm["controlsState"].longControlState = "pid"
    sm["selfdriveState"].enabled = True
    sm["selfdriveState"].experimentalMode = experimental
    sm["selfdriveState"].personality = "aggressive"
    model = sm["modelV2"]
    model.velocity.x = [15.] * len(ModelConstants.T_IDXS)
    model.position.x = [float(t * 15.) for t in ModelConstants.T_IDXS]
    model.meta.disengagePredictions.gasPressProbs = [.9, .9]
    params = N(get_bool=lambda key: key == "NAPAdaptiveAccel", get=lambda *args, **kw: 3)
    with patch.object(lp, "Params", return_value=params), patch.object(lp, "GradeDiagnostics"):
      planner = lp.LongitudinalPlanner(cp, init_v=15.)
    self.assertIs(type(planner.mpc), LongitudinalMpc)
    return planner, sm

  def test_stationary_lead_survives_corrupt_cruise_and_recovers(self):
    for exp in (False, True):
      for bad in (math.nan, math.inf, -math.inf):
        with self.subTest(experimental=exp, speed=bad):
          p, sm = self.scenario(exp)
          lead = sm["radarState"].leadOne
          lead.status, lead.dRel, lead.vRel, lead.aLeadTau, lead.modelProb = True, 60., -15., 1.5, 1.
          # A solver failure resets solution_status to zero. Detect the reset itself.
          with patch.object(p.mpc, "reset", wraps=p.mpc.reset) as reset:
            for i in range(50):
              invalid = 5 <= i < 25
              sm["carState"].vCruise = bad if invalid else 54.
              sm.logMonoTime = dict.fromkeys(sm, time.monotonic_ns())
              p.update(sm)
              self.assertTrue(np.isfinite(p.mpc.params).all())
              self.assertTrue(np.isfinite(p.a_desired_trajectory).all())
              self.assertLess(p.output_a_target, 0.)
              if invalid:
                self.assertFalse(p.propulsion_allowed)
            reset.assert_not_called()

  def test_corrupt_setpoint_does_not_grant_propulsion_or_raise_lower_ceiling(self):
    p, sm = self.scenario()
    sm["carState"].vCruise = 36.
    p.update(sm)
    with patch.object(p.mpc, "update", wraps=p.mpc.update) as update:
      sm["carState"].vCruise = math.nan
      p.update(sm)
      self.assertAlmostEqual(update.call_args.args[1], 10.)
      self.assertLessEqual(p.output_a_target, 0.)
      pm = Mock()
      p.publish(sm, pm)
      plan = pm.send.call_args.args[1].longitudinalPlan
      self.assertFalse(plan.allowThrottle)
      self.assertTrue(plan.allowBrake)
      sm["controlsState"].longControlState = "off"
      p.update(sm)
      self.assertAlmostEqual(update.call_args.args[1], 15.)
      sm["controlsState"].longControlState = "pid"
      sm["carState"].vCruise = 72.
      p.update(sm)
      self.assertAlmostEqual(update.call_args.args[1], 20.)

  def test_invalid_open_road_speed_cannot_launch(self):
    for exp in (False, True):
      p, sm = self.scenario(exp)
      sm["modelV2"].action.desiredAcceleration = .6
      sm["carState"].vCruise = 90.
      for _ in range(20):
        p.update(sm)
      self.assertGreater(p.output_a_target, 0.)
      sm["carState"].vCruise = math.inf
      p.update(sm)
      self.assertLessEqual(p.output_a_target, 0.)
      self.assertFalse(p.propulsion_allowed)

  def test_non_preap_diagnostics_have_an_inactive_handoff(self):
    p, sm = self.scenario(preap=False)
    p.update(sm)
    self.assertEqual(p.nap_grade_diagnostics.publish.call_args.kwargs["handoff"], "OFF")

  def test_intermediate_controller_ticks_reject_positive_trim_and_preserve_hold(self):
    for bad in (math.nan, math.inf, -math.inf):
      controller, cs = setup_controller()
      cs.vCruise = bad
      controller.pid.i = .4
      def step(target, stop=False):
        return controller.update(True, cs, target, stop, (-2.5, 2.5), cruise_capture_speed=32., hill_load_accel=.8)
      self.assertLessEqual(step(.3), 0.)
      self.assertLess(step(-1.), 0.)
      cs.vEgo = 0.
      step(-1., True)
      for _ in range(50):
        self.assertLessEqual(step(.3), 0.)
        self.assertTrue(controller.stop_release.holding)
      cs.vCruise = 54.
      for _ in range(50):
        step(.3)
      self.assertFalse(controller.stop_release.holding)
