#!/usr/bin/env python3
import json
import math
import os
import time
from collections.abc import Callable
from dataclasses import replace
import numpy as np

import openpilot.cereal.messaging as messaging
from openpilot.cereal import log
from opendbc.car.interfaces import ACCEL_MIN, ACCEL_MAX
from opendbc.car.gm.values import NO_ACC_BOLT_CAR, bolt_pedal_regen_gear, is_bolt_pedal_profile
from openpilot.starpilot.longitudinal.lead_takeoff_preferences import MAX_ACCEL as TAKEOFF_ACCEL_MAX
from openpilot.common.constants import CV
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.controls.lib.accel_boost import AccelBoost
from openpilot.selfdrive.controls.lib.follow_law import LeadFollow
from openpilot.selfdrive.controls.lib.curve_speed import CurveSpeed
from openpilot.selfdrive.controls.lib.personality_accel_boost import PersonalityAccelBoost
from openpilot.starpilot.longitudinal.encouragement import Encouragement
from openpilot.starpilot.longitudinal.traffic_coast import TrafficCoast, supported as traffic_coast_supported
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import (LongitudinalMpc, LongitudinalPlanSource, get_T_FOLLOW, get_jerk_factor,
                                                                                      qualified_model_leads, ModelLeadHistory, should_trigger_planner_fcw)
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import T_IDXS as T_IDXS_MPC
from openpilot.selfdrive.controls.lib.drive_helpers import CONTROL_N, get_accel_from_plan, should_stop, smooth_value
from openpilot.selfdrive.car.cruise import V_CRUISE_MAX, V_CRUISE_UNSET
from openpilot.common.swaglog import cloudlog
from openpilot.starpilot.navigation.intent import NAVIGATION_BRAKE_MAGNITUDE, cruise_ceiling as navigation_ceiling
from openpilot.starpilot.navigation.slowdown import DEFAULT_SLOWDOWN_PERCENT
from openpilot.starpilot.car.tesla.preap_adaptive import startup_owner as preap_adaptive_owner
from openpilot.starpilot.car.tesla.follow_dial import planner_follow as planner_dial_follow
from openpilot.starpilot.longitudinal.vehicle_policy import forecast_should_stop, planner_cost_owner, far_follow_owner
from openpilot.starpilot.longitudinal.cruise_ceiling import CruiseCeiling, CurveCeiling, select_cruise_ceiling, select_curve_ceiling
from openpilot.starpilot.longitudinal.profile_runtime import (AppliedProfile, ProfileSmoother, ProfileTuning, SelectedProfileTuning,
                                                             TRAFFIC_CRUISE_BRAKE_MAGNITUDE)
from openpilot.starpilot.longitudinal.slc_coast import braking_lead_relevant
from openpilot.starpilot.longitudinal.downhill_coast import speed_error as downhill_speed_error
from openpilot.starpilot.conditional_mode.ui_action import current_authority, fresh_service
from openpilot.starpilot.longitudinal.throttle_gate import ModelThrottleGate
from openpilot.starpilot.longitudinal.ioniq6_start import eligible as ioniq6_long_eligible
from openpilot.starpilot.longitudinal.lane_change_gap import LaneChangeGap, project as project_lane_gap
from openpilot.starpilot.longitudinal.experimental_release import ConditionalHandoff, ExperimentalRelease, project as project_release
from openpilot.starpilot.longitudinal.enhanced_stop import StopPlan
from openpilot.starpilot.longitudinal.enhanced_stop_braking import distance_target, eligible as distance_braking_eligible, kona_eligible, model_approach_target
from openpilot.starpilot.longitudinal.follow_jerk import FollowJerk
from openpilot.starpilot.longitudinal.highlander_cruise import owner_for as highlander_cruise_owner
from openpilot.starpilot.longitudinal.lead_takeoff import LeadTakeoff, project as project_takeoff
from openpilot.starpilot.longitudinal.lead_behavior import adjust as adjust_lead_behavior
from openpilot.starpilot.longitudinal.hkg_vision_stop import owner_for as vision_stop_owner
from openpilot.starpilot.car.ford.stopped_lead import owner_for as ford_stop_owner
from openpilot.starpilot.car.volkswagen.stopped_lead import owner_for as vw_stop_owner
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import STOP_DISTANCE
from openpilot.starpilot.longitudinal.lead_approach import LeadApproach, LeadApproachKey, project as project_approach
from openpilot.starpilot.lateral.lane_change_preferences import LaneChangePolicy
from openpilot.starpilot.car.tesla import dash_speed as tesla_dash_speed

A_CRUISE_MAX_VALS = [1.6, 1.2, 0.8, 0.6]
A_CRUISE_MAX_BP = [0., 10.0, 25., 40.]
J_CRUISE_VALS = [1.6, 1.2, 0.8, 0.6]
A_CRUISE_MIN = -0.5
A_FORCE_DECEL_MIN = -1.2
CRUISE_ACCEL_RESPONSE_TIME = 2.0
MODEL_Y_SPEED_STEP_JERK = 0.25
MODEL_Y_SPEED_STEP_LIFT_ACCEL = 0.15
MODEL_Y_SPEED_STEP_DURATION_NS = 4_000_000_000
SLC_BRAKE_ONSET_JERK = 0.15  # m/s^3: how fast braking may build after an SLC overshoot
SLC_BRAKE_ONSET_ACCEL = -0.3  # m/s^2: past this the brakes are engaged and normal jerk resumes
CONTROL_N_T_IDX = ModelConstants.T_IDXS[:CONTROL_N]
MIN_ALLOW_THROTTLE_SPEED = 2.5
NATIVE_ALLOW_THROTTLE_PROBABILITY = 0.4
NATIVE_PLAN_INPUTS = ('carControl', 'carState', 'controlsState', 'vehicleParameters',
                      'radarState', 'modelV2', 'selfdriveState')

# Lookup table for turns
_A_TOTAL_MAX_V = [1.7, 3.2]
_A_TOTAL_MAX_BP = [20., 40.]
_TAKEOFF_TOTAL_BP = [0., 5., 10., 20., 40.]
_TAKEOFF_TOTAL_MAX = [3.5, 3.5, 3.5, 1.7, 3.2]

def get_max_accel(v_ego, faster_takeoffs=False):
  max_accel = np.interp(v_ego, A_CRUISE_MAX_BP, A_CRUISE_MAX_VALS)
  return np.interp(v_ego, [5., 10.], [TAKEOFF_ACCEL_MAX, max_accel]) if faster_takeoffs else max_accel

def get_coast_accel(pitch):
  return np.sin(pitch) * -5.65 - 0.3  # fitted from data using xx/projects/allow_throttle/compute_coast_accel.py

def get_cruise_accel(e2e, v_cruise, v_ego, a_cruise_prev, angle_steers, CP, dt, accel_coast, allow_throttle,
                     profile: AppliedProfile | None = None,
                     base_brake_floor: float = A_CRUISE_MIN, selected_acceleration_max: float | None = None, faster_takeoffs: bool = False,
                     *, a_target_prev: float | None = None, ease_slc_braking: bool = False,
                     speed_step: bool = False, downhill_error: float | None = None, gentle_settle: bool = False,
                     predicted_speed: float | None = None):
  ceiling = TAKEOFF_ACCEL_MAX if faster_takeoffs else ACCEL_MAX
  max_accel = ceiling if e2e else get_max_accel(v_ego, faster_takeoffs)
  if selected_acceleration_max is not None and not e2e:
    max_accel = selected_acceleration_max
  if profile is not None:
    max_accel = min(max_accel, profile.acceleration_max, ceiling)

  if selected_acceleration_max is not None:
    max_accel = min(max_accel, selected_acceleration_max, ceiling)

  if not e2e:
    a_total_max = np.interp(v_ego, _TAKEOFF_TOTAL_BP, _TAKEOFF_TOTAL_MAX) if faster_takeoffs else np.interp(v_ego, _A_TOTAL_MAX_BP, _A_TOTAL_MAX_V)
    a_y = v_ego ** 2 * angle_steers * CV.DEG_TO_RAD / (CP.steerRatio * CP.wheelbase)
    a_x_allowed = math.sqrt(max(a_total_max ** 2 - a_y ** 2, 0.))
    max_accel = min(max_accel, a_x_allowed)
    if not allow_throttle:
      clipped_accel_coast = max(accel_coast, ACCEL_MIN)
      coast_limit = np.interp(v_ego, [MIN_ALLOW_THROTTLE_SPEED, MIN_ALLOW_THROTTLE_SPEED*2], [max_accel, clipped_accel_coast])
      max_accel = min(max_accel, coast_limit)

  cruise_min = max(ACCEL_MIN, -profile.cruise_brake_magnitude) if profile is not None else max(ACCEL_MIN, base_brake_floor)
  speed_error = v_cruise - (v_ego if predicted_speed is None else predicted_speed)
  if downhill_error is not None:
    speed_error = downhill_error
    max_accel = min(max_accel, 0.)
  if not e2e and not faster_takeoffs and v_ego >= MIN_ALLOW_THROTTLE_SPEED and speed_error > 0.:
    speed_error /= CRUISE_ACCEL_RESPONSE_TIME
  elif gentle_settle and speed_error > 0.:
    # The Elantra's delayed response can overshoot when Fast Takeoffs doubles a small speed correction.
    speed_error /= np.interp(speed_error, [.5, 1.5], [CRUISE_ACCEL_RESPONSE_TIME, 1.0])
  elif ease_slc_braking and speed_error < 0.:
    speed_error /= CRUISE_ACCEL_RESPONSE_TIME  # correct an SLC overshoot as gradually as an approach
  if (predicted_speed is None and e2e and speed_error > 0. and
      not (faster_takeoffs or speed_step or ease_slc_braking or gentle_settle or downhill_error is not None)):
    speed_error = smooth_value(speed_error, a_cruise_prev, tau=1.0, dt=dt)
  target_accel = np.clip(speed_error, cruise_min, max_accel)
  j_cruise = np.interp(v_ego, A_CRUISE_MAX_BP, J_CRUISE_VALS)
  if speed_step and (v_cruise > v_ego or a_cruise_prev <= MODEL_Y_SPEED_STEP_LIFT_ACCEL):
    j_cruise = min(j_cruise, MODEL_Y_SPEED_STEP_JERK)
  decel_start = a_cruise_prev if a_target_prev is None else min(a_cruise_prev, a_target_prev)
  lower = decel_start - j_cruise * dt
  if ease_slc_braking and decel_start > SLC_BRAKE_ONSET_ACCEL:
    # Ease braking in from zero so friction brakes engage without a jolt; lifting off the throttle keeps normal jerk.
    lower = max(lower, min(decel_start, 0.) - SLC_BRAKE_ONSET_JERK * dt)
  target_accel = float(np.clip(target_accel, lower, a_cruise_prev + j_cruise * dt))

  return float(min(target_accel, max_accel)) if speed_step or downhill_error is not None else target_accel


# Own lead-following law (selfdrive/controls/lib/follow_law.py). Off unless the flag file exists, so the stock
# behaviour is untouched by default; an optional JSON file overrides its parameters without a restart.
FOLLOW_LAW_FLAG = "/data/follow_law_on"
FOLLOW_LAW_PARAMS = "/data/follow_law.json"
FOLLOW_LAW_CRUISE_GAIN = 0.6        # 1/s, acceleration toward the set speed while a lead is present
FOLLOW_LAW_CRUISE_MIN = -1.2        # m/s2, strongest braking for the set speed from the simple cruise bound
FOLLOW_LAW_HANDOFF_JERK = 3.0       # m/s3, how fast acceleration may rise right after the law lets go
FOLLOW_LAW_HANDOFF_TIME = 1.5       # s
# A stop requested by the stock plan for another reason (light, sign, model) is handed back only when there is room
# for it between us and the lead; with the lead close, the lead itself is what we stop behind.
FOLLOW_LAW_HANDBACK_GAP = 15.0      # m
FOLLOW_LAW_HANDBACK_T = 1.5         # s
# Total (longitudinal + lateral) acceleration allowed to the law in turns: the table of the StarPilot version the law was
# tuned and road-tested on (4a553da9). The stock table here allows only 1.7 m/s2 below 20 m/s, which would cap every launch.
FOLLOW_LAW_A_TOTAL_BP = [0., 20., 40.]
FOLLOW_LAW_A_TOTAL_V = [3.5, 3.5, 3.2]


class LongitudinalPlanner:
  def __init__(self, CP, init_v=0.0, init_a=0.0, dt=DT_MDL, clock_ns: Callable[[], int] = time.monotonic_ns, *,
               developer_tuning=None, navigation_slowdown_percent: int = DEFAULT_SLOWDOWN_PERCENT, downhill_surplus_mps: float = 0.):
    self.CP = CP
    self.follow_law = LeadFollow(dt=dt)
    self.follow_law_force = None      # tests / replay: True or False overrides the flag file
    self.follow_law_on = False
    self.follow_law_active = False
    self._follow_law_check_t = -1e9
    self._follow_law_params_mtime = None
    self._follow_law_release_t = -1e9
    self._follow_law_last_out = 0.0
    self.follow_law_gap_offset = None  # m, taken off the measured lead distance ("gap_offset" in the JSON); None = the saved extra stopped gap
    # Tesla: hold the true speed at which the car's own dash shows the set speed, learned per car (dash_speed.py)
    self.dash_speed = (tesla_dash_speed.DashSpeed(tesla_dash_speed.car_key(CP), now_s=clock_ns() * 1e-9)
                       if tesla_dash_speed.enabled(CP) else None)
    tuning = developer_tuning or {}
    self.navigation_slowdown_percent = navigation_slowdown_percent
    self.downhill_surplus_mps = downhill_surplus_mps
    self.action_delay_override = tuning.get("delay")
    self.stop_speed = tuning.get("stop_speed", .3)
    self.max_accel_override = tuning.get("max_accel")
    self.mpc = LongitudinalMpc(dt=dt)
    self.model_lead_history = ModelLeadHistory()
    self.fcw = False
    self.dt = dt
    self.clock_ns = clock_ns
    self.allow_throttle = True
    self.accel_boost = AccelBoost()
    self.curve_speed = CurveSpeed(dt)
    self.gentle_curve_slowdown = True
    self.personality_accel_boost = PersonalityAccelBoost(dt)
    self.personality_boost_scale = 1.0
    self.encouragement = Encouragement()
    self.plan_drive_id = 0
    self.throttle_gate = ModelThrottleGate()
    self.ioniq6_throttle_gate_enabled = ioniq6_long_eligible(CP)
    self.bolt_regen_preview = CP.carFingerprint in NO_ACC_BOLT_CAR and is_bolt_pedal_profile(CP)
    self.force_stop_distance_braking = distance_braking_eligible(CP)
    self.kona_distance_handoff = self.force_stop_distance_braking and kona_eligible(CP)
    self.lane_change_gap = LaneChangeGap()
    self.experimental_release = ExperimentalRelease()
    self.lead_approach = LeadApproach(dt, CP.longitudinalActuatorDelay)

    self.v_desired_filter = FirstOrderFilter(init_v, 2.0, self.dt)
    self.a_cruise = init_a
    self.previous_manual_cruise_kph: float | None = None
    self.manual_cruise_step_until_ns = 0
    self.output_a_target = init_a
    self.extra_boost_mps2 = 0.
    self.output_should_stop = False

    self.v_desired_trajectory = np.zeros(CONTROL_N)
    self.a_desired_trajectory = np.zeros(CONTROL_N)
    self.j_desired_trajectory = np.zeros(CONTROL_N)
    self.last_cruise_ceiling_status = "absent"
    self.last_curve_ceiling_status = "absent"
    self.last_curve_ceiling_applied = False
    self.profile_smoother = ProfileSmoother()
    self.last_profile: AppliedProfile | None = None
    self.force_stop_plan = StopPlan()
    from openpilot.starpilot.audio.departure_alert import DepartureNotifications
    self.departure_notifications = DepartureNotifications()
    self.follow_jerk = FollowJerk(CP)
    self.vehicle_cost_owner = planner_cost_owner(CP)
    self.lead_takeoff = LeadTakeoff()
    self.traffic_coast = TrafficCoast(self.dt) if traffic_coast_supported(CP) else None
    self.button_cruise = highlander_cruise_owner(CP, dt)
    self.vehicle_far_follow = far_follow_owner(CP, dt)
    self.vision_stop_buffer = vision_stop_owner(CP)
    self.ford_stop_approach = ford_stop_owner(CP, STOP_DISTANCE - .5) or vw_stop_owner(CP, STOP_DISTANCE - .5)
    self.preap_adaptive = preap_adaptive_owner(CP)

  def update(self, sm, *, cruise_ceiling: CruiseCeiling | None = None,
             profile_tuning: ProfileTuning | None = None, curve_ceiling: CurveCeiling | None = None,
             curve_provider: Callable[[float | None], CurveCeiling | None] | None = None,
             traffic_mode: bool | None = False, lane_change_policy: LaneChangePolicy | None = None,
             global_braking_response: str | None = None, selected_profiles: SelectedProfileTuning | None = None,
             conditional_handoff: ConditionalHandoff | None = None,
             lead_approach_key: LeadApproachKey | None = None,
             force_stop_provider: Callable[[float], StopPlan] | None = None,
             faster_lead_takeoff: bool = False, takeoff_drive_id: int = 0,
             now_ns: int | None = None, drive_id: int = 0, wheel_coast=None, experimental_speed_nudge: bool = False):
    if curve_ceiling is not None and curve_provider is not None:
      raise ValueError('choose explicit Curve ceiling or same-cycle provider')
    if self.plan_drive_id != drive_id:
      self.previous_manual_cruise_kph = None
      self.manual_cruise_step_until_ns = 0
      self.model_lead_history.clear()
      self.curve_speed.reset()
    self.plan_drive_id = drive_id
    model_y_no_lead_takeoff = (faster_lead_takeoff and self.CP.carFingerprint == 'TESLA_MODEL_Y' and
                               not any(lead.present for lead in (sm['radarState'].leadOne, sm['radarState'].leadTwo)))
    model_y_turn_takeoff = self.CP.carFingerprint == 'TESLA_MODEL_Y' and (
      sm['carState'].leftBlinker or sm['carState'].rightBlinker)
    faster_takeoffs = bool(faster_lead_takeoff and not model_y_no_lead_takeoff and not model_y_turn_takeoff)
    accel_ceiling = TAKEOFF_ACCEL_MAX if faster_takeoffs else ACCEL_MAX
    if self.max_accel_override is not None:
      accel_ceiling = min(accel_ceiling, self.max_accel_override)
    sample_now_ns = self.clock_ns() if now_ns is None else now_ns
    if len(sm['carControl'].orientationNED) == 3:
      accel_coast = get_coast_accel(sm['carControl'].orientationNED[1])
    else:
      accel_coast = ACCEL_MAX

    v_ego = sm['carState'].vEgo
    v_cruise_kph = min(sm['carState'].vCruise, V_CRUISE_MAX)
    v_cruise = v_cruise_kph * CV.KPH_TO_MS
    if self.dash_speed is not None:
      car_state = sm['carState']
      self.dash_speed.observe(car_state.vEgo, car_state.vEgoCluster, car_state.aEgo, standstill=car_state.standstill)
      self.dash_speed.maybe_save(sample_now_ns * 1e-9)
      if car_state.vCruise != V_CRUISE_UNSET:
        # Only the selected speed; curve, navigation and the other ceilings below stay in true speed
        v_cruise = self.dash_speed.planner_target(v_cruise)
    # The selected speed before any ceiling (on a Tesla, the dash-corrected one): the checks below that ask "is the
    # target the driver's own speed?" compare against this, so the dash correction doesn't switch them off
    selected_mps = v_cruise
    ceiling = select_cruise_ceiling(
      cruise_ceiling, driver_v_cruise_kph=sm['carState'].vCruise, driver_cruise_mps=v_cruise,
      system_long_available=self.CP.openpilotLongitudinalControl,
      long_control_active=sm['controlsState'].longControlState != LongCtrlState.off,
      selfdrive_enabled=sm['selfdriveState'].enabled, force_decel=sm['controlsState'].forceDecel,
    )
    self.last_cruise_ceiling_status = ceiling.status
    if ceiling.effective_mps is not None:
      v_cruise = ceiling.effective_mps
    long_control_off = sm['controlsState'].longControlState == LongCtrlState.off
    profile_eligible = (self.CP.openpilotLongitudinalControl and
                        sm['selfdriveState'].enabled and not long_control_off and sm['carControl'].longActive)
    if profile_eligible:
      self.last_profile = self.profile_smoother.sample(profile_tuning, sm['selfdriveState'].personality, self.dt,
                                                       traffic_mode=traffic_mode)
    else:
      self.profile_smoother.applied = None
      self.last_profile = None

    # Reset current state when not engaged, or user is controlling the speed
    reset_state = long_control_off if self.CP.openpilotLongitudinalControl else not sm['selfdriveState'].enabled
    # PCM cruise speed may be updated a few cycles later, check if initialized
    v_cruise_initialized = sm['carState'].vCruise != V_CRUISE_UNSET
    reset_state = reset_state or not v_cruise_initialized

    throttle_probs = sm['modelV2'].meta.disengagePredictions.gasPressProbs
    throttle_prob = throttle_probs[1] if len(throttle_probs) > 1 else 1.0
    if self.ioniq6_throttle_gate_enabled and sm['carControl'].longActive and not reset_state:
      model_ns = getattr(sm, 'logMonoTime', {}).get('modelV2', 0)
      self.allow_throttle = self.throttle_gate.step(throttle_prob if len(throttle_probs) > 1 else float('nan'),
                                                    v_ego, low_speed_mps=MIN_ALLOW_THROTTLE_SPEED, model_ns=model_ns,
                                                    now_ns=sample_now_ns,
                                                    model_valid=(getattr(sm, 'valid', {}).get('modelV2', False) is True and
                                                                 getattr(sm, 'alive', {}).get('modelV2', False) is True))
    else:
      self.throttle_gate.reset()
      self.allow_throttle = throttle_prob > NATIVE_ALLOW_THROTTLE_PROBABILITY or v_ego <= MIN_ALLOW_THROTTLE_SPEED

    steer_angle_without_offset = sm['carState'].steeringAngleDeg - sm['vehicleParameters'].angleOffsetDeg

    if reset_state:
      self.v_desired_filter.x = v_ego
      self.output_a_target = np.clip(sm['carState'].aEgo, ACCEL_MIN, ACCEL_MAX)
      self.a_cruise = self.output_a_target

    # Prevent divergence, smooth in current v_ego
    self.v_desired_filter.x = max(0.0, self.v_desired_filter.update(v_ego))

    # No change cost when user is controlling the speed, or when standstill
    prev_accel_constraint = not (reset_state or sm['carState'].standstill)

    if self.CP.openpilotLongitudinalControl:
      self.mpc.set_cur_state(self.v_desired_filter.x, self.output_a_target)
    else:
      self.mpc.set_cur_state(v_ego, sm['carState'].aEgo)
    dial_follow = planner_dial_follow(self.CP, sm, sample_now_ns)
    profile_follow = dial_follow if dial_follow is not None else (self.last_profile.follow_seconds if self.last_profile is not None else None)
    base_follow = profile_follow if profile_follow is not None else get_T_FOLLOW(sm['selfdriveState'].personality)
    approach_follow = self.lead_approach.step(
      lead_approach_key, project_approach(sm, self.CP, sample_now_ns, lead_approach_key) if lead_approach_key is not None else None,
      base_follow, blocked=reset_state)
    gap_follow = self.lane_change_gap.step(
      lane_change_policy, project_lane_gap(sm, sample_now_ns) if lane_change_policy is not None else None,
      base_follow=base_follow, long_active=bool(self.CP.openpilotLongitudinalControl and sm['carControl'].longActive and
                                                not reset_state and sm['selfdriveState'].enabled and approach_follow is None))
    follow = approach_follow if approach_follow is not None else gap_follow
    selected_follow = follow if follow is not None else base_follow
    self.force_stop_plan = force_stop_provider(selected_follow) if force_stop_provider is not None else StopPlan()
    if (reset_state or not profile_eligible or self.force_stop_plan.model_ns != getattr(sm, 'logMonoTime', {}).get('modelV2') or
        sm['carState'].gasPressed or sm['carState'].brakePressed or sm['controlsState'].forceDecel):
      self.force_stop_plan = StopPlan()
    if self.force_stop_plan.speed_ceiling_mps is not None:
      v_cruise = min(v_cruise, self.force_stop_plan.speed_ceiling_mps)
    follow_scale = self.follow_jerk.sample(sm, self.CP, sample_now_ns, selected_follow, self.force_stop_plan,
                                           active=profile_eligible and not reset_state, drive_id=drive_id)
    accelerating = sm['carState'].aEgo >= 0
    weights = None
    if self.vehicle_cost_owner is not None:
      # Current mode arbitration is retained; do not recreate old one-cycle delay.
      weights = self.vehicle_cost_owner.sample(
        sm, sample_now_ns, active=profile_eligible and not reset_state, drive_id=drive_id,
        mode='blended' if sm['selfdriveState'].experimentalMode else 'acc',
        acceleration_factor=(self.last_profile.acceleration_jerk if accelerating else self.last_profile.deceleration_jerk)
        if self.last_profile is not None else get_jerk_factor(sm['selfdriveState'].personality),
        speed_factor=(self.last_profile.speed_jerk if accelerating else self.last_profile.speed_decrease_jerk)
        if self.last_profile is not None else get_jerk_factor(sm['selfdriveState'].personality),
        danger_factor=self.last_profile.danger_jerk if self.last_profile is not None else get_jerk_factor(sm['selfdriveState'].personality),
        stop_plan=self.force_stop_plan, follow_scale=follow_scale, prev_accel_constraint=prev_accel_constraint)
    if weights is not None:
      self.mpc.set_cost_weights(weights.stage, weights.constraints)
    else:
      self.mpc.set_weights(prev_accel_constraint, personality=sm['selfdriveState'].personality,
                           acceleration_jerk=(self.last_profile.acceleration_jerk if accelerating else self.last_profile.deceleration_jerk)
                           if self.last_profile is not None else None,
                           speed_jerk=(self.last_profile.speed_jerk if accelerating else self.last_profile.speed_decrease_jerk)
                           if self.last_profile is not None else None,
                           danger_jerk=self.last_profile.danger_jerk if self.last_profile is not None else None,
                           stop_jerk_scale=self.force_stop_plan.jerk_scale, acceleration_change_scale=follow_scale)
    selected_acceleration = selected_profiles.acceleration_max if profile_eligible and selected_profiles is not None else None
    acceleration_cap = self.last_profile.acceleration_max if self.last_profile is not None else None
    if selected_acceleration is not None:
      acceleration_cap = selected_acceleration
    preap_acceleration_cap = None
    if self.preap_adaptive is not None:
      preap_acceleration_cap = self.preap_adaptive.sample(
        sm, now_ns=sample_now_ns, drive_id=drive_id, upper=accel_ceiling if acceleration_cap is None else min(accel_ceiling, acceleration_cap),
        follow_seconds=selected_follow, active=profile_eligible and not reset_state)
      if preap_acceleration_cap is not None:
        acceleration_cap = preap_acceleration_cap
    self.mpc.update(sm['radarState'], personality=sm['selfdriveState'].personality,
                    follow_seconds=follow if follow is not None else profile_follow,
                    acceleration_max=acceleration_cap, faster_takeoffs=faster_takeoffs,
                    extra_stopped_gap_m=(selected_profiles.extra_stopped_gap_m if profile_eligible and selected_profiles is not None else 0.0),
                    stop_line_m=self.force_stop_plan.obstacle_m, modelV2=qualified_model_leads(sm, sample_now_ns, self.model_lead_history))

    # MPC has selected the actual follow time for this model cycle. Its solve
    # does not use the Curve cruise cap, so a provider may now evaluate the
    # filtered lead condition without reading a stale saved preference.
    if curve_provider is not None:
      try:
        selected_follow = float(self.mpc.params[0, 4])
        if not math.isfinite(selected_follow) or not 0.5 <= selected_follow <= 3.0:
          selected_follow = None
      except (AttributeError, IndexError, TypeError, ValueError, OverflowError):
        selected_follow = None
      curve_ceiling = curve_provider(selected_follow)
    curve = select_curve_ceiling(
      curve_ceiling, model_ns=getattr(sm, 'logMonoTime', {}).get('modelV2', 0),
      driver_v_cruise_kph=sm['carState'].vCruise, effective_cruise_mps=v_cruise,
      system_long_available=self.CP.openpilotLongitudinalControl,
      long_control_active=sm['controlsState'].longControlState != LongCtrlState.off,
      car_long_active=sm['carControl'].longActive, selfdrive_enabled=sm['selfdriveState'].enabled,
      force_decel=sm['controlsState'].forceDecel, driver_override=sm['carState'].gasPressed or sm['carState'].brakePressed,
    )
    self.last_curve_ceiling_status = curve.status
    self.last_curve_ceiling_applied = False
    if curve.effective_mps is not None:
      v_cruise = curve.effective_mps
    navigation_target = (navigation_ceiling(sm, self.CP, sample_now_ns, v_cruise, slowdown_percent=self.navigation_slowdown_percent)
                         if profile_eligible else None)
    if navigation_target is not None:
      v_cruise = min(v_cruise, navigation_target)
    coast_plan = None
    if wheel_coast is not None:
      owner, wheel_params = wheel_coast
      pulse_lead = any(lead.present and (v_ego - lead.vLead > 0.5 or lead.aLeadK < -0.4 or
                                        lead.dRel < max(18.0, 2.0 * v_ego))
                       for lead in (sm['radarState'].leadOne, sm['radarState'].leadTwo))
      coast_plan = owner.sample(wheel_params, self.CP, sm, now_ns=sample_now_ns, target_mps=v_cruise,
        lead_relevant=bool(pulse_lead), stop_context=bool(sm['carState'].standstill or sm['controlsState'].forceDecel or
        self.force_stop_plan.forcing or sm['modelV2'].action.shouldStop or not self.allow_throttle))
      if coast_plan.speed_ceiling_mps is not None:
        v_cruise = min(v_cruise, coast_plan.speed_ceiling_mps)
    if sm['controlsState'].forceDecel or coast_plan is not None and coast_plan.force_decel:
      v_cruise = 0.0

    self.v_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC, self.mpc.v_solution)
    self.a_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC, self.mpc.a_solution)
    self.j_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC[:-1], self.mpc.j_solution)

    # TODO counter is only needed because radar is glitchy, remove once radar is gone
    self.fcw = self.mpc.crash_cnt > 2 and not sm['carState'].standstill
    if self.CP.carFingerprint in ('SUBARU_CROSSTREK_2025', 'SUBARU_IMPREZA_2025'):
      self.fcw = self.fcw and should_trigger_planner_fcw(sm['radarState'].leadOne, float(v_ego))
    if self.fcw:
      cloudlog.info("FCW triggered")

    # Save starting point for next iteration
    a_prev = self.output_a_target

    action_delay = self.CP.longitudinalActuatorDelay if self.action_delay_override is None else self.action_delay_override
    action_t = action_delay + DT_MDL
    output_a_target_mpc = get_accel_from_plan(self.v_desired_trajectory, self.a_desired_trajectory, CONTROL_N_T_IDX,
                                              action_t=action_t)
    output_should_stop_mpc = forecast_should_stop(
      self.CP, self.v_desired_trajectory, CONTROL_N_T_IDX, action_t,
      fallback=should_stop(v_ego, output_a_target_mpc, self.stop_speed))
    output_a_target_e2e = sm['modelV2'].action.desiredAcceleration
    output_should_stop_e2e = sm['modelV2'].action.shouldStop
    if (self.force_stop_plan.resume_override and not self.force_stop_plan.forcing and
        not self.force_stop_plan.should_stop and not reset_state and not self.fcw and self.allow_throttle and
        abs(v_ego) < 2.0 and v_cruise > 0.3 and self.mpc.solution_status == 0 and
        not any(lead.present for lead in (sm['radarState'].leadOne, sm['radarState'].leadTwo))):
      output_a_target_e2e = max(output_a_target_e2e, 0.2)
      output_should_stop_e2e = False

    relevant_lead = any(braking_lead_relevant(lead, v_ego) for lead in
                        (sm['radarState'].leadOne, sm['radarState'].leadTwo))
    global_magnitude = ({'standard': 1.2, 'eco': 0.6, 'sport': 2.4}.get(global_braking_response)
                        if type(global_braking_response) is str else None)
    selected_braking = (selected_profiles.cruise_brake_magnitude
                        if profile_eligible and selected_profiles is not None else None)
    if selected_braking is not None and selected_profiles is not None:
      global_magnitude = selected_braking  # One resolved response, never multiplied or stacked.
      global_braking_response = selected_profiles.braking_style
    global_selected = (global_magnitude is not None and profile_eligible and (traffic_mode is False or selected_braking is not None) and
                       not sm['controlsState'].forceDecel and not sm['carState'].standstill and
                       not sm['carState'].brakePressed and not sm['carState'].gasPressed and
                       not relevant_lead and not self.force_stop_plan.forcing and not sm['modelV2'].action.shouldStop and
                       not output_should_stop_mpc and
                       (selected_braking is not None or self.last_profile is None or profile_tuning is None or
                        profile_tuning.cruise_brake_magnitude is None))
    global_floor = -global_magnitude if global_selected else A_CRUISE_MIN
    cruise_profile = self.last_profile
    custom_traffic_braking = (traffic_mode is True and profile_eligible and cruise_profile is not None and
                              profile_tuning is not None and profile_tuning.traffic_braking_custom is True and
                              not sm['controlsState'].forceDecel)
    if custom_traffic_braking and (sm['carState'].standstill or sm['radarState'].leadOne.present or
                                   sm['radarState'].leadTwo.present):
      cruise_profile = replace(cruise_profile, cruise_brake_magnitude=TRAFFIC_CRUISE_BRAKE_MAGNITUDE)
      self.profile_smoother.applied = cruise_profile
      self.last_profile = cruise_profile
    if global_selected and cruise_profile is not None:
      cruise_profile = replace(cruise_profile, cruise_brake_magnitude=global_magnitude)
    if sm['controlsState'].forceDecel:
      cruise_profile = None
    elif curve.effective_mps is not None and cruise_profile is not None:
      # Curve approach retains native braking when the saved cruise response is softer.
      cruise_profile = replace(cruise_profile, cruise_brake_magnitude=max(cruise_profile.cruise_brake_magnitude,
                                                                          abs(A_CRUISE_MIN)))
    if curve.effective_mps is not None:
      global_floor = min(global_floor, A_CRUISE_MIN)
    if navigation_target is not None and not sm['controlsState'].forceDecel:
      # A later turn approach must remain reachable with a soft cruise profile.
      global_floor = min(global_floor, -NAVIGATION_BRAKE_MAGNITUDE)
      if cruise_profile is not None:
        cruise_profile = replace(cruise_profile, cruise_brake_magnitude=max(cruise_profile.cruise_brake_magnitude,
                                                                          NAVIGATION_BRAKE_MAGNITUDE))
    if selected_acceleration is not None and cruise_profile is not None:
      # The selected curve owns acceleration; following/jerks retain their owner.
      cruise_profile = replace(cruise_profile, acceleration_max=selected_acceleration)
    if coast_plan is not None and coast_plan.brake_floor is not None:
      global_floor = coast_plan.brake_floor
      cruise_profile = None
    if sm['controlsState'].forceDecel:
      global_floor = min(global_floor, A_FORCE_DECEL_MIN)
    if preap_acceleration_cap is not None:
      selected_acceleration = (preap_acceleration_cap if selected_acceleration is None else
                               min(selected_acceleration, preap_acceleration_cap))
    downhill_error = None
    if (self.downhill_surplus_mps > 0. and profile_eligible and not reset_state and self.allow_throttle and
        v_cruise == selected_mps and v_ego >= v_cruise >= 5. and traffic_mode is False and
        cruise_ceiling is None and curve_ceiling is None and navigation_target is None and
        (coast_plan is None or not (coast_plan.force_decel or coast_plan.pulse_coasting)) and
        (wheel_coast is None or not wheel_coast[0].conditional_stop) and
        not self.fcw and not self.force_stop_plan.forcing and not self.force_stop_plan.should_stop and
        self.force_stop_plan.approach_distance_m == 0. and not output_should_stop_mpc and not output_should_stop_e2e and
        self.mpc.solution_status == 0 and not any(lead.present for lead in (sm['radarState'].leadOne, sm['radarState'].leadTwo))):
      cs, orientation = sm['carState'], sm['carControl'].orientationNED
      if (len(orientation) == 3 and not (cs.standstill or cs.gasPressed or cs.brakePressed) and
          current_authority(sm, self.CP, drive_id, sample_now_ns) and
          all(fresh_service(sm, name, drive_id, sample_now_ns) for name in ('radarState', 'modelV2', 'controlsState', 'deviceMotion'))):
        limit = min(v_cruise + self.downhill_surplus_mps, V_CRUISE_MAX * CV.KPH_TO_MS)
        downhill_error = downhill_speed_error(v_cruise, v_ego, cs.aEgo, orientation[1], limit=limit, delay=action_t)
        if downhill_error is not None and navigation_ceiling(
            sm, self.CP, sample_now_ns, limit + .25, slowdown_percent=self.navigation_slowdown_percent) is not None:
          downhill_error = None
    cruise_seed = self.a_cruise
    speed_step = False
    if self.CP.carFingerprint == 'TESLA_MODEL_Y':
      cs = sm['carState']
      leads = (sm['radarState'].leadOne, sm['radarState'].leadTwo)
      # No pedal hand-off preview here: under the accelerator the longitudinal controller keeps running (controlsd,
      # tesla_pedal_commands), so the planner doesn't reset and its request is already in place at the hand-off.
      manual_cruise = (
        profile_eligible and not reset_state and v_ego > MIN_ALLOW_THROTTLE_SPEED and
        cs.canValid and not cs.canTimeout and not cs.gasPressed and not cs.brakePressed and not cs.standstill and
        not sm['controlsState'].forceDecel and self.allow_throttle and not self.fcw and
        not self.force_stop_plan.forcing and not self.force_stop_plan.should_stop and
        not output_should_stop_mpc and not sm['modelV2'].action.shouldStop and
        not any(lead.present for lead in leads) and
        ceiling.effective_mps is None and curve.effective_mps is None and navigation_target is None and
        (coast_plan is None or not (coast_plan.force_decel or coast_plan.pulse_coasting or
                                    coast_plan.brake_floor is not None)) and self.mpc.solution_status == 0 and
        math.isfinite(v_cruise_kph) and 0 < v_cruise_kph < V_CRUISE_UNSET and
        v_cruise == selected_mps
      )
      if manual_cruise:
        previous = self.previous_manual_cruise_kph
        if previous is not None and abs(v_cruise_kph - previous) >= 0.5:
          self.manual_cruise_step_until_ns = sample_now_ns + MODEL_Y_SPEED_STEP_DURATION_NS
        self.previous_manual_cruise_kph = v_cruise_kph
        speed_step = sample_now_ns < self.manual_cruise_step_until_ns
      else:
        self.previous_manual_cruise_kph = None
        self.manual_cruise_step_until_ns = 0
    cs = sm['carState']
    gentle_settle = (
      self.CP.carFingerprint == 'HYUNDAI_ELANTRA_2021' and faster_takeoffs and
      profile_eligible and not reset_state and v_ego >= 10. and self.allow_throttle and
      cs.canValid and not (cs.canTimeout or cs.gasPressed or cs.brakePressed or cs.standstill) and
      not sm['selfdriveState'].experimentalMode and not sm['controlsState'].forceDecel and traffic_mode is not True and
      not any(lead.present for lead in (sm['radarState'].leadOne, sm['radarState'].leadTwo)) and
      not (self.fcw or self.force_stop_plan.forcing or self.force_stop_plan.should_stop or self.force_stop_plan.approach_distance_m or
           output_should_stop_mpc or output_should_stop_e2e) and self.mpc.solution_status == 0 and
      ceiling.effective_mps is None and curve.effective_mps is None and navigation_target is None and downhill_error is None and
      (coast_plan is None or not (coast_plan.force_decel or coast_plan.pulse_coasting or coast_plan.brake_floor is not None)) and
      v_cruise == selected_mps
    )
    predicted_speed = None
    if (not reset_state and v_cruise == selected_mps and
        not (ceiling.effective_mps is not None or curve.effective_mps is not None or navigation_target is not None or
             speed_step or gentle_settle or downhill_error is not None or (faster_takeoffs and v_ego < 10.) or
             cs.standstill or cs.gasPressed or cs.brakePressed or sm['controlsState'].forceDecel or
             self.force_stop_plan.forcing or self.force_stop_plan.should_stop or
             (coast_plan is not None and (coast_plan.force_decel or coast_plan.pulse_coasting)))):
      predicted_speed = self.v_desired_filter.x
    self.a_cruise = get_cruise_accel(sm['selfdriveState'].experimentalMode, v_cruise, v_ego,
                                     cruise_seed, steer_angle_without_offset, self.CP, self.dt,
                                     accel_coast, self.allow_throttle, cruise_profile,
                                     base_brake_floor=global_floor, selected_acceleration_max=selected_acceleration, faster_takeoffs=faster_takeoffs,
                                     a_target_prev=self.output_a_target,
                                     ease_slc_braking=v_cruise == ceiling.effective_mps and not relevant_lead, speed_step=speed_step,
                                     downhill_error=downhill_error, gentle_settle=gentle_settle, predicted_speed=predicted_speed)
    if self.button_cruise is not None:
      button_target = self.button_cruise.sample(
        sm, now_ns=sample_now_ns, drive_id=drive_id, target_speed=v_cruise,
        brake_floor=max(ACCEL_MIN, -cruise_profile.cruise_brake_magnitude if cruise_profile is not None else global_floor),
        speed=self.v_desired_filter.x, previous_accel=self.output_a_target, reference=self.mpc,
        blocked=bool(reset_state or not profile_eligible or not self.allow_throttle or traffic_mode is not False or self.fcw or
                     self.force_stop_plan.forcing or self.force_stop_plan.should_stop or output_should_stop_mpc or
                     sm['modelV2'].action.shouldStop or wheel_coast is not None or downhill_error is not None or
                     any(lead.present for lead in (sm['radarState'].leadOne, sm['radarState'].leadTwo))))
      if button_target is not None:
        self.a_cruise = button_target
    cruise_should_stop = should_stop(v_ego, self.a_cruise, self.stop_speed)

    e2e_active = sm['selfdriveState'].experimentalMode
    personality = sm['selfdriveState'].personality
    relaxed = personality == log.LongitudinalPersonality.relaxed
    curve_offset = 0.0
    roll = sm['vehicleParameters'].roll
    if (self.gentle_curve_slowdown and e2e_active and self.CP.openpilotLongitudinalControl and not reset_state and
        sm['selfdriveState'].enabled and sm['carControl'].longActive and curve.effective_mps is None and not sm['controlsState'].forceDecel and
        not self.force_stop_plan.forcing and not self.force_stop_plan.should_stop and
        not (output_should_stop_mpc or output_should_stop_e2e or cruise_should_stop) and
        cs.canValid and not cs.canTimeout and not cs.gasPressed and not cs.brakePressed and math.isfinite(roll) and
        all(fresh_service(sm, name, drive_id, sample_now_ns) for name in ('modelV2', 'vehicleParameters'))):
      curve_offset = self.curve_speed.update(sm['modelV2'], roll)
    else:
      self.curve_speed.reset()

    boost_blocked = (
      not e2e_active or not profile_eligible or reset_state or self.fcw or not self.allow_throttle or self.force_stop_plan.forcing or
      output_should_stop_mpc or output_should_stop_e2e or cruise_should_stop or self.mpc.solution_status != 0 or
      curve.effective_mps is not None or curve_offset < 0.0 or traffic_mode is None or sm['controlsState'].forceDecel or
      not cs.canValid or cs.canTimeout or cs.gasPressed or cs.brakePressed or
      not all(getattr(sm, health, {}).get(service, False)
              for health in ('alive', 'valid', 'freq_ok') for service in ('modelV2', 'carState', 'radarState'))
    )
    converge = experimental_speed_nudge is True
    convergence_blocked = converge and (self.force_stop_plan.should_stop or
                                        self.force_stop_plan.approach_distance_m > 0.0 or
                                        downhill_error is not None or
                                        (coast_plan is not None and (coast_plan.force_decel or coast_plan.pulse_coasting or
                                                                     coast_plan.brake_floor is not None)))
    encouraged_model = self.encouragement.update(
      sm, self.CP, now_ns=sample_now_ns, drive_id=drive_id, dt=self.dt, target_speed=v_cruise,
      model_accel=output_a_target_e2e, mpc_accel=output_a_target_mpc, cruise_accel=self.a_cruise,
      lateral_accel=(v_ego ** 2 * steer_angle_without_offset * CV.DEG_TO_RAD / (self.CP.steerRatio * self.CP.wheelbase)
                     if self.CP.steerRatio > 0 and self.CP.wheelbase > 0 else math.inf),
      blocked=bool(boost_blocked or convergence_blocked or
                   not (converge or traffic_mode is True) or self.personality_boost_scale == 0.0),
      scale=self.personality_boost_scale, converge=converge,
      follow_seconds=float(self.mpc.params[0, 4]) if converge else None,
      uncapped=ceiling.effective_mps is None and navigation_target is None,
      slc_limited=ceiling.effective_mps is not None and navigation_target is None)
    extra_boost_model = encouraged_model
    personality_model = output_a_target_e2e
    if boost_blocked or relaxed or traffic_mode is True or self.personality_boost_scale == 0.0:
      self.personality_accel_boost.reset()
    else:
      boosted_model = self.personality_accel_boost.update(sm, output_a_target_e2e, 0.0)
      scale = self.personality_boost_scale if output_a_target_e2e > 0.0 else min(self.personality_boost_scale, 1.0)
      personality_model = output_a_target_e2e + scale * (boosted_model - output_a_target_e2e)
      encouraged_model = max(personality_model, encouraged_model)
    manual_model = self.accel_boost.update(sm, output_a_target_e2e, output_a_target_mpc, self.a_cruise)
    output_a_target_e2e = output_a_target_e2e + curve_offset if curve_offset < 0.0 else max(manual_model, encouraged_model)

    # Start using regen while the model still has room in its slowing trajectory.
    if (self.bolt_regen_preview and e2e_active and profile_eligible and not reset_state and
        not self.force_stop_plan.forcing and not self.force_stop_plan.approach_distance_m and
        not (self.fcw or sm['controlsState'].forceDecel or output_should_stop_e2e or output_should_stop_mpc or cruise_should_stop) and
        bolt_pedal_regen_gear(self.CP, cs.gearShifter) and cs.canValid and
        not (cs.canTimeout or cs.standstill or cs.gasPressed or cs.brakePressed or cs.regenBraking) and
        math.isfinite(v_ego) and v_ego >= 8. and -1.7 < personality_model <= -.45 and
        all(fresh_service(sm, service, drive_id, sample_now_ns) for service in ('carState', 'modelV2'))):
      speeds = sm['modelV2'].velocity.x
      if len(speeds) == ModelConstants.IDX_N:
        preview_index = 18  # 3.2 seconds
        initial_speed, preview_speed, terminal_speed = speeds[0], speeds[preview_index], speeds[-1]
        if abs(initial_speed - v_ego) < 2. and 0. <= terminal_speed <= .35 * v_ego and terminal_speed < preview_speed < initial_speed:
          preview_accel = (preview_speed - initial_speed) / ModelConstants.T_IDXS[preview_index]
          regen_target = max(-1.7, personality_model - .4, a_prev - .7 * self.dt, preview_accel)
          output_a_target_e2e = min(output_a_target_e2e, regen_target)

    candidates = [(output_a_target_mpc, self.mpc.source, output_should_stop_mpc),
                  (self.a_cruise, LongitudinalPlanSource.cruise, cruise_should_stop)]
    if (self.force_stop_distance_braking and self.force_stop_plan.forcing and self.force_stop_plan.obstacle_m is not None and
        (not self.kona_distance_handoff or self.force_stop_plan.should_stop)):
      stop_target = distance_target(v_ego, sm['carState'].aEgo, self.force_stop_plan.obstacle_m, action_t,
                                    existing_brake=self.kona_distance_handoff,
                                    approach_decel=self.force_stop_plan.sign_approach_decel)
      if (self.force_stop_plan.model_approach_age_s is not None and sm['selfdriveState'].experimentalMode and
          not sm['controlsState'].forceDecel and not self.fcw and
          not output_should_stop_mpc and not output_should_stop_e2e and output_a_target_e2e < 0. and not relevant_lead and
          not sm['radarState'].leadTwo.present):
        stop_target = model_approach_target(stop_target, a_prev, v_ego, sm['carState'].aEgo,
                                            self.force_stop_plan.obstacle_m, action_t,
                                            self.force_stop_plan.model_approach_age_s, self.dt)
      candidates.append((stop_target, LongitudinalPlanSource.cruise, False))
    if sm['selfdriveState'].experimentalMode:
      candidates.append((output_a_target_e2e, LongitudinalPlanSource.e2e, output_should_stop_e2e))

    mpc_source = self.mpc.source
    output_a_target, self.mpc.source, _ = min(candidates, key=lambda c: c[0])
    extra_boost_ceiling = min(extra_boost_model, output_a_target)
    without_extra_boost = max(manual_model, personality_model)
    # A curve candidate alone cannot own driver feedback. Lead/e2e braking and
    # an equal or lower SLC ceiling retain their own attribution.
    self.last_curve_ceiling_applied = (curve.effective_mps is not None and self.a_cruise < output_a_target_mpc and
                                      (not sm['selfdriveState'].experimentalMode or self.a_cruise < output_a_target_e2e))
    self.output_should_stop = self.force_stop_plan.should_stop or any(should_stop for _, _, should_stop in candidates)
    if conditional_handoff is None:
      self.experimental_release.reset()
    else:
      mpc_lead_index = {LongitudinalPlanSource.lead0: 0, LongitudinalPlanSource.lead1: 1}.get(mpc_source)
      release_cap = self.experimental_release.step(
        conditional_handoff, project_release(sm, self.CP, sample_now_ns, lead_index=mpc_lead_index,
                                             conditional_handoff=conditional_handoff),
        previous_target=a_prev, target=output_a_target, follow_seconds=float(self.mpc.params[0, 4]),
        blocked=bool(reset_state or self.output_should_stop or self.fcw))
      if release_cap is not None:
        output_a_target = min(output_a_target, release_cap)
    output_a_target = adjust_lead_behavior(
      target=output_a_target, sm=sm, cp=self.CP, now_ns=sample_now_ns, key=conditional_handoff,
      follow_seconds=float(self.mpc.params[0, 4]), mpc_target=output_a_target_mpc,
      cruise_target=self.a_cruise, model_target=output_a_target_e2e, stopping=self.output_should_stop,
      force_stop=self.force_stop_plan.forcing, traffic_mode=traffic_mode, accel_min=ACCEL_MIN)
    if faster_lead_takeoff:
      # Dom takeoff bypasses the standstill cruise slew, never its final bounds.
      takeoff_max = accel_ceiling if sm['selfdriveState'].experimentalMode else get_max_accel(v_ego, faster_takeoffs)
      if selected_acceleration is not None and not sm['selfdriveState'].experimentalMode:
        takeoff_max = selected_acceleration
      if cruise_profile is not None:
        takeoff_max = min(takeoff_max, cruise_profile.acceleration_max)
      if selected_acceleration is not None:
        takeoff_max = min(takeoff_max, selected_acceleration)
      a_total_max = np.interp(v_ego, _TAKEOFF_TOTAL_BP, _TAKEOFF_TOTAL_MAX) if faster_takeoffs else np.interp(v_ego, _A_TOTAL_MAX_BP, _A_TOTAL_MAX_V)
      a_y = v_ego ** 2 * steer_angle_without_offset * CV.DEG_TO_RAD / (self.CP.steerRatio * self.CP.wheelbase)
      takeoff_max = min(takeoff_max, math.sqrt(max(a_total_max ** 2 - a_y ** 2, 0.)), max(0., v_cruise - v_ego))
      takeoff_frame = project_takeoff(
        sm, self.CP, now_ns=sample_now_ns, drive_id=takeoff_drive_id, stop_plan=self.force_stop_plan,
        acceleration_max=takeoff_max, mpc_accel=output_a_target_mpc, follow_seconds=float(self.mpc.params[0, 4]),
        blocked=bool(reset_state or self.fcw or not self.allow_throttle or traffic_mode is not False or curve_offset < 0.0 or
                     self.mpc.solution_status != 0))
      output_a_target, self.output_should_stop = self.lead_takeoff.step(
        True, takeoff_frame, output_a_target, self.output_should_stop)
    else:
      self.lead_takeoff.reset()
    if self.vehicle_far_follow is not None:
      output_a_target = self.vehicle_far_follow.sample(
        sm, now_ns=sample_now_ns, drive_id=drive_id, active=profile_eligible and not reset_state,
        target=float(output_a_target), previous_target=float(a_prev), follow_seconds=float(self.mpc.params[0, 4]),
        blocked=bool(self.output_should_stop or self.fcw or self.force_stop_plan.forcing or
                     self.force_stop_plan.approach_distance_m > 0 or self.mpc.solution_status != 0))
    if self.vision_stop_buffer is not None:
      output_a_target, self.output_should_stop = self.vision_stop_buffer.sample(
        sm, now_ns=sample_now_ns, drive_id=drive_id, target=float(output_a_target),
        stopping=self.output_should_stop, accel_min=ACCEL_MIN,
        active=profile_eligible and not reset_state and self.mpc.solution_status == 0)
    if preap_acceleration_cap is not None:
      output_a_target = min(output_a_target, preap_acceleration_cap)
    if self.traffic_coast is not None:
      output_a_target = self.traffic_coast.update(
        float(output_a_target),
        active=bool(traffic_mode is True and profile_eligible and not reset_state and not self.fcw and not self.output_should_stop and
                    not self.force_stop_plan.forcing and not self.force_stop_plan.should_stop and
                    self.force_stop_plan.approach_distance_m == 0. and not sm['controlsState'].forceDecel and
                    not cs.gasPressed and not cs.brakePressed and not cs.standstill and self.mpc.solution_status == 0 and
                    curve_offset == 0. and not sm['modelV2'].action.shouldStop),
        leads=tuple((bool(lead.present), float(lead.dRel), float(lead.vLead), float(lead.aLeadK))
                    for lead in (sm['radarState'].leadOne, sm['radarState'].leadTwo)),
        v_ego=float(v_ego), mpc_target=float(output_a_target_mpc),
        model_target=float(output_a_target_e2e) if sm['selfdriveState'].experimentalMode else None,
        cruise_target=float(self.a_cruise))
    if self.ford_stop_approach is not None:
      output_a_target, self.output_should_stop = self.ford_stop_approach.sample(
        sm, now_ns=sample_now_ns, drive_id=drive_id, target=float(output_a_target),
        stopping=self.output_should_stop, accel_min=ACCEL_MIN, active=profile_eligible and not reset_state)
    if model_y_no_lead_takeoff and not reset_state and not self.output_should_stop and abs(v_ego) <= MIN_ALLOW_THROTTLE_SPEED:
      # Cruise can be preloaded while CEM holds the brakes. Ramp from the published target when it releases.
      output_a_target = min(output_a_target, max(0., a_prev) + J_CRUISE_VALS[0] * self.dt)
    # Own follow law. Its inputs are the ones the stock lead solver used this cycle: its follow time, its acceleration
    # ceiling (the applied profile or the selected curve; limited in turns below), and the effective cruise speed.
    law_accel_max = acceleration_cap if acceleration_cap is not None else get_max_accel(v_ego, faster_takeoffs)
    law_a_total = np.interp(v_ego, FOLLOW_LAW_A_TOTAL_BP, FOLLOW_LAW_A_TOTAL_V)
    law_a_y = v_ego ** 2 * steer_angle_without_offset * CV.DEG_TO_RAD / (self.CP.steerRatio * self.CP.wheelbase)
    law_accel_max = min(law_accel_max, math.sqrt(max(law_a_total ** 2 - law_a_y ** 2, 0.)))
    output_a_target, self.output_should_stop = self._follow_law_step(
      sm, sample_now_ns * 1e-9, float(v_ego), float(v_cruise), float(law_accel_max),
      bool(reset_state or sm['controlsState'].forceDecel),
      float(output_a_target), bool(self.output_should_stop), float(a_prev),
      float(selected_profiles.extra_stopped_gap_m) if profile_eligible and selected_profiles is not None else 0.0)
    self.output_a_target = np.clip(output_a_target, ACCEL_MIN, 0. if downhill_error is not None else accel_ceiling)

    self.extra_boost_mps2 = 0.
    if (converge and traffic_mode is False and not boost_blocked and not self.output_should_stop and self.output_a_target > 0.):
      self.extra_boost_mps2 = max(0., min(self.output_a_target, extra_boost_ceiling) - without_extra_boost)

    self.v_desired_filter.x = self.v_desired_filter.x + self.dt * (self.output_a_target + a_prev) / 2.0

  def _follow_law_enabled(self, now_t):
    if self.follow_law_force is not None:
      return bool(self.follow_law_force)
    if now_t - self._follow_law_check_t > 1.0:
      self._follow_law_check_t = now_t
      try:
        self.follow_law_on = os.path.exists(FOLLOW_LAW_FLAG)
        mtime = os.path.getmtime(FOLLOW_LAW_PARAMS) if os.path.exists(FOLLOW_LAW_PARAMS) else None
        if mtime != self._follow_law_params_mtime:
          self._follow_law_params_mtime = mtime
          overrides = {}
          self.follow_law_gap_offset = None
          if mtime is not None:
            with open(FOLLOW_LAW_PARAMS) as f:
              loaded = json.load(f)
            overrides = {k: v for k, v in loaded.items() if k in self.follow_law.P}
            if type(loaded.get('gap_offset')) in (int, float) and 0.0 <= loaded['gap_offset'] <= 3.0:
              self.follow_law_gap_offset = float(loaded['gap_offset'])
          fresh = LeadFollow(overrides, dt=self.dt)
          self.follow_law.P = fresh.P
      except Exception:
        self.follow_law_on = False
    return self.follow_law_on

  def _follow_law_early(self, v_ego, leads_raw):
    """A radar lead we close in on is handed to the law before it is confirmed, with light braking only, when reaching it
    comfortably already needs braking (and a camera lead too, with early_cam). Returns True once that holds for early_t."""
    P = self.follow_law.P
    b_on = float(P.get('early_b', 0.0))
    need = 0.0
    if b_on > 0.0:
      cam = float(P.get('early_cam', 0.0)); use_al = float(P.get('early_al', 0.0)) > 0.0
      g0 = float(P.get('early_gap', 3.5))
      for lead in leads_raw:
        if lead.present and (lead.radar or (cam > 0.0 and float(getattr(lead, 'modelProb', 0.0)) >= cam)):
          vl = max(float(lead.vLead), 0.0)
          closing = v_ego - vl
          if closing > 0.5:
            n = closing * closing / (2.0 * max(float(lead.dRel) - g0, 1.0))
            al = float(lead.aLeadK)
            if use_al and al < -0.3 and vl > 0.3:
              dec = min(-al, float(P.get('early_al_cap', 1.5)))
              if closing / max(n, 1e-3) > vl / dec:
                n = v_ego * v_ego / (2.0 * max(float(lead.dRel) + vl * vl / (2.0 * dec) - g0, 1.0))
              else:
                n += dec
            need = max(need, n)
    on = getattr(self, '_follow_law_early_on', False)
    self._follow_law_early_on = b_on > 0.0 and (need >= b_on or (on and need >= float(P.get('early_b_off', 0.3))))
    self._follow_law_early_n = getattr(self, '_follow_law_early_n', 0) + 1 if self._follow_law_early_on else 0
    return self._follow_law_early_on and self._follow_law_early_n * self.dt >= float(P.get('early_t', 0.2))

  def _follow_law_tracking(self, leads_raw, now_t):
    """Stand-in for the lead confirmation of the StarPilot version the law was tuned on (its trackingLead came about
    track_t after a lead appeared). track_t = 0 hands every present lead to the law at once."""
    track_t = float(self.follow_law.P.get('track_t', 0.0))
    present = any(lead.present for lead in leads_raw)
    if not present:
      self._follow_law_seen_t = None
      return False
    if getattr(self, '_follow_law_seen_t', None) is None:
      self._follow_law_seen_t = now_t
    return now_t - self._follow_law_seen_t >= track_t

  def _nl_reset(self):
    self._nl_on = False; self._nl_off_t = None; self._nl_out = None; self.nl_dbg = 0.0; self._nl_sign_latch = False

  def _nl_lead_clear(self, sm, leads):
    """True when no lead can explain the model's stop: its plan ends at least nl_rel_m short of where every lead could stop
    (dRel + v^2 / (2 nl_rel_a)). A car already past the light or crossing behind it is such a lead. leads: (dRel, vLead)."""
    P = self.follow_law.P
    margin = float(P.get('nl_rel_m', 0.0))
    if margin <= 0.0 or int(P.get('nl_stop', 0)) != 4:
      return False
    try:
      px = sm['modelV2'].position.x
      end = float(px[-1]) if len(px) == ModelConstants.IDX_N else math.inf
    except Exception:
      return False
    if not math.isfinite(end):
      return False
    a = max(float(P.get('nl_rel_a', 3.0)), 0.5)
    return all(math.isfinite(d) and math.isfinite(v) and end + margin < d + max(v, 0.0) ** 2 / (2.0 * a) for d, v in leads)

  def _nl_no_lead(self, sm, leads_raw):
    """No radar lead, or (nl_rel_m) only leads beyond the model's stop for 3 cycles in a row."""
    present = [(float(l.dRel), float(l.vLead)) for l in leads_raw if l.present]
    if not present:
      self._nl_clear_n = 0
      return True
    self._nl_clear_n = getattr(self, '_nl_clear_n', 0) + 1 if self._nl_lead_clear(sm, present) else 0
    return self._nl_clear_n >= 3

  def _nl_holding(self, v_ego, leads_raw):
    """B is standing for a light and a radar lead shows up: keep the hold? (nl_hold_lead 1 = always, 2 = unless a close lead pulls away)"""
    P = self.follow_law.P
    hl = int(P.get('nl_hold_lead', 0))
    if not (int(P.get('nl_stop', 0)) == 4 and getattr(self, '_nl_on', False) and v_ego < 0.3 and hl > 0):
      return False
    if hl >= 2:
      for l in leads_raw:
        if l.present and float(l.dRel) < float(P.get('nl_hold_d', 10.0)) and float(l.vLead) >= float(P.get('nl_hold_v', 1.0)):
          return False
    return True

  def _nl_sign_feed(self, sm, now_t, v_ego=None, leads_raw=()):
    """Every cycle, also while B is off: when the car last moved, when a lead was last there while it moved (nl_stand_free),
    and when the camera sign reader last saw a STOP sign."""
    P = self.follow_law.P
    if v_ego is not None and v_ego >= 0.3:
      self._nl_moving_t = now_t
      if any(bool(l.present) for l in leads_raw) and not self._nl_lead_clear(sm, [(float(l.dRel), float(l.vLead)) for l in leads_raw if l.present]):
        self._nl_lead_mov_t = now_t
    if float(P.get('nl_sign_t', 0)) <= 0:
      return
    try:
      mono = int(sm.logMonoTime['slcVisionObservation'])
      if mono <= 0 or mono == getattr(self, '_nl_sign_mono', 0):
        return
      self._nl_sign_mono = mono
      signs = sm['slcVisionObservation'].vision.stopSigns
      if str(signs.status) == 'valid' and any(float(d.confidence) >= float(P.get('nl_sign_conf', 0.8)) for d in signs.detections):
        self._nl_sign_seen_t = now_t
    except Exception:
      return

  def _nl_sign_recent(self, now_t):
    t = float(self.follow_law.P.get('nl_sign_t', 0))
    return bool(t > 0 and now_t - getattr(self, '_nl_sign_seen_t', -1e9) <= t)

  def _nolead_stop(self, sm, now_t, v_ego, prev_a, leads_raw):
    """B: (a, stop) when the model predicts a stop and there is no lead of any kind, else None (caller resets)."""
    P = self.follow_law.P
    mode = int(P.get('nl_stop', 0))
    # Standing for a light, a lead that shows up (cross traffic, a car pulling in) must not release the hold (nl_hold_lead).
    holding = self._nl_holding(v_ego, leads_raw)
    if mode <= 0 or (not self._nl_no_lead(sm, leads_raw) and not holding):
      return None
    md = sm['modelV2']
    try:
      if len(md.leadsV3) and float(md.leadsV3[0].prob) >= float(P['nl_lead_prob']) and not getattr(self, '_nl_on', False):
        if not self._nl_lead_clear(sm, [(float(md.leadsV3[0].x[0]), float(md.leadsV3[0].v[0]))]):
          return None
      vx = np.asarray(md.velocity.x, dtype=float); px = np.asarray(md.position.x, dtype=float)
      a_model = float(md.action.desiredAcceleration); m_stop = bool(md.action.shouldStop)
    except Exception:
      return None
    if len(vx) != ModelConstants.IDX_N or len(px) != ModelConstants.IDX_N or not (np.isfinite(vx).all() and np.isfinite(px).all()):
      return None
    below = np.nonzero(vx < float(P['nl_v_end']))[0]
    predicted = len(below) > 0
    released = bool(vx.min() > float(P['nl_rel']))
    d_stop = float(px[below[0]]) if predicted else 1e3
    a_req = -float(P['nl_k']) * v_ego ** 2 / (2.0 * max(d_stop - float(P['nl_margin']), 0.5))
    a_guid = max(a_req, float(P['nl_amin']))
    if mode == 4:
      short = bool(px[-1] < v_ego * float(P['nl_T'])) or predicted
      go = bool(a_model > float(P['nl_go']) and not m_stop)
      if float(P.get('nl_go_px', 0.0)) > 0.0 and v_ego < 0.3:
        # standing: the go is a plan through the junction with a clear positive action; the stop bit flickers on red and clears late on green
        go = bool(px[-1] > float(P['nl_go_px']) and a_model > float(P['nl_go_a']))
      if not getattr(self, '_nl_on', False):
        # nl_stand: already standing with no lead and the model not saying go (Enhanced Stop let go after its 2 s, or engaged at a light)
        stand = bool(float(P.get('nl_stand', 0)) > 0 and v_ego < 0.3 and not go and
                     getattr(self, '_nl_moving_t', -1e9) - getattr(self, '_nl_lead_mov_t', -1e9) >= float(P.get('nl_stand_free', 2.0)))
        if not stand and not (short and v_ego <= float(P['nl_vmax']) and v_ego > 0.5 and a_model <= -float(P['nl_on'])):
          return None
        self._nl_on = True; self._nl_off_t = None; self._nl_out = min(float(prev_a), 0.0) if stand else float(prev_a)
      elif v_ego < 0.3 and (getattr(self, '_nl_sign_latch', False) or self._nl_sign_recent(now_t)):
        # a STOP sign was just seen: the model's go is not enough, the driver's gas releases (it makes the plan inactive)
        self._nl_off_t = None; self._nl_sign_latch = True
      elif go if v_ego < 0.3 else (a_model > float(P['nl_go']) or not short):
        # standing: only the model's own go (stop bit off and positive action) lets go; moving: go or a long plan again
        self._nl_off_t = now_t if self._nl_off_t is None else self._nl_off_t
        if now_t - self._nl_off_t >= float(P['nl_go_t'] if float(P.get('nl_go_px', 0.0)) > 0.0 and v_ego < 0.3 else P['nl_off_t']) - 1e-3:
          return None
      else:
        self._nl_off_t = None
      cmd = max(float(P['nl_k']) * a_model if a_model < 0.0 else a_model, float(P['nl_amin']))
      cmd = max(cmd, self._nl_out - float(P['nl_jerk']) * self.dt) if cmd < self._nl_out else cmd
      if v_ego < 0.3:
        cmd = min(cmd, 0.0)   # standing for the light: hold until the model's go releases B
      self._nl_out = cmd; self.nl_dbg = cmd
      return cmd, bool(v_ego < 0.3)
    if not getattr(self, '_nl_on', False):
      start = predicted and v_ego <= float(P['nl_vmax']) and (
        (mode == 1 and a_model <= -float(P['nl_on'])) or (mode >= 2 and (a_guid <= -float(P['nl_on']) or (mode == 2 and a_model <= -float(P['nl_on'])))))
      if not start:
        return None
      self._nl_on = True; self._nl_off_t = None; self._nl_out = float(prev_a)
    else:
      if released or not predicted:
        self._nl_off_t = now_t if self._nl_off_t is None else self._nl_off_t
        if released and now_t - self._nl_off_t >= float(P['nl_off_t']):
          return None
      else:
        self._nl_off_t = None
    cmd = a_model if mode == 1 else (min(a_model, a_guid) if mode == 2 else a_guid)
    if not predicted:
      cmd = max(cmd, min(a_model, 0.0))   # stop no longer seen: no guidance, only the model's own braking until release
    cmd = max(cmd, self._nl_out - float(P['nl_jerk']) * self.dt) if cmd < self._nl_out else cmd
    self._nl_out = cmd
    stop = bool(v_ego < 0.3 and (m_stop or (predicted and d_stop < 5.0)))
    self.nl_dbg = cmd
    return cmd, stop

  def _follow_law_step(self, sm, now_t, v_ego, v_cruise, accel_max, inactive, stock_a, stock_stop, prev_a, extra_gap):
    """Replace the stock reaction to a lead by the follow law. Returns (a_target, should_stop).
    Without a lead, in Experimental mode, while a stop is being forced or when the law is switched off this
    returns the stock values unchanged."""
    forced = bool(self.force_stop_plan.forcing or self.force_stop_plan.should_stop)
    radar = sm['radarState']
    leads_raw = (radar.leadOne, radar.leadTwo)
    enabled = self._follow_law_enabled(now_t)
    # The law was calibrated on distances already reduced by the old "increased stopped distance" setting, at every speed.
    # "gap_offset" in the JSON keeps that; without it the extra stopped gap saved in this version is used the same way.
    if self.follow_law_gap_offset is not None:
      extra_gap = self.follow_law_gap_offset
    extra_gap = extra_gap if math.isfinite(extra_gap) and 0.0 < extra_gap <= 3.048 else 0.0
    # camera speed-collapse detector: fed every cycle, so it is ready the moment the law is needed
    vc = enabled and self.follow_law.cam_feed(now_t, v_ego, [
      (max(float(l.dRel) - extra_gap, 0.0), float(l.vLead), float(l.aLeadK), int(bool(l.radar)), float(getattr(l, 'modelProb', 0.0)))
      if l.present else None for l in leads_raw])
    self._nl_sign_feed(sm, now_t, v_ego, leads_raw)
    early = False
    tracked = self._follow_law_tracking(leads_raw, now_t)
    if not tracked:
      tracked = early = bool(self._follow_law_early(v_ego, leads_raw) or vc)
    else:
      self._follow_law_early_on = False; self._follow_law_early_n = 0
    leads = [(max(float(lead.dRel) - extra_gap, 0.0), float(lead.vLead), float(lead.aLeadK), int(bool(lead.radar)))
             if (lead.present and tracked) else None for lead in leads_raw]
    experimental_mode = bool(sm['selfdriveState'].experimentalMode)
    # While StarPilot is forcing a stop (red light, stop sign) the stock plan used to drive alone, also behind a queue.
    # With forced_min the law keeps running there and the harder of the two brakings is used.
    forced_min = bool(self.follow_law.P.get('forced_min', 0))
    # nl_forced: B also runs beside StarPilot's forced stop. It can only add braking there, and its hold is already on when that stop lets go.
    nl_forced = bool(self.follow_law.P.get('nl_forced', 0))
    lead_sources = (LongitudinalPlanSource.lead0, LongitudinalPlanSource.lead1)
    handback = bool(stock_stop and self.mpc.source not in lead_sources and radar.leadOne.present and
                    float(radar.leadOne.dRel) - extra_gap > max(FOLLOW_LAW_HANDBACK_GAP, FOLLOW_LAW_HANDBACK_T * v_ego))
    both = forced_min and (forced or handback)
    use = (
      enabled and not experimental_mode and not inactive and
      any(l is not None for l in leads) and ((not forced and not handback) or both)
    )
    if not use:
      if self.follow_law_active:
        self._follow_law_release_t = now_t
      self.follow_law_active = False
      self.follow_law.update(now_t, v_ego, [], 0.0, 0.0)
      out = stock_a
      # right after the law lets go, do not let the stock plan jump the acceleration up
      if now_t - self._follow_law_release_t < FOLLOW_LAW_HANDOFF_TIME and not inactive:
        out = min(out, self._follow_law_last_out + FOLLOW_LAW_HANDOFF_JERK * self.dt)
      stop_out = stock_stop
      # B: no radar and no model lead at all -> the model's stop (red light, stop sign) may lower the command; never raises it
      nl = self._nolead_stop(sm, now_t, v_ego, prev_a, leads_raw) if (enabled and not experimental_mode and not inactive and (not forced or nl_forced)) else None
      if nl is None:
        self._nl_reset()
      else:
        out = min(out, nl[0]); stop_out = bool(stock_stop or nl[1])
      self._follow_law_last_out = out
      return out, stop_out

    # behind a lead that pulls away the acceleration ceiling of the aggressive mode may be raised by acc_boost
    # (1 = as set), never above 2 m/s2; the other modes keep their own ceiling
    boost = float(self.follow_law.P.get('acc_boost', 1.0))
    try:
      pers = int(sm['selfdriveState'].personality.raw)
    except Exception:
      pers = 1
    if boost > 1.0 and pers == 0:
      accel_max = min(accel_max * boost, max(accel_max, 2.0))
    # acceleration allowed by the set speed (curves and speed limits arrive through v_cruise)
    cruise_err = float(v_cruise) - v_ego
    a_cap = min(accel_max, max(FOLLOW_LAW_CRUISE_GAIN * cruise_err, FOLLOW_LAW_CRUISE_MIN))
    if self.mpc.source == LongitudinalPlanSource.cruise and cruise_err < 1.0:
      # at or above the set speed the stock cruise plan decides
      stock_cap = stock_a
      slack = float(self.follow_law.P.get('cruise_slack', 0.0))
      if slack > 0.0:
        # ...but its solver also starts braking for a far lead while its source still reads 'cruise'. That reaction
        # belongs to the law, so the stock plan may brake only this much harder than the set speed itself asks.
        stock_cap = max(stock_a, max(FOLLOW_LAW_CRUISE_GAIN * cruise_err, FOLLOW_LAW_CRUISE_MIN) - slack)
      a_cap = min(a_cap, stock_cap) if cruise_err > 0.0 else stock_cap
    try:
      t_follow = float(self.mpc.params[0, 4])
    except Exception:
      t_follow = float(get_T_FOLLOW(sm['selfdriveState'].personality))
    a, stop, _ = self.follow_law.update(now_t, v_ego, leads, t_follow, float(accel_max),
                                        a_cap=float(a_cap), a_prev=prev_a, mode=pers)
    if early:
      # not confirmed yet: light braking only; the law's own state follows what is really commanded
      e_a = float(self.follow_law.P.get('early_a', -1.2)); e_j = float(self.follow_law.P.get('early_j', 1.2))
      if vc:
        # the camera's speed reading of the lead is collapsing: a standing car is being revealed, firmer braking is allowed
        e_a = min(e_a, -float(self.follow_law.P.get('vc_cap', 2.5))); e_j = max(e_j, float(self.follow_law.P.get('vc_j', 3.5)))
      a = max(float(a), min(e_a, float(prev_a)), float(prev_a) - e_j * self.dt)
      self.follow_law.a_out = a
    if both:
      a = min(float(a), float(stock_a)); stop = bool(stop or stock_stop)
    # B: a lead appeared while B holds the car for a light -> keep the hold (min); otherwise B is off whenever the law follows a lead
    nl = None
    if ((self._nl_holding(v_ego, leads_raw) or float(self.follow_law.P.get('nl_rel_m', 0.0)) > 0.0) and
        not experimental_mode and (not forced or nl_forced)):
      nl = self._nolead_stop(sm, now_t, v_ego, prev_a, leads_raw)
    if nl is None:
      if getattr(self, '_nl_on', False):
        self._nl_reset()
    else:
      a = min(float(a), nl[0]); stop = bool(stop or nl[1])
    self.follow_law_active = True
    self._follow_law_last_out = a
    return float(a), bool(stop)

  def publish(self, sm, pm):
    plan_send = messaging.new_message('longitudinalPlan')

    plan_send.valid = sm.all_checks(NATIVE_PLAN_INPUTS)

    longitudinalPlan = plan_send.longitudinalPlan
    longitudinalPlan.modelMonoTime = sm.logMonoTime['modelV2']
    longitudinalPlan.processingDelay = (plan_send.logMonoTime - sm.logMonoTime['modelV2']) / 1e9
    longitudinalPlan.solverExecutionTime = self.mpc.solve_time

    longitudinalPlan.speeds = self.v_desired_trajectory.tolist()
    longitudinalPlan.accels = self.a_desired_trajectory.tolist()
    longitudinalPlan.jerks = self.j_desired_trajectory.tolist()

    longitudinalPlan.hasLead = sm['radarState'].leadOne.present
    longitudinalPlan.longitudinalPlanSource = self.mpc.source
    longitudinalPlan.fcw = self.fcw

    longitudinalPlan.aTarget = float(self.output_a_target)
    longitudinalPlan.accelBoost = float(self.accel_boost.total_boost)
    longitudinalPlan.shouldStop = bool(self.output_should_stop)
    longitudinalPlan.allowBrake = True
    longitudinalPlan.allowThrottle = bool(self.allow_throttle)

    companion = messaging.new_message('starpilotLongitudinalPlan')
    companion.logMonoTime = plan_send.logMonoTime
    companion.valid = bool(plan_send.valid and 0 < self.plan_drive_id < longitudinalPlan.modelMonoTime <= plan_send.logMonoTime)
    hold = companion.starpilotLongitudinalPlan
    hold.version = 1
    hold.sourcePlanMonoTime = plan_send.logMonoTime
    hold.modelMonoTime = longitudinalPlan.modelMonoTime
    hold.driveStartMonoTime = self.plan_drive_id
    hold.forceStopHolding = bool(self.force_stop_plan.manual_hold)
    hold.forceStopBraking = bool(self.force_stop_distance_braking and self.force_stop_plan.forcing and
                                self.force_stop_plan.should_stop)
    hold.forceStopEpisodeMonoTime = self.force_stop_plan.episode_ns
    pm.send('longitudinalPlan', plan_send)
    hold.departureAlertKind, hold.departureAlertMonoTime = self.departure_notifications.sample(sm, self.CP, self)
    hold.extraBoostMps2 = float(self.extra_boost_mps2)
    pm.send('starpilotLongitudinalPlan', companion)

