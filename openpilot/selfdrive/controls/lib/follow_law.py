"""Lead following law (traffic crawl, slowing and stopped leads). Self-contained: no openpilot imports, so the same file runs
in the planner and in offline simulation.

Idea, in the order the code applies it:
  1. Desired gap  s_des = S0 + T*v  (never tighter than the driver's own measured curve).
  2. Target speed relative to the lead grows with the spare gap (close a surplus calmly, rebuild a deficit calmly).
  3. Lead acceleration is estimated here from raw radar speed (the stock estimate lags 0.4 s and is 2.5x too small).
  4. Braking for a slower lead ramps in from "coast" to a comfortable constant deceleration, then to what is physically needed.
  5. A separate safety bound: the deceleration needed to keep a minimum gap if the lead keeps braking. It can only add braking.
"""
import math

DEFAULTS = dict(
  s0=4.2,            # m, gap at standstill (radar distance)
  t_user=0.85,       # s, the driver's own time gap in traffic (used above the table)
  # the driver's own steady gap by speed (m/s -> m), median of 45 h of logs
  user_bp=[0.0, 0.6, 1.9, 3.9, 7.2, 10.8, 14.4, 18.9], user_gap=[4.2, 4.4, 4.8, 7.6, 10.9, 14.0, 17.5, 19.7],
  nominal_s0=6.0,    # m, stop distance of the stock planner; keeps each mode's current gap at speed
  nom_low_v=0.0,     # m/s: below this the mode's time gap enters the floor only in proportion to speed (0 = off)
  kv=0.8,            # 1/s, speed tracking gain
  kc=0.22,           # 1/s, how fast a gap error is closed (m/s of speed difference per metre)
  kc_low=1.0, kc_v0=3.0, kc_v1=8.0,   # at crawl speeds a surplus gap is closed briskly instead of creeping
  b_soft=0.8,        # m/s2, below this needed deceleration: no braking yet
  b_app=1.3,         # m/s2, comfortable approach deceleration
  need_gain=1.1,     # margin on physically needed deceleration
  ka_pos=1.0,        # share of the lead's positive acceleration that is fed forward
  al_dead=0.2,       # m/s2, deadband on the lead acceleration estimate (its noise while the lead is steady)
  ff_near=0.6,       # share of the lead's braking that is mirrored with some spare gap
  ff_tight=0.7, ff_tight_t=0.5,   # ...and with no spare gap (full), blending over 0.5 s of spare gap
  x_dead=0.0,        # m/s, soft deadband on small closing speeds
  ramp_pow=1.5,      # shape of the braking ramp between the calm and the maximum closing speed
  ff_t0=0.5, ff_t1=2.5, ff_far=0.3,   # lead braking is mirrored fully within 0.5 s of spare gap, 30% beyond 2.5 s
  al_mix=0.5,        # share of the stock (smooth, slower) lead acceleration in the comfort estimate
  brake_on=0.4,      # m/s2, the lead counts as braking below minus this
  j_comfort=1.5, u_def0=0.6, u_def1=0.8, u_ttc0=4.0, u_ttc1=2.0, u_lag0=1.0, u_lag1=1.5,   # urgency-scaled jerk (0 = off)
  j_fine=1.0, j_gate=0.35,   # m/s3 and m/s2: slew rate while the target is within j_gate of the output
  al_win=0.45,       # s, window of the lead acceleration estimate
  al_max=2.5, al_min=-5.0,
  j_up=3.0,          # m/s3, how fast braking is released
  j_rel=0.0, rel_dv0=0.3, rel_dv1=0.5, rel_al=-0.3,   # m/s3: brake release rate once we are no faster than a lead that is not braking (0 = off)
  j_up_pos=2.0,      # m/s3, how fast acceleration builds
  vl_tau=0.15,        # s, low-pass on the radar lead speed used by the comfort law
  j_dn=3.5,          # m/s3, how fast comfort braking builds
  j_dn_safe=10.0,    # m/s3, when the safety bound asks
  s_min0=2.5, s_min_t=0.12,   # m and s: minimum gap the safety bound defends
  react=0.3,         # s, own reaction (actuator) time in the safety bound
  safe_rel=0.0,      # m/s2 per s: how fast the safety bound lets go after it stops asking (0 = at once, as before)
  b_safe_full=2.0, j_dn_safe_soft=3.5,   # safety ramp: j_dn_safe_soft below b_safe_on, full j_dn_safe from b_safe_full
  b_safe_on=2.0,     # m/s2, above this the safety bound may build braking at j_dn_safe
  safe_gain=1.1, safe_b0=1.0, safe_b1=2.0,   # bound is silent below 1.0 m/s2 needed, full above 2.0
  brake_t0=1.5, brake_t1=8.0, brake_a0=1.5, brake_a1=3.0,   # lead braking up to 1.5 m/s2 is assumed to last 1.5 s, 3 m/s2 and harder 8 s
  stop_vl=0.4, stop_v=1.0, stop_e=0.3, stop_e_v=0.8,
  go_n=3, go_vl=0.4, go_gap=0.15, go_vl_sure=0.8, go_e=1.5,   # measured on 73 real stops: 1 false release (was 5 with 3 x 0.3 m/s, +0.12 m)
    # release: lead moving for 0.15 s and the gap opened, or lead clearly moving, or it crept away
  a_min=-3.5,
  pre_safe=0.0,      # m/s2: comfort target <= safety requirement + this margin (0 = off)
  end_taper_v=4.0, end_a0=0.3, end_k=0.6, end_smin=3.6, end_gain=1.1,  # m/s, m/s2, 1/s: output braking <= a0 + k*v below end_taper_v (0 = off)
  taper_v=0.0, taper_a0=0.25, taper_a1=1.0, taper_margin=0.0,   # m/s, m/s2, m/s2, m: final-approach taper (0 = off)
  lead2_comfort=1,   # 0: comfort from the nearest lead only (the second lead still enters the safety bound)
  lead_soft_T=0.25,  # m/s2: temperature of the soft minimum over two leads (0 = hard minimum)
  stop_out_v=0.3,    # m/s: 'stop' is reported to the controller only below this speed (the law itself brakes above it)
  alp_tau0=0.1, alp_tau1=0.2,    # s, low-pass of the lead's positive acceleration below 2 m/s and above 6 m/s (0 = off)
  j_up_roll=3.0,     # m/s3, how fast acceleration builds once rolling (j_up_pos applies at launch)
  acc_over=0.7, acc_floor=1.2,   # m/s2: close behind a lead accelerate at most lead acceleration + acc_over (0 = off)
  pre_go=0, pre_vl=0.15, pre_gap=0.05, pre_window=0.45, pre_a=0.3,   # early brake release on a weak sign of lead motion
  acc_boost=1.0,     # (read by the planner hook) factor on the mode's acceleration ceiling while following a lead
  forced_min=0,      # 1 (read by the planner hook): during a forced stop (red light) use min(law, stock) instead of stock alone
  launch_step=0,     # 1: apply the launch command at once when the lead moves off (0 = ramp at j_up_pos)
  launch_v=0.4, launch_a0=0.9,   # m/s, m/s2: command cap until the car rolls (0 = off)
  crawl_v=2.0, crawl_a0=0.5, crawl_k=0.8,   # lead slower than 2 m/s: acceleration capped at 0.5 + 0.8 x lead speed (+ its own acceleration)
  stop_slack=0.4, stop_need_gain=1.2,   # m, -: rolling in stopped mode: stand at s0 - slack at the latest, 20% margin
  still_dead=2.5,    # m, standing behind a standing lead: up to this much surplus gap is left alone
  # --- corridor mode: between a near and a far gap the car is left alone (holds speed or coasts on lift-off regen);
  # braking and acceleration are sized by what is needed right now to arrive at the bound matched to the lead
  band=1,
  core='eidm',                        # 'band' (corridor), 'point' (band=0), 'eidm' (Enhanced IDM + CAH)
  e_a=1.6, e_b=1.6, e_free_pow=2.0, e_cah_s0=2.0, e_cool=0.99, e_ff=0.8,
  e_a_low=2.2, e_a_v1=4.0,            # m/s2 at standstill, m/s where it blends into e_a
  e_ff_dead_low=0.4, e_ff_cap_low=0.5,  # m/s2: low-speed feed-forward deadband and cap
                   # m/s2: below e_ff_v0 only lead acceleration above this is followed
  e_ff_v0=3.0, e_ff_v1=6.0,           # m/s: feed-forward fades in between these speeds (radar noise dominates in a jam)
  e_vmin_close=0.0,                   # m/s: same floor when closing in (damping at crawl speeds)
  e_vmin=3.0, e_s0_frac=0.7,          # anticipation speed floor (m/s) for a lead pulling away; floor of s* as a share of s0
  hold_j=0.0, hold_al=0.5,            # m/s3, m/s2: brake release rate while the lead still brakes harder than hold_al (0 = off)
  # the brake is let go faster the further the command is below what the law itself asks for: from rel_s0 m/s2 of difference
  # the release rate rises from the comfort rate to rel_sj m/s3 at rel_s0 + rel_s1 (0 = off). Without it a hard brake is
  # released at the comfort rate while we are still closing in slowly, and the car ends up several km/h below the lead.
  rel_s0=0.4, rel_s1=0.0, rel_sj=3.0,
  e_open_band=0.0, e_open_band2=0.01,  # a deficit below band is not restored by braking; full e_open from band + band2
  # lead source changes (radar <-> camera) and track jumps: the own lead-acceleration estimate must not read the step
  # in reported speed as braking. sw_guard=0 keeps the old behaviour.
  sw_guard=0, sw_dv=0.6, sw_jump=2.5, sw_same_d=3.5, sw_tau=0.8,   # m/s per 50 ms step, m, m, s
  al_min_span=0.0,                    # s of history the own estimate needs after a reset (0 = four samples, as before)
  g_al_on_vis=0.0, g_dv_vis=3.0,      # m/s2, m/s: stop guidance entry for a camera-only lead (0 = off)
  vis_vl_tau=0.5, vis_s_k=0.06,       # camera-only lead: slower filters on its speed and distance (they are noisy)
  e_match=0,                          # 1: the gap-keeping branch still matches the lead's speed (no dead zone below e_open_dv)
  e_smooth=0, e_open_dv_w=0.3,        # 1: blend the gap-keeping floor in over e_open_dv .. +w (m/s) instead of switching
  e_mirror=1.0,                       # 1: when not closing in, accelerate at least as the lead does (gap kept, not opened)
  e_open=0.0, e_open_dv=0.3,          # m/s2, m/s: gentlest gap restoration when not closing in
  g_soft=0.0, g_soft_gap=0.0,         # m/s2, m: stop guidance may stop closer than g_gap (down to g_soft_gap, or end_smin if 0) rather than brake harder than g_soft (0 = off)
  go_hold=0.0,                        # s: after moving off, 'stopped' is not re-entered for this long unless the lead stands again (0 = off)
  go_al=0.0, go_vl2=0.2,              # m/s2, m/s: also release when the lead moves at go_vl2 for two samples and its filtered acceleration exceeds go_al (0 = off)
  mode_std={}, mode_rel={},           # parameter overrides while the standard / relaxed driving mode is selected (aggressive = the base set)
  go_kick=0.0, go_kick_t=1.5,         # m/s2, s: after the release behind a lead that keeps moving off, command go_kick at once instead of waiting
                                      # until the gap exceeds the standstill gap (the car needs ~0.9 s before it rolls); 0 = off
  g_relax=0, g_relax_al=0.8, g_relax_gain=1.08,   # cap braking at what a stop behind the lead's stopping point needs
  g_al_on=1.6, g_al_off=0.2, g_vmax=17.0,   # m/s2, m/s2, m/s: stop guidance for a lead braking harder than 1 m/s2 below 60 km/h
  g_lag=0.3,
  s_k=0.15,                           # gain of the gap estimate toward the radar distance per 50 ms (1 = raw distance)
  sd_time=0.0, sd_bypass=0.6,         # s, m/s2: SmoothDamp time of the comfort target (0 = off); bypass for sudden braking
  g_al_dv=0.0, g_dv=5.0, g_vl_dv=10.0,   # m/s2, m/s, m/s: stop guidance also for a slow lead that is slowing while we close in fast (a queue far ahead); 0 = off
  g_fade_dv=0.0,                      # 1/s: that early entry comes in gradually (0 = at once); the usual entry conditions still switch at once
  noacc_dv=0.0, noacc_al0=0.3, noacc_al1=0.7,   # m/s: no acceleration toward a lead that is slower and braking; full effect from this closing speed (0 = off)
  # steady following: while nothing a driver would notice is happening (the lead holds its speed within a few km/h, the
  # gap is about right, nobody brakes) small speed differences and gap errors are left to the gap instead of being
  # chased with the accelerator. The gains come back at once when the car closes in, the lead brakes or the gap gets
  # short, and within calm_tau when the lead really pulls away. calm = 0 switches it off.
  calm=0.0, calm_gv=0.25, calm_ge=0.35, calm_ga=0.0,       # share of the speed-difference, gap-error and lead-acceleration response kept
  calm_dvc0=0.4, calm_dvc1=0.9,       # m/s closing speed: full calm below, none above (taken at once)
  calm_dvo0=0.6, calm_dvo1=1.2,       # m/s the lead is faster: same, on a smoothed difference
  calm_alb0=0.25, calm_alb1=0.5,      # m/s2 lead braking (at once)
  calm_ala0=0.35, calm_ala1=0.7,      # m/s2 lead accelerating (smoothed)
  calm_ed0=0.05, calm_ed1=0.10,       # share of the desired gap that is missing (at once)
  calm_es0=0.08, calm_es1=0.16,       # share of the desired gap in surplus
  calm_v0=5.0, calm_v1=8.0,           # m/s: not in stop-and-go
  calm_dl0=0.0, calm_dl1=1.2, calm_tl=4.0,   # m/s, m/s, s: the lead's speed has moved this far from its own recent average (0 = not used)
  calm_tau=0.8, calm_tin=2.0,         # s: smoothing of the "pulling away" signals; time to return to full calm
  calm_gvc=0.0,                       # share of the speed-difference response kept while closing in (0 = same as calm_gv)
  calm_tp=0.0,                        # s: the gap error is judged where it will be this far ahead (authority returns before the edge)
  g_fade_in=0.0, g_fade_out=0.0,      # 1/s: crossfade rates of the stop guidance (0 = switch instantly)
  g_vmin=1.0, g_vlead=4.0, g_lead_b=1.0, g_gap=4.2, g_on0=0.3, g_on1=0.9, g_gain=1.15, g_low_v=3.0, g_low_min=0.25,   # stop guidance: start fading in at 0.3 m/s2 needed, full from 0.9
  # early hand-over: a radar lead that StarPilot does not track yet (its flag waits for the model path and a 0.5 s filter) is given
  # to the law at once when reaching it comfortably already needs early_b m/s2 of braking; let go again below early_b_off. 0 = off
  # Until StarPilot confirms the lead the law may brake no harder than early_a (a phantom radar object then costs only a
  # light, short slow-down), and the lead must have been there for early_t seconds (drops single-sample radar flicker).
  early_b=0.0, early_b_off=0.3, early_gap=3.5, early_a=-1.2, early_t=0.2, early_j=1.2,   # early_j: how fast (m/s3) that light braking may build up
  early_cam=0.0,                      # > 0: a camera-only lead with at least this probability may start that light braking too
  early_al=0.0, early_al_cap=1.5,     # 1: the need counts the lead's own deceleration (up to early_al_cap), also when the lead will stop first
  # StarPilot 7.x has no lead confirmation flag; the planner hook can emulate the one the law was tuned with (4a553da9 trackingLead
  # came about 0.5 s after a lead appeared): a lead seen for less than track_t s gets only the early light braking. 0 = hand over at once.
  track_t=0.0,
  # B (redlight/, offline): stop for a red light / stop sign with no lead from Scarab's plan. 0 = off (identical to the port).
  nl_stop=0,         # 1 = model action while the plan speed reaches ~0; 2 = min(action, stop-distance guidance); 3 = guidance only;
                     # 4 = model action x nl_k while the plan is short (end of plan < v * nl_T, as CEM's stop-light test) or reaches ~0
  nl_v_end=1.0,      # m/s: a stop is predicted when the plan speed falls below this within the horizon
  nl_rel=2.5,        # m/s: ...and is no longer predicted when the whole plan stays above this (hysteresis)
  nl_on=0.6,         # m/s2: guidance demand that starts the stop (modes 2/3); mode 1 starts when the action is below -nl_on
  nl_k=1.0,          # gain on the constant-deceleration demand v^2 / 2 (d_stop - margin)
  nl_margin=2.0,     # m kept short of the plan's stop point
  nl_vmax=25.0,      # m/s: not above this speed
  nl_lead_prob=0.5,  # model lead probability that counts as a lead
  nl_off_t=0.3,      # s the stop must be absent before letting go
  nl_jerk=2.5,       # m/s3: entry slew of the stop command
  nl_amin=-3.0,      # m/s2 floor of the stop command
  nl_T=7.7,          # s: mode 4 plan-length test (CEM 'model stop time')
  nl_hold_lead=0,    # mode 4, standing for a light and a radar lead appears: 0 = the law takes over at once, 1 = keep holding (delays queue
                     # launches), 2 = keep holding unless that lead is close and pulling away (a queue lead: nl_hold_d, nl_hold_v)
  nl_hold_d=10.0,    # m: nl_hold_lead 2 - a lead nearer than this...
  nl_hold_v=1.0,     # m/s: ...and faster than this ends the hold (cross traffic reads ~0 m/s or is farther away)
  nl_stand=0,        # mode 4: 1 = the hold may also begin at standstill (no lead, model not saying go), e.g. when Enhanced Stop lets go after 2 s,
  nl_stand_free=2.0, # s: ...but only if no lead was present for this long before the car came to rest (first in line, not a queue with radar dropouts)
  nl_sign_t=0.0,     # s: a camera STOP sign seen this recently makes the standing hold wait for the driver (gas); 0 = off
  nl_sign_conf=0.8,  # confidence of the camera STOP detection that counts
  nl_rel_m=0.0,      # m: > 0 = a lead that could stop only this far beyond the end of the model's plan does not switch B off (car already past the light, cross traffic); 0 = any lead does
  nl_rel_a=3.0,      # m/s2: braking assumed for that lead
  nl_forced=0,       # 1 = B also runs (as a minimum) while StarPilot forces a stop, so the model's harder braking and the hold are not lost
  nl_go_px=0.0,      # m: > 0 = standing, the go is a model plan longer than this with an action above nl_go_a for nl_go_t (instead of nl_go and the stop bit)
  nl_go_a=0.15,      # m/s2
  nl_go_t=0.1,       # s
  nl_go=0.1,         # m/s2: mode 4 lets go when the model action stays above this for nl_off_t
  cruise_slack=0.0,                  # m/s2 (read by the planner hook): at the set speed the stock plan may brake at most this much harder than the set speed asks (0 = stock decides, as before)
  g_on0_vis=0.0, g_on1_vis=0.0,      # m/s2: stop-guidance thresholds for a camera-only lead (0 = the same as for a radar lead)
  # camera speed collapse: a standing car that only the camera sees is first reported as moving, and its speed reading then
  # falls faster than any car brakes (the estimate is converging on zero). While that goes on the lead is taken as stopping
  # hard, so braking starts before the radar confirms it. vc_on = slope threshold in m/s2 over vc_win seconds (0 = off);
  # only for a lead already slower than vc_vl and at least vc_dv slower than us, when stopping behind it needs vc_need;
  # held for vc_hold seconds after the last such sample; this rule alone brakes no harder than vc_cap, built up at vc_j.
  vc_on=0.0, vc_win=0.6, vc_vl=12.5, vc_dv=6.0, vc_need=1.5, vc_al=4.0, vc_cap=2.5, vc_hold=1.0, vc_j=3.5, vc_prob=0.5,
  # gap relaxation: when the law takes over, or the car ahead is replaced by a closer one (cut-in), and we are not closing
  # in fast, the wanted gap starts at the present gap and grows back to the mode's gap at relax_rate m/s - the gap is
  # opened by easing off, not by braking for it. Never below s0 + relax_tmin seconds, at most relax_frac of the gap. 0 = off
  relax_rate=0.0, relax_frac=0.45, relax_tmin=0.7, relax_vmin=5.0, relax_dv0=1.0, relax_dv1=3.0, relax_jump=0,   # relax_jump 1: also when the radar object is replaced
  relax_open=0.0,   # while the gap is being grown back: how much easing off (m/s2) is allowed for it when the lead holds its speed
  # e_open (gentle opening of a short gap) only while the lead is not pulling away by itself and above crawl speed. 0 = always
  e_open_away=0.0, e_open_v0=3.0, e_open_v1=6.0,
  band_lo=0.8, band_hi=1.35,          # near and far bound as a share of the desired gap's speed-dependent part
  coast_bp=[0.0, 1.5, 4.2, 6.9, 10.4, 14.6, 19.4, 25.0, 31.0],            # m/s
  coast_a=[0.0, 0.0, -0.16, -0.33, -0.38, -0.40, -0.43, -0.48, -0.50],    # m/s2 with no pedal, measured on this car
  coast_n0=0.3, coast_n1=0.6,         # coasting fades in between 30% and 60% of "coasting alone would be enough"
  band_b0=0.6,                        # m/s2, needed deceleration at which braking starts at crawl speeds
  band_x_dead=0.3,                    # m/s, opening slower than this is ignored inside the corridor
  band_al_dead=0.3,                   # m/s2, lead acceleration below this is ignored inside the corridor
  j_dn_pos=1.5,                       # m/s3, how fast positive acceleration is reduced (no braking involved)
  # at speed the lead's small accelerations are followed with a smaller share and a gentler build-up (they are what makes
  # tight following feel jerky); below ff_hi_v0 (moving off, low speeds) and behind a lead that clearly pulls away nothing changes
  ff_hi_v0=0.0, ff_hi_v1=0.0,         # m/s: blend range (0 = off)
  ka_pos_hi=0.0, e_ff_hi=0.0,         # shares used above ff_hi_v1 instead of ka_pos / e_ff (0 = keep)
  j_up_hi=0.0,                        # m/s3: acceleration build-up above ff_hi_v1 unless the lead is pulling away (0 = keep)
  coast_x=0.0,                        # m/s, if > 0: full lift-off from this closing speed anywhere inside the corridor
  band_open=1,                        # 1: in the near half the gap may open toward the middle; 0: match the lead's speed at once
  band_gain=1.05,                     # margin on the needed deceleration
  band_acc_gain=1.0,
  v_free=3.0,        # m/s of closing speed allowed at most for closing a far gap (on top of what the gap law gives)
)


class LeadAccel:
  """Least-squares slope of raw lead speed over a short window. Resets when the tracked object changes."""
  def __init__(self, win):
    self.win = win; self.buf = []
    self.d_prev = None
    self.vl_f = None
    self.s_f = None
    self.alp = 0.0
    self.src = None; self.vl_prev = None; self.off = 0.0; self.off_t = 0.0
    self.jump = 2.5; self.min_span = 0.0
    self.fresh = True; self.relax = 0.0; self.jumped = False
    self.calm = 0.0; self.xf = 0.0; self.alf = 0.0; self.vls = 0.0

  def update(self, t, d_rel, v_lead, v_ego, dt):
    if self.d_prev is not None and abs(d_rel - self.d_prev - (v_lead - v_ego) * dt) > self.jump:
      self.buf = []; self.vl_f = None; self.alp = 0.0; self.s_f = None; self.off = 0.0
      self.jumped = True
    self.d_prev = d_rel
    self.buf.append((t, v_lead))
    while self.buf and t - self.buf[0][0] > self.win + 1e-6:
      self.buf.pop(0)
    n = len(self.buf)
    if n < 4 or (self.min_span > 0.0 and t - self.buf[0][0] < self.min_span - 1e-6):
      return None
    mt = sum(x[0] for x in self.buf) / n; mv = sum(x[1] for x in self.buf) / n
    den = sum((x[0] - mt) ** 2 for x in self.buf)
    return sum((x[0] - mt) * (x[1] - mv) for x in self.buf) / den if den > 1e-9 else None

  def reset(self):
    self.buf = []; self.d_prev = None; self.vl_f = None; self.alp = 0.0; self.s_f = None
    self.src = None; self.vl_prev = None; self.off = 0.0
    self.fresh = True; self.relax = 0.0; self.jumped = False
    self.calm = 0.0; self.xf = 0.0; self.alf = 0.0; self.vls = 0.0


class LeadFollow:
  def __init__(self, params=None, dt=0.05):
    self.P = dict(DEFAULTS); self.P.update(params or {})
    self.dt = dt
    self.est = [LeadAccel(self.P['al_win']), LeadAccel(self.P['al_win'])]
    self.a_out = 0.0; self.active = False; self.stopped = False
    self.s_ref = 0.0; self.go_cnt = 0; self.pre_t = None
    self.dbg = {}
    self.dbg_in = {}
    self.stop_dbg = None
    self.g_mode = False
    self.g_w = 0.0
    self.g_ramp = [0.0, 0.0]; self._k = 0   # per lead: how far the early (far queue) entry has faded in
    self._calm_k = [0.0, 0.0]
    self.sd_x = None; self.sd_v = 0.0
    self.e_dbg = {}
    self._vision = False
    self.vc_buf = [[], []]; self.vc_t = [None, None]; self.vc_a = [None, None]; self.vc_active = False
    self.as_f = 99.0
    self.go_t = None
    self._p_cur = None; self._p_base = None; self._p_mode = {}
    self.go_cnt2 = 0

  def desired_gap(self, v, t_follow):
    """The driver's own measured gap, or the selected mode's present nominal gap where that is wider."""
    P = self.P
    v = max(v, 0.0)
    bp, gp = P['user_bp'], P['user_gap']
    if v >= bp[-1]:
      user = gp[-1] + P['t_user'] * (v - bp[-1])
    else:
      i = 0
      while v > bp[i + 1]: i += 1
      user = gp[i] + (gp[i + 1] - gp[i]) * (v - bp[i]) / (bp[i + 1] - bp[i])
    ramp = min(max((v - 5.0) / 10.0, 0.0), 1.0)
    k = min(v / P['nom_low_v'], 1.0) if P['nom_low_v'] > 0.0 else 1.0   # crawling: the driver's own gap, not the mode's time gap
    return max(user, P['s0'] + t_follow * v * k + (P['nominal_s0'] - P['s0']) * ramp)

  def coast_accel(self, v):
    P = self.P; bp, av = P['coast_bp'], P['coast_a']
    if v >= bp[-1]: return av[-1]
    i = 0
    while v > bp[i + 1]: i += 1
    return av[i] + (av[i + 1] - av[i]) * (v - bp[i]) / (bp[i + 1] - bp[i])

  def bounds(self, v, t_follow):
    """Near and far gap of the corridor at speed v."""
    P = self.P
    mid = self.desired_gap(v, t_follow)
    return P['s0'] + P['band_lo'] * (mid - P['s0']), P['s0'] + P['band_hi'] * (mid - P['s0']), mid

  def _band(self, s, v, vl, al, tight_ff, t_follow, a_max):
    """Corridor comfort law. Returns acceleration and the gap error against the middle (for the stop logic)."""
    P = self.P
    g_min, g_max, mid = self.bounds(v, t_follow)
    x = v - vl                                   # + closing, - opening
    a_lead = min(al, 0.0) * tight_ff + P['ka_pos'] * max(al, 0.0)   # share of the lead's own acceleration we follow
    coast = self.coast_accel(v)
    if s < g_min:
      # inside the near bound: match the lead's speed and open the gap calmly
      a = a_lead - P['kv'] * (x - P['kc'] * (s - g_min))
    elif x > 0.0:
      # closing: acceleration needed now to be matched to the lead when the near bound is reached
      # (the lead's own braking counts only here, as part of what is needed; it is not mirrored)
      a_req = min(al, 0.0) * tight_ff - x * x / (2.0 * max(s - g_min, 1e-3))
      # braking starts when lifting off alone no longer suffices; at crawl speeds, where there is nothing to lift off,
      # when the needed deceleration reaches band_b0 (otherwise the car would creep toward a standing lead from afar)
      low = min(max((P['kc_v1'] - v) / (P['kc_v1'] - P['kc_v0']), 0.0), 1.0)
      free = min(coast, -P['band_b0'] * low, -0.05)     # the deceleration that costs nothing (lift-off)
      if a_req <= free:
        a = free + P['band_gain'] * (a_req - free)       # brake by exactly what is needed
      else:
        w = min(max((a_req / free - P['coast_n0']) / (P['coast_n1'] - P['coast_n0']), 0.0), 1.0)
        if P['coast_x'] > 0.0 and s <= g_max:
          w = max(w, min(x / P['coast_x'], 1.0))         # optional: lift off whenever the gap is closing inside the corridor
        a = w * free                                     # nothing, fading into coasting as the bound nears
      a = max(a, min(al, 0.0) * tight_ff - P['kv'] * x)  # the bound is not a wall
    else:
      # the lead is faster: do not fall behind. In the near half of the corridor the gap may open (slow drift is ignored);
      # beyond the far bound the gap is closed at a calm speed (brisk at crawl speeds)
      if s > g_max:
        e = s - g_max
        w = 0.0 if al < -P['brake_on'] else min(max((P['kc_v1'] - max(v, vl)) / (P['kc_v1'] - P['kc_v0']), 0.0), 1.0)
        c = min((P['kc'] + (P['kc_low'] - P['kc']) * w) * e, math.sqrt(2.0 * P['b_soft'] * e), P['v_free'])
      else:
        if P['band_open']:
          c = -max(P['kc'] * (mid - s), 0.0) - P['band_x_dead'] * min(max((g_max - s) / max(g_max - mid, 0.1), 0.0), 1.0)
        else:
          c = -P['band_x_dead'] if (s < mid and al < P['band_al_dead']) else 0.0   # only a slow drift is ignored
      a = max(P['kv'] * (c - x), 0.0) + P['ka_pos'] * max(al - P['band_al_dead'], 0.0)
    if x > 0.0 and s > g_max:
      # closing from beyond the far bound: aim for the calm closing speed, never slower
      e = s - g_max
      w = 0.0 if al < -P['brake_on'] else min(max((P['kc_v1'] - max(v, vl)) / (P['kc_v1'] - P['kc_v0']), 0.0), 1.0)
      c = min((P['kc'] + (P['kc_low'] - P['kc']) * w) * e, math.sqrt(2.0 * P['b_soft'] * e), P['v_free'])
      a = max(a, P['kv'] * (c - x)) if x < c else a
    return min(a, a_max), s - mid, dict(g_min=g_min, g_max=g_max, coast=coast)

  def _eidm(self, s, v, vl, al, t_follow, a_max):
    """Enhanced IDM / ACC model (Treiber & Kesting, 'Traffic Flow Dynamics' ch. 11; Kesting, Treiber, Helbing 2010):
    IDM with the desired gap taken from the driver's own table, blended with the constant-acceleration heuristic (CAH),
    so that a short gap alone does not cause hard braking when the lead is not actually slowing down ("coolness").
    Returns the comfort acceleration and the gap error against the desired gap."""
    P = self.P
    am, b = P['e_a'], P['e_b']
    dv = v - vl                                       # approach rate, + when closing
    s_des = self.desired_gap(v, t_follow) - getattr(self, '_relax', 0.0)
    # a lead pulling away is anticipated even from standstill (plain IDM multiplies by our own speed, which is 0 there)
    v_ant = max(v, P['e_vmin']) if dv < 0.0 else max(v, P['e_vmin_close'])   # closing in is anticipated at crawl speeds too
    s_star = max(P['s0'] * P['e_s0_frac'], s_des + v_ant * dv / (2.0 * math.sqrt(am * b)))
    z = s_star / max(s, 0.1)
    # acceleration side: stronger at crawl speeds (moving off with the queue), the gap dynamics keep the nominal a and b
    am_acc = P['e_a_low'] + (am - P['e_a_low']) * min(max(v / P['e_a_v1'], 0.0), 1.0)
    a_idm = am * (1.0 - z * z) if z >= 1.0 else am_acc * (1.0 - z ** P['e_free_pow'])
    # CAH: the acceleration that just avoids collision if the lead keeps its current acceleration (no reaction time)
    al_t = min(al, am)
    s_c = max(s - P['e_cah_s0'], 0.1)
    den = vl * vl - 2.0 * s_c * al_t
    if vl * dv <= -2.0 * s_c * al_t and den > 1e-3:
      a_cah = v * v * al_t / den
    else:
      a_cah = al_t - (dv * dv / (2.0 * s_c) if dv > 0.0 else 0.0)
    def cool(ai):
      if ai >= a_cah:
        return ai
      c = P['e_cool']
      return (1.0 - c) * ai + c * (a_cah + b * math.tanh((ai - a_cah) / b))
    a = cool(a_idm)
    # the same response with the gap deficit taken out: what is left is plain speed matching (used by the gap-keeping branch)
    z_m = max(P['s0'] * P['e_s0_frac'], s_des + v_ant * dv / (2.0 * math.sqrt(am * b))) / max(s, s_des, 0.1)
    a_match = cool(am * (1.0 - z_m * z_m) if z_m >= 1.0 else am_acc * (1.0 - z_m ** P['e_free_pow']))
    ff_w = min(max((v - P['e_ff_v0']) / max(P['e_ff_v1'] - P['e_ff_v0'], 0.1), 0.0), 1.0)
    # lead acceleration feed-forward: fully once rolling; at crawl speeds only the part above a noise deadband
    al_ff = ff_w * max(al, 0.0) + (1.0 - ff_w) * min(max(al - P['e_ff_dead_low'], 0.0), P['e_ff_cap_low'])
    ka, eff = P['ka_pos'], P['e_ff']
    if P['ff_hi_v1'] > 0.0:
      w_hi = min(max((v - P['ff_hi_v0']) / max(P['ff_hi_v1'] - P['ff_hi_v0'], 0.1), 0.0), 1.0)
      if P['ka_pos_hi'] > 0.0: ka += (P['ka_pos_hi'] - ka) * w_hi
      if P['e_ff_hi'] > 0.0: eff += (P['e_ff_hi'] - eff) * w_hi
    a += ka * al_ff * eff
    if P['noacc_dv'] > 0.0 and a > 0.0 and dv > 0.0 and al < -P['noacc_al0']:
      # closing in on a lead that is braking: a driver does not press the accelerator, however large the gap still is
      a *= 1.0 - min(dv / P['noacc_dv'], 1.0) * min((-al - P['noacc_al0']) / max(P['noacc_al1'] - P['noacc_al0'], 0.01), 1.0)
    # not closing in and the lead is not braking hard: a short gap is restored gently, never by braking harder than
    # the lead plus e_open (otherwise the car "builds distance" with a brake check)
    # weights instead of on/off conditions, so radar noise around a threshold cannot make the target chatter
    w_dv = min(max((P['e_open_dv'] + P['e_open_dv_w'] - dv) / P['e_open_dv_w'], 0.0), 1.0) if P['e_smooth'] else float(dv <= P['e_open_dv'])
    w_al = min(max((al + 2.0 * P['brake_on'] + 0.3) / 0.3, 0.0), 1.0) if P['e_smooth'] else float(al > -P['brake_on'] * 2.0)
    w_keep = w_dv * w_al
    self.e_dbg = dict(a_idm=a_idm, a_cah=a_cah, dv=dv, w_keep=w_keep, a_pre=a, al_e=al, z=z)
    if w_keep > 0.0:
      deficit = 1.0 - s / max(s_des, 0.1)                # share of the desired gap that is missing
      w_open = min(max((deficit - P['e_open_band']) / max(P['e_open_band2'], 0.01), 0.0), 1.0)
      if P['e_open_away'] > 0.0:
        w_open *= min(max((dv + P['e_open_away']) / P['e_open_away'], 0.0), 1.0) * min(max((v - P['e_open_v0']) / max(P['e_open_v1'] - P['e_open_v0'], 0.1), 0.0), 1.0)
      floor = min(al, 0.0) + P['e_mirror'] * ka * al_ff - P['e_open'] * w_open   # keep the gap: follow the lead's own speed changes
      rl = getattr(self, '_relax', 0.0)
      if rl > 0.0 and P['relax_open'] > 0.0:
        # recovering the gap after a take-over: ease off for it, but not while the lead is pulling away by itself
        floor -= P['relax_open'] * min(rl, 1.0) * min(max((dv + 0.5) / 0.5, 0.0), 1.0)
      if P['e_match']:
        # ...and keep matching its speed: a slow closing speed is answered in proportion instead of being ignored until
        # it crosses e_open_dv (that on/off switch made a brake pulse every few seconds behind a lead that eases off)
        floor = min(floor, a_match + P['e_mirror'] * ka * al_ff)
      a = a + w_keep * max(floor - a, 0.0)
      self.e_dbg['floor'] = floor
    # stopping behind a lead that stands or is stopping: constant-deceleration guidance to the standstill gap.
    # If we follow it exactly the needed deceleration stays constant, so the braking is linear.
    self.stop_dbg = None
    # while the lead brakes: never brake harder than needed to stop at g_gap behind the point where the lead itself would
    # stop. If the lead only slows down this bound is looser than following it, so it changes nothing there.
    if P['g_relax'] and al < -P['g_relax_al'] and v > P['g_vmin']:
      d_r = s + vl * vl / (2.0 * max(-al, P['g_lead_b'])) - P['g_gap']
      if d_r > 0.5:
        a = max(a, -P['g_relax_gain'] * v * v / (2.0 * d_r))
    # entered when the lead is slow and braking, or clearly braking hard at any speed up to g_vmax; kept until it speeds up
    enter = (vl < P['g_vlead'] and (vl < 1.0 or al < -P['brake_on'])) or (al < -P['g_al_on'] and vl < P['g_vmax'])
    if self._vision and P['g_al_on_vis'] > 0.0:
      # camera-only lead: its acceleration comes from the stock filter, which reads about half of the real braking.
      # A lead that is already clearly slower and still slowing down is treated as heading for a stop.
      enter = enter or (al < -P['g_al_on_vis'] and dv > P['g_dv_vis'] and vl < P['g_vmax'])
    slow = False
    if P['g_al_dv'] > 0.0 and not enter and al < -P['g_al_dv'] and dv > P['g_dv'] and vl < P['g_vl_dv']:
      # a slow lead far ahead that keeps slowing while we come up fast is a queue: plan the stop now, at a steady low
      # deceleration, instead of waiting until it is nearly standing and then braking hard. This entry fades in.
      enter = slow = True
    self.g_mode = v > P['g_vmin'] and (enter or (self.g_mode and (al < -P['g_al_off'] or vl < 1.0) and vl < P['g_vmax']))
    # crossfade (as game engines blend animations): the guidance weight moves smoothly instead of switching
    tgt = 1.0 if self.g_mode else 0.0
    rate = P['g_fade_in'] if tgt > self.g_w else P['g_fade_out']
    self.g_w += max(min(tgt - self.g_w, rate * self.dt), -rate * self.dt) if rate > 0.0 else (tgt - self.g_w)
    k_ = self._k; step = P['g_fade_dv'] * self.dt if P['g_fade_dv'] > 0.0 else 1.0
    if slow: self.g_ramp[k_] = min(self.g_ramp[k_] + step, 1.0)
    elif enter: self.g_ramp[k_] = 1.0
    elif not self.g_mode: self.g_ramp[k_] = 0.0
    else: self.g_ramp[k_] = min(self.g_ramp[k_] + step, 1.0) if 0.0 < self.g_ramp[k_] < 1.0 else 1.0   # held: finish a fade in progress
    g_w = self.g_w * self.g_ramp[k_] if self.g_mode else self.g_w
    if g_w > 0.0 and v > P['g_vmin']:
      d_lead = vl * vl / (2.0 * max(-al, P['g_lead_b'])) if (vl > 0.3 and self.g_mode) else 0.0
      d = s + d_lead - P['g_gap'] - v * P['g_lag'] - P['taper_margin']   # the car answers ~0.3 s late: plan from where it will be
      if P['g_soft'] > 0.0:
        # already close and rolling: a driver stops a little closer instead of braking hard for the usual gap
        d_far = s + d_lead - (P['g_soft_gap'] if P['g_soft_gap'] > 0.0 else P['end_smin']) - v * P['g_lag']
        d = min(max(d, v * v / (2.0 * P['g_soft'])), max(d_far, d))
      b_req = v * v / (2.0 * max(d, 0.5))
      lowv = min(max(v / P['g_low_v'], P['g_low_min']), 1.0)
      # a camera-only lead reads faster than it is, so its needed deceleration is understated: it may keep earlier thresholds
      vis = self._vision and P['g_on1_vis'] > 0.0
      on0, on1 = (P['g_on0_vis'] if vis else P['g_on0']) * lowv, (P['g_on1_vis'] if vis else P['g_on1']) * lowv
      if b_req >= on0:
        w = min((b_req - on0) / (on1 - on0), 1.0) * g_w
        a_g = -b_req * P['g_gain']
        a = min(a, 0.0) * (1.0 - w) + a_g * w + max(a, 0.0) * (1.0 - g_w)
        self.stop_dbg = b_req
    if P['taper_v'] > 0.0 and self.g_mode and v < P['taper_v'] and vl < 0.5:
      # the last metre: deceleration fades with speed, as a driver eases off the brake before the car stops
      a = max(a, -(P['taper_a0'] + (P['taper_a1'] - P['taper_a0']) * v / P['taper_v']))
    return min(a, a_max), s - s_des

  def _one(self, k, t, v, lead, t_follow, a_max):
    """Comfort law and safety bound for one lead. lead = (d_rel, v_lead, a_lead_stock)."""
    P = self.P
    s, vl, al_stock = lead[0], lead[1], lead[2]
    src = lead[3] if len(lead) > 3 else None          # 1 radar, 0 camera only, None unknown
    vl = max(vl, 0.0)
    E = self.est[k]
    vision = False
    if P['sw_guard']:
      E.jump = P['sw_jump']; E.min_span = P['al_min_span']
      changed = src is not None and E.src is not None and src != E.src
      stepped = E.vl_prev is not None and abs(vl - E.vl_prev) > P['sw_dv']    # > 12 m/s2 between two samples: not one object
      if changed or stepped:
        # the same car reported by another sensor (about the same distance): its speed did not really jump. Carry the
        # difference over and let it fade, so the camera's lower speed reading is taken in gradually.
        # Only at the radar -> camera hand-over itself: a later step in the camera's own reading is new information
        # (it has found slower traffic further ahead) and is taken at once.
        same = changed and src == 0 and E.d_prev is not None and abs(s - E.d_prev) < P['sw_same_d']
        off = (E.vl_f if E.vl_f is not None else E.vl_prev) - vl if same else 0.0
        E.buf = []; E.vl_f = None; E.s_f = None; E.d_prev = None
        E.off = off; E.off_t = t
        if not same: E.jumped = True
      E.src = src; E.vl_prev = vl
      vision = src == 0
    al = E.update(t, s, vl, v, self.dt)
    if al is None or vision:
      al = al_stock                 # camera-only lead: its raw speed is too noisy to differentiate
    al = min(max(al, P['al_min']), P['al_max'])
    if vl < 0.3 and al < 0.0:
      al = 0.0                      # a stopped lead does not keep decelerating
    al_raw = al
    vl_raw = vl
    self._vision = vision
    vl_tau = P['vis_vl_tau'] if vision else P['vl_tau']
    E.vl_f = vl if E.vl_f is None else E.vl_f + min(self.dt / max(vl_tau, self.dt), 1.0) * (vl - E.vl_f)
    vl = max(E.vl_f, 0.0)                                         # comfort law: radar speed steps smoothed; safety bound: raw
    if E.off != 0.0:
      w_off = math.exp(-(t - E.off_t) / max(P['sw_tau'], 0.05))
      if w_off < 0.02: E.off = 0.0
      vl = max(vl + E.off * w_off, 0.0)
    # gap estimate for the comfort law: predicted from the speed difference, nudged toward the radar distance (alpha filter);
    # removes distance noise without lagging behind real closing or opening. The safety bound keeps the raw distance.
    s_raw = s
    if P['s_k'] < 1.0:
      if E.s_f is None or abs(s - E.s_f) > 3.0:
        E.s_f = s
      else:
        E.s_f += (vl_raw - v) * self.dt
        E.s_f += (P['vis_s_k'] if vision else P['s_k']) * (s - E.s_f)
      s = E.s_f
    # comfort uses a calmer estimate (own, blended with the smooth stock one); the safety bound below uses the most pessimistic
    al = (1.0 - P['al_mix']) * al + P['al_mix'] * min(max(al_stock, P['al_min']), P['al_max'])
    al = math.copysign(max(abs(al) - P['al_dead'], 0.0), al)     # ignore estimate noise while the lead is steady
    braking = al < -P['brake_on']
    # the lead's positive acceleration is followed quickly at launch and smoothly once rolling (it wobbles; nothing is at stake)
    tau_p = P['alp_tau0'] + (P['alp_tau1'] - P['alp_tau0']) * min(max((v - 2.0) / 4.0, 0.0), 1.0)
    E.alp = E.alp + min(self.dt / max(tau_p, self.dt), 1.0) * (max(al, 0.0) - E.alp)
    al = min(al, 0.0) + E.alp
    s_des = self.desired_gap(v, t_follow)
    e = s - s_des
    x = v - vl                                                   # closing speed (+ = we are faster)
    dvc = max(x, 0.0)
    # closing speed we aim for (calm) and the most we allow (comfortable braking still reaches the desired gap)
    if e > 0.0:
      w = 0.0 if braking else min(max((P['kc_v1'] - max(v, vl)) / (P['kc_v1'] - P['kc_v0']), 0.0), 1.0)
      c_lo = min((P['kc'] + (P['kc_low'] - P['kc']) * w) * e, math.sqrt(2.0 * P['b_soft'] * e), P['v_free'])
      c_hi = math.sqrt(2.0 * P['b_app'] * e)
    else:
      c_lo = c_hi = P['kc'] * e
    if x <= c_lo:
      a_rel = P['kv'] * (c_lo - x)                               # too slow for the gap: gain speed
      if braking and x > 0.0:
        a_rel = 0.0                                              # ...but not toward a lead that is still slowing
    elif x < c_hi:
      a_rel = -P['b_app'] * ((x - c_lo) / (c_hi - c_lo)) ** P['ramp_pow']   # braking ramps in smoothly
    elif e > 0.0:
      a_rel = -(P['b_app'] + P['need_gain'] * (x * x / (2.0 * e) - P['b_app']))   # what physics needs, held steady
    else:
      a_rel = -P['kv'] * (x - c_hi)                              # inside the desired gap: match the lead's speed
    if x > 0.0:
      # the desired gap is not a wall: never brake harder for it than plain speed matching would
      xs = x - P['x_dead'] * math.tanh(x / P['x_dead']) if P['x_dead'] > 0.0 else x
      a_rel = max(a_rel, -P['kv'] * (xs - min(c_lo, 0.0)))
    # the lead's own acceleration: mirrored fully when close, less when far (the closing-speed terms cover the rest)
    far = min(max((e / max(v, 3.0) - P['ff_t0']) / (P['ff_t1'] - P['ff_t0']), 0.0), 1.0)
    tight = min(max(1.0 - e / (P['ff_tight_t'] * max(v, 3.0)), 0.0), 1.0)       # 1 with no spare gap, 0 from ff_tight_t seconds of spare gap
    ff = (P['ff_near'] + (P['ff_tight'] - P['ff_near']) * tight) * (1.0 - (1.0 - P['ff_far']) * far)
    al_ff = min(al, 0.0) * ff + P['ka_pos'] * max(al, 0.0)
    a = min(a_rel + al_ff, a_max)
    band_dbg = {}
    self._relax = 0.0
    if P['relax_rate'] > 0.0:
      s_full = self.desired_gap(v, t_follow)
      if E.fresh or (E.jumped and P['relax_jump']):
        w_dv = min(max((P['relax_dv1'] - (v - vl)) / max(P['relax_dv1'] - P['relax_dv0'], 0.01), 0.0), 1.0)
        ok = v > P['relax_vmin'] and src != 0            # camera-only leads: their distance jumps about, no relaxation
        E.relax = w_dv * min(max(s_full - max(s, P['s0'] + P['relax_tmin'] * v), 0.0), P['relax_frac'] * s_full) if ok else 0.0
      else:
        E.relax = max(min(E.relax - P['relax_rate'] * self.dt, s_full - s), 0.0)   # grows back; never more than the real shortfall
      self._relax = E.relax
    was_fresh = E.fresh or E.jumped
    E.fresh = False; E.jumped = False
    if P['core'] == 'eidm':
      self._k = k
      w_c = 0.0
      if P['calm'] > 0.0:
        def rmp(z, z0, z1):
          u = min(max((z - z0) / max(z1 - z0, 1e-3), 0.0), 1.0)
          return u * u * (3.0 - 2.0 * u)
        s_d = max(self.desired_gap(v, t_follow) - self._relax, 0.1)
        x_c = v - vl
        k_f = min(self.dt / max(P['calm_tau'], self.dt), 1.0)
        E.xf += k_f * (x_c - E.xf); E.alf += k_f * (al - E.alf)
        E.vls += min(self.dt / max(P['calm_tl'], self.dt), 1.0) * (vl - E.vls)
        if was_fresh: E.xf = x_c; E.alf = al; E.calm = 0.0; E.vls = vl
        n = max(rmp(x_c, P['calm_dvc0'], P['calm_dvc1']), rmp(-E.xf, P['calm_dvo0'], P['calm_dvo1']),
                rmp(-al, P['calm_alb0'], P['calm_alb1']), rmp(E.alf, P['calm_ala0'], P['calm_ala1']),
                rmp((s_d - min(s, s - x_c * P['calm_tp'])) / s_d, P['calm_ed0'], P['calm_ed1']), rmp((max(s, s - E.xf * P['calm_tp']) - s_d) / s_d, P['calm_es0'], P['calm_es1']),
                1.0 - rmp(v, P['calm_v0'], P['calm_v1']), rmp(abs(vl - E.vls), P['calm_dl0'], P['calm_dl1']) if P['calm_dl0'] > 0.0 else 0.0)
        tgt = 0.0 if (vision or self.stopped or self.g_mode or self._relax > 0.0) else P['calm'] * (1.0 - n)
        E.calm = min(tgt, E.calm + self.dt / max(P['calm_tin'], self.dt))
        w_c = E.calm
      if w_c > 0.0:
        a, e = self._eidm(s_d + (s - s_d) * (1.0 - w_c * (1.0 - P['calm_ge'])), v, v - x_c * (1.0 - w_c * (1.0 - (P['calm_gvc'] if (x_c > 0.0 and P['calm_gvc'] > 0.0) else P['calm_gv']))), al * (1.0 - w_c * (1.0 - P['calm_ga'])), t_follow, a_max)
        e = s - s_d
      else:
        a, e = self._eidm(s, v, vl, al, t_follow, a_max)
      self._calm_k[k] = w_c
    elif P['band']:
      tight_b = P['ff_near'] + (P['ff_tight'] - P['ff_near']) * min(max(1.0 - (s - self.bounds(v, t_follow)[0]) / (P['ff_tight_t'] * max(v, 3.0)), 0.0), 1.0)
      a, e, band_dbg = self._band(s, v, vl, al, tight_b, t_follow, a_max)
    if vision and self.vc_a[k] is not None:
      a = min(a, self.vc_a[k])                  # camera speed collapse: see cam_feed
    al_b = min(al_raw, 0.0)
    a_need = -dvc * dvc / (2.0 * e) if e > 0.0 else 0.0
    a_free = a_rel
    v_tgt = vl + c_lo
    # safety bound: the deceleration needed to keep at least s_min if the lead goes on braking.
    s = s_raw
    vl = vl_raw
    dvc = max(v - vl, 0.0)
    # A light brake tap is assumed to fade within brake_t0 seconds; hard braking is assumed to continue (up to a full stop).
    s_min = P['s_min0'] + P['s_min_t'] * v
    al_p = min(al_b, min(al_stock, 0.0))
    hold = P['brake_t0'] + (P['brake_t1'] - P['brake_t0']) * min(max((-al_p - P['brake_a0']) / (P['brake_a1'] - P['brake_a0']), 0.0), 1.0)
    v_end = max(vl + al_p * hold, 0.0)
    dv_end = v - v_end
    a_req = 0.0
    if dv_end > 0.0:
      gain_room = (vl - v_end) ** 2 / (2.0 * -al_p) if al_p < -0.05 else 0.0    # the lead still travels while it slows
      room = s - s_min - dv_end * P['react'] + gain_room
      a_req = -dv_end * dv_end / (2.0 * max(room, 0.05))
    # no bound while the needed deceleration is comfortable; then it ramps in without a step
    n = -a_req
    if n <= P['safe_b0']: a_safe = 99.0
    elif n < P['safe_b1']: a_safe = -P['safe_gain'] * P['safe_b1'] * (n - P['safe_b0']) / (P['safe_b1'] - P['safe_b0'])
    else: a_safe = -P['safe_gain'] * n
    d = dict(e=e, s_des=s_des, al=al, v_tgt=v_tgt, a_need=a_need, a_req=a_req, a_free=a_free); d.update(band_dbg)
    d.update(getattr(self, 'e_dbg', {}))
    return a, a_safe, d

  def cam_feed(self, t, v, leads):
    """Camera speed-collapse detector. Fed every planner cycle with the raw leads (d_rel, v_lead, a_lead, radar, prob) or None,
    also while the law is not in control, so it needs no warm-up when it takes over. Returns True while it asks for braking."""
    P = self.P
    self.vc_active = False
    for k in range(2):
      L = leads[k] if k < len(leads) else None
      self.vc_a[k] = None
      if P['vc_on'] <= 0.0 or L is None or L[3] or (len(L) > 4 and L[4] < P['vc_prob']):
        self.vc_buf[k] = []; self.vc_t[k] = None
        continue
      s, vl = L[0], max(L[1], 0.0)
      B = self.vc_buf[k]
      B.append((t, vl))
      while B and t - B[0][0] > P['vc_win'] + 1e-6:
        B.pop(0)
      nb = len(B)
      need = v * v / (2.0 * max(s + vl * vl / (2.0 * P['vc_al']) - P['g_gap'] - v * P['g_lag'], 0.5))
      if nb >= 6 and t - B[0][0] >= P['vc_win'] - self.dt - 1e-6:
        mt = sum(x[0] for x in B) / nb; mv = sum(x[1] for x in B) / nb
        den = sum((x[0] - mt) ** 2 for x in B)
        slope = sum((x[0] - mt) * (x[1] - mv) for x in B) / den if den > 1e-9 else 0.0
        if slope <= -P['vc_on'] and vl < P['vc_vl'] and v - vl >= P['vc_dv'] and need >= P['vc_need']:
          self.vc_t[k] = t
      if self.vc_t[k] is not None:
        if t - self.vc_t[k] <= P['vc_hold'] and v - vl >= 0.5 * P['vc_dv'] and vl < P['vc_vl'] + 2.0:
          self.vc_a[k] = -min(need * P['g_gain'], P['vc_cap']); self.vc_active = True
        else:
          self.vc_t[k] = None
    return self.vc_active

  def update(self, t, v, leads, t_follow, a_max, a_cap=99.0, a_prev=None, standstill=False, mode=0):
    """leads: list of up to two (d_rel, v_lead, a_lead_stock) or None. a_cap: acceleration of the cruise/no-lead plan.
    Returns (a_target, should_stop, active). mode: 0 aggressive (base parameters), 1 standard, 2 relaxed."""
    if self.P is not self._p_cur:      # first call, or the parameter set was replaced from outside (reload, tests)
      self._p_base = self.P; self._p_mode = {}
    m = mode if mode in (1, 2) else 0
    if m not in self._p_mode:
      ov = (self._p_base.get('mode_std') if m == 1 else self._p_base.get('mode_rel')) if m else None
      self._p_mode[m] = dict(self._p_base, **{k: x for k, x in ov.items() if k in DEFAULTS and not k.startswith('mode_')}) if ov else self._p_base
    self.P = self._p_cur = self._p_mode[m]
    P = self.P
    res = []
    self._lead0_res = None
    for k in range(2):
      if k < len(leads) and leads[k] is not None:
        res.append(self._one(k, t, v, leads[k], t_follow, a_max) + (leads[k],))
        if k == 0: self._lead0_res = res[-1]
      else:
        self.est[k].reset()
    if not res:
      self.active = False; self.stopped = False; self.sd_x = None; self.as_f = 99.0
      return None, False, False
    if a_prev is not None and not self.active:
      self.a_out = a_prev            # bumpless start from whatever was commanded before
    a_c, a_s, d, lead = min(res, key=lambda r: min(r[0], r[1]))
    a_s_all = min(r[1] for r in res)
    if not P['lead2_comfort'] and self._lead0_res is not None:
      # comfort follows the nearest lead only; the car ahead of it still counts in the safety bound
      a_c, _, d, lead = self._lead0_res
      res = [self._lead0_res]
    if len(res) > 1 and P['lead_soft_T'] > 0.0:
      # soft minimum of the two leads' comfort accelerations: no step when the binding lead changes
      T_ = P['lead_soft_T']; vals = [r[0] for r in res]; m_ = min(vals)
      corr = sum(math.exp(-(x - m_) / T_) for x in vals)
      a_c = m_ - T_ * math.log(corr) + T_ * math.log(len(vals)) * (corr - 1.0) / (len(vals) - 1.0) * 0.0
      # unbiased variant: equals the plain minimum when the two values coincide or are far apart
      dlt = sorted(vals)[1] - m_
      a_c = m_ - T_ * math.log(1.0 + math.exp(-dlt / T_)) + T_ * math.log(2.0) * math.exp(-dlt / T_)
    self.dbg_in = dict(a_one=a_c, cap=a_cap, amax=a_max, k=float([r[3] for r in res].index(lead)) if len(res) > 1 else 0.0, n=float(len(res)))
    a_s = min(min(r[1] for r in res), a_s_all)   # the safety bound always covers both leads
    if P['safe_rel'] > 0.0:
      # the bound comes on at once but lets go gradually: its input (lead braking from 0.45 s of radar speed) is noisy,
      # and a bound that switches on and off every sample makes the brake pump at the fast safety ramp
      self.as_f = min(a_s, self.as_f + P['safe_rel'] * self.dt)
      if self.as_f > -0.2: self.as_f = 99.0
      a_s = min(a_s, self.as_f)
    s, vl = lead[0], lead[1]
    a_c = min(a_c, a_cap)
    if P['pre_safe'] > 0.0 and a_s < 9.0:
      # the comfort target follows the safety requirement with a margin, so braking starts earlier and gently and the
      # hard bound (fast ramp) rarely has to take over. The bound itself is unchanged.
      a_c = min(a_c, a_s + P['pre_safe'])
    w_calm = min(self._calm_k[i_] for i_ in range(2) if i_ < len(leads) and leads[i_] is not None) if P['calm'] > 0.0 else 0.0
    # close behind a lead there is no point in accelerating much harder than the lead itself
    if P['acc_over'] > 0.0 and a_c > 0.0 and d['e'] < 0.5 * d['s_des']:
      a_c = min(a_c, max(P['acc_floor'], d['al'] + P['acc_over']))
    # start on time but softly: until the car actually rolls (brake release takes ~0.7 s) hold a small positive command,
    # then let acceleration build at j_up_pos
    if v < P['launch_v'] and P['launch_a0'] > 0.0:
      a_c = min(a_c, P['launch_a0'])
    # behind a standing or crawling lead there is nothing to hurry for: accelerate gently unless it is really pulling away
    if vl < P['crawl_v']:
      a_c = min(a_c, P['crawl_a0'] + P['crawl_k'] * max(vl, 0.0) + max(d['al'], 0.0))
    # stop / go behind a standing lead
    if self.stopped:
      self.s_ref = min(self.s_ref, s) if v < 0.1 else self.s_ref
      go_vl, go_gap, go_n = P['go_vl'], P['go_gap'], P['go_n']
      self.go_cnt = self.go_cnt + 1 if vl > go_vl else 0
      self.go_cnt2 = self.go_cnt2 + 1 if vl >= P['go_vl2'] else 0
      early = P['go_al'] > 0.0 and self.go_cnt2 >= 2 and lead[2] > P['go_al']
      moved = s > self.s_ref + go_gap
      if (self.go_cnt >= go_n and moved) or vl > P['go_vl_sure'] or s > self.s_ref + P['go_e'] or early:
        self.stopped = False; self.go_t = t
    else:
      held = P['go_hold'] > 0.0 and self.go_t is not None and (t - self.go_t) < P['go_hold'] and vl > 0.1   # just released: no flapping
      if not held and vl < P['stop_vl'] and ((v < P['stop_v'] and d['e'] < P['stop_e'] + P['stop_e_v'] * v) or (v < 0.15 and s - P['s0'] < P['still_dead'])):
        self.stopped = True; self.s_ref = s; self.go_cnt = 0; self.go_cnt2 = 0
    # pre-release: on the first weak sign that the lead moves, start releasing the brake (the car needs ~0.7 s before it
    # rolls); if the full release condition does not confirm within pre_window, hold again - before the car has moved
    pre = False
    if self.stopped and P['pre_go'] and vl > P['pre_vl'] and s > self.s_ref + P['pre_gap']:
      if self.pre_t is None:
        self.pre_t = t
      pre = (t - self.pre_t) <= P['pre_window']
    elif not self.stopped or vl <= P['pre_vl']:
      self.pre_t = None
    if self.stopped and pre:
      a_c = min(max(a_c, P['pre_a']), P['launch_a0'] if P['launch_a0'] > 0.0 else 9.0)
    elif self.stopped:
      if v > 0.05:
        b_need = v * v / (2.0 * max(s - P['s0'] + P['stop_slack'], 0.25))
        a_c = min(a_c, -max(0.3, P['stop_need_gain'] * b_need))
        if P['taper_v'] > 0.0 and s > P['s0'] - P['stop_slack']:
          a_c = max(a_c, -(P['taper_a0'] + (P['taper_a1'] - P['taper_a0']) * min(v / P['taper_v'], 1.0)) - max(0.0, P['s0'] - s))
      else:
        a_c = min(a_c, 0.0)
    # critically damped smoothing of the comfort target (Unity Mathf.SmoothDamp, Game Programming Gems 4 ch. 1.10):
    # removes radar-noise tremble without lagging behind steady changes; skipped when the target asks for much more braking
    if P['sd_time'] > 0.0:
      if self.sd_x is None or a_c < self.sd_x - P['sd_bypass']:
        self.sd_x = a_c; self.sd_v = 0.0
      else:
        om = 2.0 / P['sd_time']; xx = om * self.dt; ex = 1.0 / (1.0 + xx + 0.48 * xx * xx + 0.235 * xx * xx * xx)
        ch = self.sd_x - a_c; tmp = (self.sd_v + om * ch) * self.dt
        self.sd_v = (self.sd_v - om * tmp) * ex; self.sd_x = a_c + (ch + tmp) * ex
      a_c = self.sd_x
    # small differences (sensor noise) are followed slowly, real changes at the full rate
    big = abs(a_c - self.a_out) > P['j_gate']
    roll = min(max((v - 2.0) / 4.0, 0.0), 1.0)
    j_up = P['j_up'] if self.a_out < 0.0 else P['j_up_pos'] + (P['j_up_roll'] - P['j_up_pos']) * roll   # brake release is quick; throttle builds fast at launch, gently when rolling
    j_dn = P['j_dn_pos'] if (self.a_out > 0.0 and a_c >= 0.0) else P['j_dn']
    # while the lead is still braking and we are not falling behind, the brake is released only slowly (no on/off pumping)
    if P['hold_j'] > 0.0 and self.a_out < -0.3 and a_c > self.a_out and d['al'] < -P['hold_al'] and v > vl - 0.3:
      j_up = min(j_up, P['hold_j'])
    if P['j_comfort'] > 0.0:
      # comfort jerk unless the situation is urgent: braking clearly short of what is needed, little time to collision,
      # or the lead pulling away fast. The rate rises with urgency smoothly (no step in jerk).
      ttc = s / max(v - vl, 0.01) if v > vl else 99.0
      u_b = max(min(max((self.a_out - a_c - P['u_def0']) / P['u_def1'], 0.0), 1.0), min(max((P['u_ttc0'] - ttc) / P['u_ttc1'], 0.0), 1.0))
      u_a = min(max((vl - v - P['u_lag0']) / P['u_lag1'], 0.0), 1.0)
      jc = P['j_comfort']
      j_dn = min(j_dn, jc + (j_dn - jc) * u_b) if j_dn > jc else j_dn
      j_up = min(j_up, jc + (j_up - jc) * max(u_a, u_b if self.a_out < 0.0 else 0.0)) if j_up > jc else j_up
      if P['j_up_hi'] > 0.0 and P['ff_hi_v1'] > 0.0 and self.a_out >= 0.0:
        w_hi = min(max((v - P['ff_hi_v0']) / max(P['ff_hi_v1'] - P['ff_hi_v0'], 0.1), 0.0), 1.0)
        calm_up = min(j_up, jc) + (P['j_up_hi'] - min(j_up, jc)) * w_hi
        j_up = min(j_up, calm_up + (j_up - calm_up) * u_a) if j_up > calm_up else j_up
      if P['j_rel'] > 0.0 and self.a_out < 0.0 and d['al'] > P['rel_al']:
        # a driver lets go of the brake as soon as the lead stops braking and we are no longer catching up
        u_r = min(max((vl - v + P['rel_dv0']) / P['rel_dv1'], 0.0), 1.0)
        j_up = max(j_up, jc + (P['j_rel'] - jc) * u_r)
      if P['rel_s1'] > 0.0 and self.a_out < 0.0 and a_c > self.a_out:
        u_s = min(max((a_c - self.a_out - P['rel_s0']) / P['rel_s1'], 0.0), 1.0)
        j_up = max(j_up, jc + (P['rel_sj'] - jc) * u_s)
      # the rate also grows with the difference instead of jumping at j_gate
      gap_w = min(abs(a_c - self.a_out) / max(P['j_gate'], 0.01), 1.0)
      r_dn = P['j_fine'] + (j_dn - P['j_fine']) * gap_w; r_up = P['j_fine'] + (j_up - P['j_fine']) * gap_w
      lo = self.a_out - r_dn * self.dt; hi = self.a_out + r_up * self.dt
    else:
      lo = self.a_out - (j_dn if big else P['j_fine']) * self.dt; hi = self.a_out + (j_up if big else P['j_fine']) * self.dt
    a = min(max(a_c, lo), hi)
    if P['launch_step'] and v < P['launch_v'] and not self.stopped and a_c > 0.0 and self.a_out >= -0.05:
      # moving off: the car needs about 1.2 s after a positive command before it rolls, so the launch command is
      # applied at once instead of being ramped up (the launch cap on a_c still holds)
      a = max(a, min(a_c, P['launch_a0']))
    if (P['go_kick'] > 0.0 and not self.stopped and self.go_t is not None and (t - self.go_t) < P['go_kick_t'] and v < P['launch_v']
        and vl >= P['go_vl2'] and lead[2] > 0.0 and s >= self.s_ref and self.a_out >= -0.05):
      # just released and the lead is still moving off: the gap is at most a few cm above where the car stood, which the
      # comfort law reads as "too close"; a driver starts anyway. Ends as soon as the lead slows or the car rolls.
      a = max(a, min(P['go_kick'], P['launch_a0'] if P['launch_a0'] > 0.0 else P['go_kick']))
    if a_s < a:
      # ramp of the safety bound grows smoothly with how much braking it asks for (hard ramp only for hard demands)
      w_s = min(max((-a_s - P['b_safe_on']) / max(P['b_safe_full'] - P['b_safe_on'], 0.01), 0.0), 1.0)
      a = max(a_s, self.a_out - (P['j_dn_safe_soft'] + (P['j_dn_safe'] - P['j_dn_safe_soft']) * w_s) * self.dt)
    if P['end_taper_v'] > 0.0 and v < P['end_taper_v'] and vl < 1.5:
      # coming to rest behind a slow or standing lead: braking eases off in proportion to speed, as a driver does,
      # so the car never arrives at standstill still braking hard. The safety bound overrides it.
      bound = -(P['end_a0'] + P['end_k'] * v)
      # but never so little that the car would stop closer than end_smin: brake at least what that needs
      b_min = v * v / (2.0 * max(s - P['end_smin'] - v * 0.3, 0.2))
      bound = min(bound, -P['end_gain'] * b_min)
      if a < bound and a_s >= bound:
        a = bound
    a = max(a, P['a_min'])
    self.a_out = a; self.active = True
    d.update(a_c=a_c, a_s=a_s, stopped=self.stopped, pre=pre, calm=w_calm); self.dbg = d
    return a, (self.stopped and not pre and v < P['stop_out_v']), True
