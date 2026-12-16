"""Controller-side companion of the own lead-following law (selfdrive/controls/lib/follow_law.py).

Off unless /data/follow_law_on exists. While it is on and a lead is present, the Sienna output policy does not
low-pass or cap a positive target (the law already limits how fast its output rises), and an optional light standstill
hold (/data/follow_law_hold, e.g. -0.8) replaces the full stop command so the car can move off sooner.
"""
import os
import time

FLAG = "/data/follow_law_on"
HOLD = "/data/follow_law_hold"


class FollowLawOutput:
  def __init__(self):
    self.force = None          # tests / replay: True or False overrides the flag file
    self.hold = None           # tests / replay: overrides the hold file
    self._on = False
    self._hold_file = None
    self._check_t = -1e9
    self._stand_frames = 0
    self._rolled = False
    self._stop_t = 0.0

  def _refresh(self, now):
    if now - self._check_t > 1.0:
      self._check_t = now
      self._on = os.path.exists(FLAG)
      try:
        with open(HOLD) as f:
          self._hold_file = min(max(float(f.read().strip()), -2.0), -0.4)
      except Exception:
        self._hold_file = None

  def on(self, leads, now=None) -> bool:
    """True while the law is switched on and a lead is present."""
    if self.force is None:
      self._refresh(time.monotonic() if now is None else now)
      on = self._on
    else:
      on = bool(self.force)
    return bool(on and any(bool(getattr(lead, "present", False)) for lead in (leads or ())))

  def light_hold(self, output_accel, should_stop, v_ego, stop_accel, leads, now=None):
    """Standing still behind a lead: hold with a light brake command. If the car rolls although it should stand, the full
    hold is applied at once and kept until the next release. Returns None when it does not apply."""
    now = time.monotonic() if now is None else now
    if now - self._stop_t > 0.2:          # a new stop (this is only called while stopping)
      self._stand_frames = 0
      self._rolled = False
    self._stop_t = now
    on = self.on(leads, now)
    hold = self.hold if self.hold is not None else self._hold_file
    if not on or hold is None or not should_stop or self._rolled:
      return None
    if v_ego < 0.05:
      self._stand_frames = min(self._stand_frames + 1, 1000)
      return max(float(output_accel), float(hold))
    if self._stand_frames >= 30 and v_ego > 0.15:
      self._rolled = True
      return float(stop_accel)
    return None
