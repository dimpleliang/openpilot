"""ars510: optional early response to a far, slower lead, applied to the planner's acceleration after the stock candidates
(MPC, cruise, model) have been reduced to the lowest one. Ported from the dimpleliang/ars510-dev sunnypilot fork
(ars510_long_rules.py, rules far_early and far_vision), where the constants were tuned on recorded drives.

  far_early   cap          ease off (lift-off, light braking) as soon as a far, slower lead is seen, instead of holding
                           speed until the MPC reacts. Never asks for more than FAR_EARLY_MAX_DECEL (camera-only lead:
                           FAR_EARLY_MAX_DECEL_VISION).
  far_vision  brake floor  brake in time for a far, slow or standing lead that only the camera has, whose speed
                           estimate jumps. Never asks for more than FAR_VISION_MAX_DECEL.

Both rules only ever LOWER the acceleration: FarRules.apply() returns min(input, rules). Nothing here makes braking
lighter, and the stock plan is untouched while the switch is off.

Switch: param ArsFarLead (Developer settings), off by default, read once a second. Only with openpilot longitudinal
control, and not while the driver controls the speed.

What this does NOT do: it does not act on a radar target the camera has not confirmed. radard only publishes a lead once
the camera model reports one, so a standing vehicle far ahead at motorway speed is acted on only after the camera sees it.
"""
import numpy as np

POLL_CYCLES = 20                # planner cycles (1 s) between reads of the switch
PARAM = "ArsFarLead"

# --- shared geometry: a far lead and the comfortable gap behind it ----------------------------------------
FAR_LEAD_MARGIN = 5.            # m, added to t_follow * v_lead + stop distance
FAR_LEAD_D_BP = [50., 70.]      # m, dRel: no effect below 50 m, full effect above 70 m
FAR_LEAD_TTC_BP = [5., 7.]      # s, dRel / closing speed: no effect below 5 s, full effect above 7 s
FAR_LEAD_MIN_CLOSING = 1.0      # m/s

# --- far_early ----------------------------------------------------------------------------------------------
# While a slower lead is far, acceleration is capped at FAR_EARLY_K x the constant deceleration that removes the closing
# speed before the comfortable gap, so the car stops accelerating and starts a gentle slow-down as soon as the lead is
# seen. The cap is reached at FAR_EARLY_JERK (no step) and fades out as the lead gets close in distance or time
# (FAR_LEAD_D_BP, FAR_LEAD_TTC_BP): a close or fast-closing lead is left to the MPC.
FAR_EARLY_K = 1.0
FAR_EARLY_JERK = 0.5                 # m/s^3, how fast the cap comes down
FAR_EARLY_JERK_UP = 0.3              # m/s^3, how fast it rises again (no throttle blip on a noisy closing speed)
FAR_EARLY_MAX_DECEL = -0.8           # m/s^2, radar lead
FAR_EARLY_MAX_DECEL_VISION = -0.4    # m/s^2, camera-only lead (its closing speed is often underestimated far away)
FAR_EARLY_ALLOW_TTC_BP = [15., 40.]  # s, time to reach the lead
FAR_EARLY_ALLOW_V = [0., 0.4]        # m/s^2 of acceleration still allowed behind a barely slower, far lead
RELEASE_JERK = 1.0                   # m/s^3, the plan rises back from the last capped value at this rate

# --- far_vision ---------------------------------------------------------------------------------------------
# A standing object far ahead that only the camera has: its speed estimate jumps (recorded: 2-9 m/s for a standing
# group, true 0), so the MPC asks too little and then brakes hard at the end. The lead's speed is taken as the lowest
# of the last FAR_VISION_WIN, and once the constant deceleration that stops the comfortable gap short of it has been at
# least FAR_VISION_MIN_REQ for FAR_VISION_HOLD, the plan brakes at least FAR_VISION_K x that, never more than
# FAR_VISION_MAX_DECEL, reached at FAR_VISION_JERK. Only for a lead slower than FAR_VISION_MAX_VLEAD.
FAR_VISION_MIN_D = 30.          # m, dRel at the onset
FAR_VISION_MIN_V = 8.           # m/s, ego
FAR_VISION_MIN_PROB = 0.5       # modelProb
FAR_VISION_WIN = 1.0            # s
FAR_VISION_MAX_VLEAD = 8.       # m/s, lowest lead speed of the window
FAR_VISION_MIN_REQ = 0.8        # m/s^2
FAR_VISION_HOLD = 1.0           # s
FAR_VISION_GAP = 0.3            # s, the conditions may drop out this long (the camera lead flickers)
FAR_VISION_K = 0.9
FAR_VISION_MAX_DECEL = -2.0     # m/s^2
FAR_VISION_JERK = 1.0           # m/s^3
# Once it brakes it keeps the object: the distance is never taken as larger than the last one minus the distance closed
# since, a camera lead that drops out for up to FAR_VISION_LOST is dead-reckoned, and it goes on down to
# FAR_VISION_KEEP_D / FAR_VISION_KEEP_V.
FAR_VISION_LOST = 1.0           # s
FAR_VISION_KEEP_D = 15.         # m
FAR_VISION_KEEP_V = 3.          # m/s


def _log(msg: str):
  try:
    from openpilot.common.swaglog import cloudlog
    cloudlog.info(msg)
  except Exception:
    pass


def far_lead_accel_ceil(lead, t_follow: float, stop_distance: float):
  """Highest acceleration allowed for a far, slower lead, and how much of it applies (0..1). None when not applicable."""
  if not lead.present:
    return None
  closing = -lead.vRel
  if closing < FAR_LEAD_MIN_CLOSING:
    return None
  ttc = lead.dRel / closing
  w = float(np.interp(lead.dRel, FAR_LEAD_D_BP, [0., 1.]) * np.interp(ttc, FAR_LEAD_TTC_BP, [0., 1.]))
  if w <= 0.:
    return None
  gap = lead.dRel - (t_follow * max(lead.vLead, 0.) + stop_distance + FAR_LEAD_MARGIN)
  if gap <= 1.:
    return None
  a_req = closing ** 2 / (2. * gap)
  ceil = min(lead.aLeadK, 0.) - FAR_EARLY_K * a_req + float(np.interp(ttc, FAR_EARLY_ALLOW_TTC_BP, FAR_EARLY_ALLOW_V))
  return max(ceil, FAR_EARLY_MAX_DECEL if lead.radar else FAR_EARLY_MAX_DECEL_VISION), w


def far_vision_req(d_rel: float, v_ego: float, v_lead_low: float, t_follow: float, stop_distance: float) -> float:
  """Constant deceleration (> 0) that stops the comfortable gap short of a far camera-only lead; 0. when not applicable."""
  v_lead = max(v_lead_low, 0.)
  if v_lead >= FAR_VISION_MAX_VLEAD or v_ego - v_lead <= FAR_LEAD_MIN_CLOSING:
    return 0.
  gap = d_rel - (t_follow * v_lead + stop_distance + FAR_LEAD_MARGIN)
  if gap <= 1.:
    return 0.
  return (v_ego - v_lead) ** 2 / (2. * gap)


class Ctx:
  """Per-cycle inputs shared by the rules."""
  __slots__ = ("lead", "long", "v_ego", "reset_state", "a_prev", "t_follow", "fcw", "dt", "stop_distance")

  def __init__(self, **kw):
    for k in self.__slots__:
      setattr(self, k, kw[k])


class FarEarly:
  """Cap: ease off early for a far, slower lead; not while the driver controls the speed, not during an FCW."""
  name = "far_early"

  def __init__(self):
    self.reset()

  def reset(self):
    self.cap: float | None = None
    self.active = False
    self.rel: float | None = None   # value the plan is rising back from after the cap ended

  def apply(self, c: Ctx, a: float) -> float:
    a_in = a
    capped = False
    if c.long and not c.reset_state and not c.fcw:
      res = far_lead_accel_ceil(c.lead, c.t_follow, c.stop_distance)
      if res is not None:
        ceil, w = res
        target = a + w * (ceil - a) if a > ceil else a
        if self.cap is None:
          self.cap = max(c.a_prev, target)   # start from where the plan is: no step
        self.cap = float(np.clip(target, self.cap - FAR_EARLY_JERK * c.dt, self.cap + FAR_EARLY_JERK_UP * c.dt))
        if a > self.cap:
          a = self.cap
          capped = True
    if not capped:
      self.cap = None
    # release: when the cap ends the plan does not jump back, it rises from the last capped value at RELEASE_JERK
    if capped:
      self.rel = a
    elif self.rel is not None:
      rel = self.rel + RELEASE_JERK * c.dt
      if rel >= a or c.reset_state:
        self.rel = None
      else:
        self.rel = a = rel
    if capped != self.active:
      self.active = capped
      _log(f"ARS510 far early {'on' if capped else 'off'} d={c.lead.dRel:.1f} vRel={c.lead.vRel:.2f} radar={c.lead.radar} a={a:.2f}")
    return min(a, a_in)


class FarVision:
  """Brake floor for a far, slow / standing camera-only lead (see FAR_VISION_*)."""
  name = "far_vision"

  def __init__(self):
    self.active = False
    self.reset()

  def reset(self):
    self.v_leads: list[float] = []
    self.miss = 0
    self.held = 0
    self.low = 0
    self.floor: float | None = None
    self.d: float | None = None
    self.v_low = 0.

  def apply(self, c: Ctx, a: float) -> float:
    lead = c.lead
    gap_n = int(round(FAR_VISION_GAP / c.dt))
    on = self.floor is not None   # already braking for this object
    req = 0.                      # constant deceleration needed this cycle (0. = no claim)
    if not (c.long and not c.reset_state and c.v_ego > (FAR_VISION_KEEP_V if on else FAR_VISION_MIN_V)):
      self.reset()   # not engaged / driver controls the speed / too slow: forget everything
    elif (lead.present and not lead.radar and lead.modelProb >= FAR_VISION_MIN_PROB
          and lead.dRel >= (FAR_VISION_KEEP_D if on else FAR_VISION_MIN_D)):
      # a camera-only lead: lowest speed of the last FAR_VISION_WIN (a standing object whose speed estimate jumps)
      self.miss = 0
      self.v_leads = (self.v_leads + [float(lead.vLead)])[-int(round(FAR_VISION_WIN / c.dt)):]
      self.v_low = max(min(self.v_leads), 0.)
      d = float(lead.dRel)
      if on and self.d is not None:
        d = min(d, self.d - (c.v_ego - self.v_low) * c.dt)   # a standing object cannot stay at the same distance
      self.d = d
      req = far_vision_req(d, c.v_ego, self.v_low, c.t_follow, c.stop_distance)
    elif on and self.d is not None and self.miss * c.dt < FAR_VISION_LOST:
      # the camera lead dropped out (or the radar took it for a frame): keep the object by dead reckoning
      self.miss += 1
      self.d -= (c.v_ego - self.v_low) * c.dt
      if self.d >= FAR_VISION_KEEP_D:
        req = far_vision_req(self.d, c.v_ego, self.v_low, c.t_follow, c.stop_distance)
    else:
      self.miss += 1
      if on or self.miss > gap_n:
        self.reset()
        on = False
    # onset only after the need has lasted FAR_VISION_HOLD (dropouts up to FAR_VISION_GAP do not restart the count)
    if req >= FAR_VISION_MIN_REQ:
      self.held += 1
      self.low = 0
    else:
      self.low += 1
      if self.low > gap_n:
        self.held = 0
        self.floor = None
    active = False
    if req >= FAR_VISION_MIN_REQ and (on or self.held * c.dt >= FAR_VISION_HOLD):
      # the floor: K x the need, limited, ramped from the previous output; it only ever lowers the plan (min)
      target = max(-FAR_VISION_K * req, FAR_VISION_MAX_DECEL)
      self.floor = max(target, (c.a_prev if self.floor is None else self.floor) - FAR_VISION_JERK * c.dt)
      if a > self.floor:
        a = self.floor
        active = True
    if active != self.active:
      self.active = active
      _log(f"ARS510 far vision {'on' if active else 'off'} d={lead.dRel:.1f} vLead={lead.vLead:.1f} v={c.v_ego * 3.6:.1f} a={a:.2f}")
    return a


class FarRules:
  """The planner's entry point: reads the switch, runs the rules in order, never returns more than it was given."""

  def __init__(self, dt: float, stop_distance: float, params=None):
    self.dt = dt
    self.stop_distance = stop_distance
    self.params = params
    self.enabled = False
    self.cycle = POLL_CYCLES   # read the switch on the first cycle
    self.failed = False
    self.rules = [FarEarly(), FarVision()]
    self.decider = "none"

  def _poll(self):
    self.cycle += 1
    if self.cycle < POLL_CYCLES:
      return
    self.cycle = 0
    try:
      if self.params is None:
        from openpilot.common.params import Params
        self.params = Params()
      enabled = bool(self.params.get_bool(PARAM))
    except Exception:
      enabled = False
    if enabled != self.enabled:
      self.enabled = enabled
      for r in self.rules:
        r.reset()
      _log(f"ARS510 far rules {'on' if enabled else 'off'}")

  def apply(self, lead, long: bool, v_ego: float, reset_state: bool, a_prev: float, t_follow: float, fcw: bool, a: float) -> float:
    """a: the acceleration the stock planner chose. Returns that or less."""
    self._poll()
    self.decider = "none"
    if not self.enabled or self.failed:
      return a
    a_in = a
    try:
      c = Ctx(lead=lead, long=bool(long), v_ego=float(v_ego), reset_state=bool(reset_state), a_prev=float(a_prev),
              t_follow=float(t_follow), fcw=bool(fcw), dt=self.dt, stop_distance=self.stop_distance)
      for r in self.rules:
        a2 = min(float(r.apply(c, a)), a)   # invariant: a rule only lowers the acceleration
        if a2 != a:
          self.decider = r.name
        a = a2
    except Exception:
      # an optional rule must never take the planner down: switch the rules off until the next start, keep the stock plan
      self.failed = True
      self.decider = "none"
      try:
        from openpilot.common.swaglog import cloudlog
        cloudlog.exception("ARS510 far rules failed, disabled")
      except Exception:
        pass
      return a_in
    return min(a, a_in)
