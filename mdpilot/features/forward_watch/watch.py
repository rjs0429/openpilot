"""Watches for the road ahead clearing while the car waits at a standstill and requests a "Ready to Go" prompt."""
from collections import deque
from enum import IntEnum

from openpilot.mdpilot.upstream import DT_MDL, Params, car, cloudlog, lead_present, log, messaging


# ── Thresholds ────────────────────────────────────────────────────────────────

STANDSTILL_CONFIRM_S       = 3.0   # seconds of continuous standstill before monitoring
LEAD_DEPART_SPEED_MS       = 0.5   # m/s — vLeadK above which lead is considered departing
ALERT_DELAY_ATTENTIVE_S    = 1.0   # seconds to wait before alerting an attentive driver
ALERT_DELAY_DISTRACTED_S   = 0.2   # seconds to wait before alerting an inattentive driver
SIGNAL_DELAY_DISTRACTED_S  = 0.5   # same for a signal: at a red light the model can drop shouldStop for a few frames
SIGNAL_DELAY_UNSURE_S      = 2.0   # same for a signal, and any driver, while the model's confidence is low
WITHDRAW_S                 = 2.0   # seconds the road has to be blocked again before the alert is taken back
COOLDOWN_S                 = 1.0   # seconds to suppress re-trigger after an alert
MONITORING_TIMEOUT_S       = 5 * 60  # maximum duration of one stopped monitoring session

# modelV2.confidence below which a cleared signal has to hold for SIGNAL_DELAY_UNSURE_S
SIGNAL_SURE_CONFIDENCE = log.ModelDataV2.ConfidenceClass.yellow

# ── Lead-departure discrimination ──────────────────────────────────────────────
# leadOne is vision-only here, so vLeadK is an unsigned speed magnitude and a car
# crossing laterally also reads high. A departure is confirmed in two stages
# (see _update_lead): ARM, then FIRE.
LEAD_ARM_S           = 1.0    # s a lead must sit stopped in-path before it can arm
LEAD_ZONE_M          = 1.5    # m — |yRel| forward-zone half-width (arm and fire)
LEAD_LAT_MAX_MS      = 0.7    # m/s — max windowed lateral speed for a forward departure
LEAD_LAT_WINDOW_N    = 6      # frames (~0.3 s) over which the lateral-speed max is taken
LEAD_ARM_PROB_MIN    = 0.90   # leadOne.modelProb floor to trust a lead
LEAD_ARM_DREL_MIN_M  = 1.0    # m — reject vision artifacts at the bumper
LEAD_ARM_DREL_MAX_M  = 30.0   # m — reject distant, noisy-range leads


# ── Internal state enum (matches custom.capnp ForwardWatchState.WatchState) ──

class _State(IntEnum):
  IDLE             = 0
  STOPPED_COUNTING = 1
  MONITORING       = 2
  TRIGGERED        = 3
  ALERTING         = 4
  COOLDOWN         = 5
  TIMED_OUT        = 6


# ── Trigger reason enum (matches custom.capnp ForwardWatchState.TriggerReason) ─

class _TriggerReason(IntEnum):
  NONE     = 0   # none
  LEAD     = 1   # leadDeparted
  STRAIGHT = 2   # signalStraight
  LEFT     = 3   # signalLeft


# ── Core logic ────────────────────────────────────────────────────────────────

class ForwardWatch:
  def __init__(self, params=None) -> None:
    self.params = params if params is not None else Params()

    self._state          = _State.IDLE
    self._stop_timer     = 0.0
    self._session_timer  = 0.0
    self._trigger_timer  = 0.0
    self._blocked_timer  = 0.0
    self._cooldown_timer = 0.0

    self._should_stop_prev  = False
    self._trigger_reason    = _TriggerReason.NONE
    self._alert_requested   = False
    self._driver_attentive  = True

    # Lead ARM/FIRE state (see _update_lead); _lead_arm is a leaky latch reservoir.
    self._lead_armed        = False
    self._lead_arm          = 0.0
    self._lead_yrel         = deque(maxlen=LEAD_LAT_WINDOW_N + 1)

  # ── Private helpers ────────────────────────────────────────────────────────

  @staticmethod
  def _is_attentive(dm) -> bool:
    vps = dm.visionPolicyState
    return vps.faceDetected and not vps.isDistracted

  def _check_signal_cleared(self, model) -> bool:
    """Detects shouldStop True→False transition."""
    cleared = self._should_stop_prev and not model.action.shouldStop
    self._should_stop_prev = model.action.shouldStop
    return cleared

  def _alert_delay(self, model) -> float:
    signal = self._trigger_reason != _TriggerReason.LEAD
    if signal and model.confidence < SIGNAL_SURE_CONFIDENCE:
      return SIGNAL_DELAY_UNSURE_S
    if self._driver_attentive:
      return ALERT_DELAY_ATTENTIVE_S
    return SIGNAL_DELAY_DISTRACTED_S if signal else ALERT_DELAY_DISTRACTED_S

  def _reset(self) -> None:
    self._state          = _State.IDLE
    self._stop_timer     = 0.0
    self._session_timer  = 0.0
    self._trigger_timer  = 0.0
    self._cooldown_timer = 0.0
    self._trigger_reason  = _TriggerReason.NONE
    self._alert_requested = False

    self._lead_armed = False
    self._lead_arm   = 0.0
    self._lead_yrel.clear()

  def _resume_monitoring(self) -> None:
    self._state          = _State.MONITORING
    self._trigger_reason = _TriggerReason.NONE

  def _blocked_again(self, radar, model, has_lead) -> bool:
    """Whether what triggered the alert no longer holds."""
    if self._trigger_reason != _TriggerReason.LEAD:
      return model.action.shouldStop
    lead = radar.leadOne
    return has_lead and lead.vLeadK < LEAD_DEPART_SPEED_MS and lead.dRel < LEAD_ARM_DREL_MAX_M

  def _update_lead(self, radar, has_lead) -> bool:
    """Two-stage lead departure test.

    ARM:  latch once a lead has sat stopped, in-path and high-confidence for
          LEAD_ARM_S (latch freezes through the departure, tolerates brief dropout).
    FIRE: while armed, require the lead to move off *forward* — in-path with low
          windowed lateral velocity. Returns the MONITORING branch's lead_departed.
    """
    if not has_lead:
      self._lead_yrel.clear()
      if self._lead_armed:                 # brief dropout: decay, keep latch ~LEAD_ARM_S
        self._lead_arm -= DT_MDL
        if self._lead_arm <= 0.0:
          self._lead_arm   = 0.0
          self._lead_armed = False
      else:
        self._lead_arm = 0.0               # continuity broken before latching
      return False

    lead = radar.leadOne
    self._lead_yrel.append(lead.yRel)

    est = (lead.vLeadK < LEAD_DEPART_SPEED_MS
           and abs(lead.yRel) < LEAD_ZONE_M
           and lead.modelProb >= LEAD_ARM_PROB_MIN
           and LEAD_ARM_DREL_MIN_M < lead.dRel < LEAD_ARM_DREL_MAX_M)
    departing = lead.vLeadK > LEAD_DEPART_SPEED_MS

    if not self._lead_armed:               # ARM: accrue continuous stopped-in-path time
      if est:
        self._lead_arm += DT_MDL
        if self._lead_arm >= LEAD_ARM_S:
          self._lead_armed = True
          self._lead_arm   = LEAD_ARM_S
      else:
        self._lead_arm = 0.0
    else:
      if departing:
        pass                               # freeze the latch through the departure
      elif est:
        self._lead_arm = LEAD_ARM_S
      else:
        self._lead_arm -= DT_MDL           # lead gone / drifted off while slow
        if self._lead_arm <= 0.0:
          self._lead_arm   = 0.0
          self._lead_armed = False

    if not self._lead_armed:               # FIRE: forward departure only
      return False

    ys = self._lead_yrel
    if len(ys) < 2:                        # no lateral speed yet
      return False
    lat_max = max(abs(ys[i] - ys[i - 1]) for i in range(1, len(ys))) / DT_MDL

    return (departing
            and abs(lead.yRel) < LEAD_ZONE_M
            and lat_max < LEAD_LAT_MAX_MS)

  # ── Public API ─────────────────────────────────────────────────────────────

  def update(self, sm) -> None:
    cs    = sm['carState']
    radar = sm['radarState']
    model = sm['modelV2']
    dm    = sm['driverMonitoringState']

    stopped       = cs.standstill
    parking       = cs.gearShifter in (car.CarState.GearShifter.park, car.CarState.GearShifter.reverse)
    has_lead      = lead_present(radar.leadOne)
    left_blinker  = cs.leftBlinker
    right_blinker = cs.rightBlinker

    signal_cleared = self._check_signal_cleared(model)

    self._driver_attentive = self._is_attentive(dm)
    self._alert_requested  = False

    # The settings toggle is the feature's only enable gate. Park and reverse
    # always cancel the current session, regardless of the state it was in.
    if not self.params.get_bool("ForwardWatchEnabled") or parking:
      self._reset()
      return

    # The five-minute limit applies to the whole monitoring session, including
    # trigger delay and active alerting. Timeout wins over a trigger occurring
    # on the same model frame.
    if self._state in (_State.MONITORING, _State.TRIGGERED, _State.ALERTING):
      self._session_timer += DT_MDL
      if self._session_timer >= MONITORING_TIMEOUT_S:
        self._state = _State.TIMED_OUT
        self._trigger_reason = _TriggerReason.NONE
        cloudlog.info("forwardwatchd: monitoring timed out")
        return

    # The lead's ARM latch follows the whole stop, whatever the state.
    lead_departed = stopped and self._update_lead(radar, has_lead)

    if self._state == _State.IDLE:
      if stopped:
        self._state      = _State.STOPPED_COUNTING
        self._stop_timer = 0.0

    elif self._state == _State.STOPPED_COUNTING:
      if not stopped:
        self._reset()
      else:
        self._stop_timer += DT_MDL
        if self._stop_timer >= STANDSTILL_CONFIRM_S:
          self._state         = _State.MONITORING
          self._session_timer = 0.0
          cloudlog.info("forwardwatchd: monitoring activated")

    elif self._state == _State.MONITORING:
      if not stopped:
        self._reset()
      else:
        triggered = False

        if has_lead and self._lead_armed:
          # Waiting behind a confirmed lead: signal state is ignored; react to its departure only
          if lead_departed:
            triggered = True
            self._trigger_reason = _TriggerReason.LEAD
        else:
          # Signal mode: right blinker → no alert (turn is signal-independent)
          #              left blinker  → watch left-turn signal
          #              no blinker    → watch straight-ahead signal
          if not right_blinker and signal_cleared:
            triggered = True
            self._trigger_reason = _TriggerReason.LEFT if left_blinker else _TriggerReason.STRAIGHT

        if triggered:
          self._state         = _State.TRIGGERED
          self._trigger_timer = 0.0
          cloudlog.info(f"forwardwatchd: triggered — {self._trigger_reason.name}")

    elif self._state == _State.TRIGGERED:
      if not stopped:
        self._reset()
      elif self._trigger_reason != _TriggerReason.LEAD and model.action.shouldStop:
        self._resume_monitoring()
      else:
        self._trigger_timer += DT_MDL
        if self._trigger_timer >= self._alert_delay(model):
          self._state         = _State.ALERTING
          self._blocked_timer = 0.0
          cloudlog.info("forwardwatchd: alert threshold reached")

    elif self._state == _State.ALERTING:
      if not stopped:
        # Driver responded — enter cooldown to suppress immediate re-trigger
        self._state          = _State.COOLDOWN
        self._cooldown_timer = 0.0
        cloudlog.info("forwardwatchd: driver responded, entering cooldown")
      else:
        self._blocked_timer = self._blocked_timer + DT_MDL if self._blocked_again(radar, model, has_lead) else 0.0
        if self._blocked_timer >= WITHDRAW_S:
          self._resume_monitoring()
          cloudlog.info("forwardwatchd: road blocked again, alert withdrawn")
        else:
          self._alert_requested = True

    elif self._state == _State.COOLDOWN:
      self._cooldown_timer += DT_MDL
      if self._cooldown_timer >= COOLDOWN_S:
        self._reset()

    elif self._state == _State.TIMED_OUT:
      # Do not re-arm while the same stopped session continues. Moving, Park, reverse
      # or toggling the feature off resets the state and permits a new session.
      if not stopped:
        self._reset()

  def publish(self, pm) -> None:
    msg = messaging.new_message('forwardWatchState')
    msg.valid = True
    fw = msg.forwardWatchState

    fw.alertRequested  = self._alert_requested
    # pycapnp rejects IntEnum instances for enum fields; plain int is required
    fw.watchState      = int(self._state)
    fw.triggerReason   = int(self._trigger_reason)
    fw.stopDuration    = self._stop_timer
    fw.driverAttentive = self._driver_attentive

    pm.send('forwardWatchState', msg)
