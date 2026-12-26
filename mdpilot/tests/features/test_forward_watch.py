import math
import unittest  # noqa: TID251

from cereal import car, log, messaging
from openpilot.common.realtime import DT_MDL
from openpilot.mdpilot.features.forward_watch.watch import (
  ALERT_DELAY_ATTENTIVE_S,
  ALERT_DELAY_DISTRACTED_S,
  MONITORING_TIMEOUT_S,
  SIGNAL_DELAY_DISTRACTED_S,
  SIGNAL_DELAY_UNSURE_S,
  STANDSTILL_CONFIRM_S,
  WITHDRAW_S,
  ForwardWatch,
  _State,
  _TriggerReason,
)


class FakeParams:
  def __init__(self, enabled=True):
    self.enabled = enabled

  def get_bool(self, key):
    assert key == "ForwardWatchEnabled"
    return self.enabled


def build_sm():
  cs = messaging.new_message('carState').carState
  cs.gearShifter = car.CarState.GearShifter.drive
  cs.standstill = True

  radar = messaging.new_message('radarState').radarState

  model = messaging.new_message('modelV2').modelV2
  model.confidence = log.ModelDataV2.ConfidenceClass.green

  dm = messaging.new_message('driverMonitoringState').driverMonitoringState
  dm.visionPolicyState.faceDetected = True
  dm.visionPolicyState.isDistracted = False

  return {
    'carState': cs,
    'radarState': radar,
    'modelV2': model,
    'driverMonitoringState': dm,
  }


def advance_to_monitoring(fw, sm):
  fw.update(sm)
  for _ in range(math.ceil(STANDSTILL_CONFIRM_S / DT_MDL) + 1):
    fw.update(sm)
    if fw._state == _State.MONITORING:
      return
  raise AssertionError("forward watch did not enter monitoring")


def run(fw, sm, seconds):
  """Whether the alert was requested on each frame."""
  requested = []
  for _ in range(round(seconds / DT_MDL)):
    fw.update(sm)
    requested.append(fw._alert_requested)
  return requested


class TestSignalAlert(unittest.TestCase):
  def setUp(self):
    self.fw = ForwardWatch(FakeParams())
    self.sm = build_sm()
    self.sm['modelV2'].action.shouldStop = True
    advance_to_monitoring(self.fw, self.sm)

  def go(self, seconds):
    self.sm['modelV2'].action.shouldStop = False
    return run(self.fw, self.sm, seconds)

  def stop(self, seconds):
    self.sm['modelV2'].action.shouldStop = True
    return run(self.fw, self.sm, seconds)

  def test_alerts_once_the_model_has_wanted_to_go_for_the_delay(self):
    assert not any(self.go(ALERT_DELAY_ATTENTIVE_S - DT_MDL))
    assert self.go(5 * DT_MDL)[-1]
    assert self.fw._trigger_reason == _TriggerReason.STRAIGHT

  def test_stays_quiet_when_the_model_takes_it_back_during_the_delay(self):
    assert not any(self.go(ALERT_DELAY_ATTENTIVE_S / 2) + self.stop(2 * ALERT_DELAY_ATTENTIVE_S))
    assert self.fw._state == _State.MONITORING
    assert self.fw._trigger_reason == _TriggerReason.NONE
    assert self.go(ALERT_DELAY_ATTENTIVE_S + 2 * DT_MDL)[-1]

  def test_an_inattentive_driver_is_told_of_a_signal_that_holds(self):
    self.sm['driverMonitoringState'].visionPolicyState.isDistracted = True
    assert not any(self.go(0.4) + self.stop(1.))
    assert not any(self.go(SIGNAL_DELAY_DISTRACTED_S - DT_MDL))
    assert self.go(5 * DT_MDL)[-1]

  def test_a_car_crossing_far_ahead_does_not_hide_the_signal(self):
    self.go(DT_MDL)
    lead = self.sm['radarState'].leadOne
    lead.status, lead.dRel, lead.modelProb = True, 25., 0.55
    assert not any(self.go(0.6) + self.stop(DT_MDL))
    assert self.go(ALERT_DELAY_ATTENTIVE_S + 2 * DT_MDL)[-1]

  def test_a_signal_cleared_at_low_confidence_has_to_hold_longer(self):
    self.sm['modelV2'].confidence = log.ModelDataV2.ConfidenceClass.red
    self.sm['driverMonitoringState'].visionPolicyState.isDistracted = True
    assert not any(self.go(SIGNAL_DELAY_UNSURE_S - DT_MDL))
    assert self.go(5 * DT_MDL)[-1]

  def test_withdrawn_once_the_model_keeps_wanting_to_stop(self):
    assert self.go(ALERT_DELAY_ATTENTIVE_S + 2 * DT_MDL)[-1]
    assert all(self.stop(WITHDRAW_S / 2))
    assert all(self.go(WITHDRAW_S / 2))
    assert not self.stop(WITHDRAW_S + 2 * DT_MDL)[-1]
    assert self.fw._state == _State.MONITORING


class TestLeadAlert(unittest.TestCase):
  def setUp(self):
    self.fw = ForwardWatch(FakeParams())
    self.sm = build_sm()
    self.lead = self.sm['radarState'].leadOne
    self.lead.status = True
    self.lead.dRel = 5.
    self.lead.modelProb = 0.99
    advance_to_monitoring(self.fw, self.sm)

  def departs(self):
    self.lead.vLeadK = 1.
    assert run(self.fw, self.sm, ALERT_DELAY_ATTENTIVE_S + 2 * DT_MDL)[-1]
    assert self.fw._trigger_reason == _TriggerReason.LEAD

  def test_a_lead_standing_still_is_no_departure(self):
    assert not any(run(self.fw, self.sm, 10.))

  def test_a_departure_waits_for_neither_the_model_nor_its_confidence(self):
    self.sm['modelV2'].confidence = log.ModelDataV2.ConfidenceClass.red
    self.sm['modelV2'].action.shouldStop = True
    self.departs()

  def test_a_car_crossing_right_after_the_lead_drops_out_is_no_departure(self):
    run(self.fw, self.sm, 2.)
    self.lead.status = False
    run(self.fw, self.sm, DT_MDL)
    self.lead.status, self.lead.vLeadK = True, 3.
    for _ in range(round(2. / DT_MDL)):
      run(self.fw, self.sm, DT_MDL)
      assert self.fw._state == _State.MONITORING
      self.lead.yRel += 1.5 * DT_MDL

  def test_an_inattentive_driver_hears_of_a_departure_sooner(self):
    self.sm['driverMonitoringState'].visionPolicyState.isDistracted = True
    self.lead.vLeadK = 1.
    assert run(self.fw, self.sm, ALERT_DELAY_DISTRACTED_S + 2 * DT_MDL)[-1]

  def test_a_lead_right_at_the_bumper_counts(self):
    self.lead.dRel = 1.5
    run(self.fw, self.sm, 2.)
    self.departs()

  def test_withdrawn_once_the_lead_stands_still_again(self):
    self.departs()
    self.lead.vLeadK = 0.
    assert all(run(self.fw, self.sm, WITHDRAW_S / 2))
    assert not run(self.fw, self.sm, WITHDRAW_S / 2 + 2 * DT_MDL)[-1]
    self.departs()

  def test_a_lead_lost_while_a_signal_is_weighed_is_forgotten(self):
    self.lead.status = False
    self.sm['modelV2'].confidence = log.ModelDataV2.ConfidenceClass.red
    self.sm['modelV2'].action.shouldStop = True
    run(self.fw, self.sm, DT_MDL)
    self.sm['modelV2'].action.shouldStop = False
    run(self.fw, self.sm, SIGNAL_DELAY_UNSURE_S - 5 * DT_MDL)
    assert self.fw._state == _State.TRIGGERED
    assert not self.fw._lead_armed

  def test_kept_while_the_lead_moves_or_stands_far_ahead_or_is_gone(self):
    self.departs()
    assert all(run(self.fw, self.sm, 2 * WITHDRAW_S))
    self.lead.vLeadK, self.lead.dRel = 0., 40.
    assert all(run(self.fw, self.sm, 2 * WITHDRAW_S))
    self.sm['radarState'].leadOne = log.RadarState.LeadData.new_message()
    assert all(run(self.fw, self.sm, 2 * WITHDRAW_S))


class TestForwardWatch(unittest.TestCase):
  def test_a_stop_the_model_never_asked_for_stays_quiet(self):
    fw = ForwardWatch(FakeParams())
    sm = build_sm()
    advance_to_monitoring(fw, sm)
    assert not any(run(fw, sm, 5.))

  def test_toggle_is_the_enable_gate(self):
    params = FakeParams(enabled=False)
    fw = ForwardWatch(params)
    sm = build_sm()

    for _ in range(math.ceil(STANDSTILL_CONFIRM_S / DT_MDL) + 2):
      fw.update(sm)
    assert fw._state == _State.IDLE

    params.enabled = True
    advance_to_monitoring(fw, sm)
    assert fw._state == _State.MONITORING

    params.enabled = False
    fw.update(sm)
    assert fw._state == _State.IDLE
    assert not fw._alert_requested

  def test_park_and_reverse_cancel_and_drive_rearms(self):
    for gear in (car.CarState.GearShifter.park, car.CarState.GearShifter.reverse):
      with self.subTest(gear=gear):
        fw = ForwardWatch(FakeParams())
        sm = build_sm()
        advance_to_monitoring(fw, sm)

        sm['carState'].gearShifter = gear
        fw.update(sm)
        assert fw._state == _State.IDLE

        sm['carState'].gearShifter = car.CarState.GearShifter.drive
        fw.update(sm)
        assert fw._state == _State.STOPPED_COUNTING

  def test_timeout_wins_over_departure_trigger(self):
    for timer, state in ((0., _State.TRIGGERED), (MONITORING_TIMEOUT_S - DT_MDL, _State.TIMED_OUT)):
      with self.subTest(state=state.name):
        fw = ForwardWatch(FakeParams())
        sm = build_sm()
        lead = sm['radarState'].leadOne
        lead.status, lead.dRel, lead.modelProb = True, 5., 0.99
        advance_to_monitoring(fw, sm)

        fw._session_timer = timer
        lead.vLeadK = 1.0
        fw.update(sm)

        assert fw._state == state
        assert not fw._alert_requested

  def test_timeout_wins_over_signal_change(self):
    fw = ForwardWatch(FakeParams())
    sm = build_sm()
    advance_to_monitoring(fw, sm)

    fw._should_stop_prev = True
    fw._session_timer = MONITORING_TIMEOUT_S - DT_MDL
    sm['modelV2'].action.shouldStop = False
    fw.update(sm)

    assert fw._state == _State.TIMED_OUT
    assert fw._trigger_reason == _TriggerReason.NONE
    assert not fw._alert_requested

  def test_timeout_cancels_active_alert(self):
    fw = ForwardWatch(FakeParams())
    sm = build_sm()
    fw._state = _State.ALERTING
    fw._session_timer = MONITORING_TIMEOUT_S - DT_MDL

    fw.update(sm)

    assert fw._state == _State.TIMED_OUT
    assert not fw._alert_requested

  def test_timeout_does_not_rearm_until_stopped_session_ends(self):
    fw = ForwardWatch(FakeParams())
    sm = build_sm()
    advance_to_monitoring(fw, sm)

    fw._session_timer = MONITORING_TIMEOUT_S - DT_MDL
    fw.update(sm)
    assert fw._state == _State.TIMED_OUT

    for _ in range(math.ceil(STANDSTILL_CONFIRM_S / DT_MDL) + 2):
      fw.update(sm)
    assert fw._state == _State.TIMED_OUT

    sm['carState'].standstill = False
    fw.update(sm)
    assert fw._state == _State.IDLE

    sm['carState'].standstill = True
    fw.update(sm)
    assert fw._state == _State.STOPPED_COUNTING
