import math
import unittest  # noqa: TID251

import cereal.messaging as messaging
from cereal import car, log
from openpilot.common.realtime import DT_MDL
from openpilot.mdpilot.features.follow_cruise.coast import coast_decel
from openpilot.mdpilot.features.follow_cruise.planner import (ACCEL_REQUEST_TIME, COAST_MIN_DWELL, LEAD_ENTER_TIME, LEAD_EXIT_TIME,
                                                              MIN_GAP_M, MIN_GAP_T, REACTION_T, TARGET_RISE_TAU, TREND_FAST_THW,
                                                              TREND_THW, FollowPlanner, GapTrend, LeadFilter, envelope_speed,
                                                              needed_decel, required_decel)
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner

SERVICES = ['carState', 'carControl', 'controlsState', 'selfdriveState', 'liveParameters', 'radarState', 'modelV2']


def make_cp():
  CP = car.CarParams.new_message()
  CP.brand = 'avante_md'
  CP.steerRatio = 14.65
  CP.wheelbase = 2.7
  return CP.as_reader()


class Scene:
  def __init__(self, v_ego=22., v_cruise=25., pitch=0.):
    self.msgs = {s: messaging.new_message(s) for s in SERVICES}
    self.cs.vEgo = v_ego
    self.cs.vCruise = v_cruise * 3.6
    self.cs.cruiseState.speed = v_cruise
    self.msgs['carControl'].carControl.orientationNED = [0., pitch, 0.]
    self.msgs['selfdriveState'].selfdriveState.personality = log.LongitudinalPersonality.standard
    self.set_lead(None)

  @property
  def cs(self):
    return self.msgs['carState'].carState

  def set_lead(self, d_rel, v_lead=0., prob=0.95):
    lead = self.msgs['radarState'].radarState.leadOne
    lead.status = d_rel is not None
    lead.dRel = d_rel if d_rel is not None else 0.
    lead.vLead = v_lead
    lead.modelProb = prob if d_rel is not None else 0.

  def view(self):
    return {s: getattr(m.as_reader(), s) for s, m in self.msgs.items()}


class Follower:
  """plannerd and its follow extension, as they run together on the car."""

  def __init__(self):
    CP = make_cp()
    self.planner = LongitudinalPlanner(CP)
    self.follow = FollowPlanner(CP)

  def update(self, view):
    self.planner.update(view)
    return self.follow.update(view, self.planner)


def run(follower, scene, seconds):
  out = None
  for _ in range(round(seconds / DT_MDL)):
    out = follower.update(scene.view())
  return out


class TestCoast(unittest.TestCase):
  def test_grade_changes_coasting(self):
    flat = coast_decel(25., 0.)
    assert coast_decel(25., 2.) > flat > coast_decel(25., -2.)

  def test_steep_downhill_leaves_a_floor(self):
    assert coast_decel(25., -8.) > 0.

  def test_faster_coasts_harder(self):
    assert coast_decel(30., 0.) > coast_decel(12., 0.)


class TestRequiredDecel(unittest.TestCase):
  def test_not_closing_needs_nothing(self):
    assert required_decel(20., 30., 20.) == 0.
    assert required_decel(20., 30., 25.) == 0.

  def test_inside_the_minimum_gap_is_infinite(self):
    assert math.isinf(required_decel(25., 10., 20.))

  def test_matches_kinematics(self):
    # 5 m/s closing, 20 m of room after the minimum gap and the reaction time
    d_rel = 20. + (MIN_GAP_M + MIN_GAP_T * 15.) + 5. * REACTION_T
    assert abs(required_decel(20., d_rel, 15.) - 25. / 40.) < 1e-6


class TestEnvelope(unittest.TestCase):
  def test_no_room_leaves_the_lead_speed(self):
    self.assertAlmostEqual(20., envelope_speed(20., 0., 0.3))

  def test_more_room_allows_a_faster_approach(self):
    assert envelope_speed(20., 40., 0.3) > envelope_speed(20., 10., 0.3) > 20.

  def test_inside_the_gap_falls_below_the_lead(self):
    assert envelope_speed(20., -10., 0.3) < 20.

  def test_the_envelope_needs_exactly_its_deceleration(self):
    v = envelope_speed(20., 30., 0.25)
    self.assertAlmostEqual(0.25, needed_decel(v, 20., 30.))


class TestLeadFilter(unittest.TestCase):
  def _lead(self, status, d_rel=30., v_lead=20., prob=0.95):
    msg = messaging.new_message('radarState').radarState.leadOne
    msg.status = status
    msg.dRel = d_rel
    msg.vLead = v_lead
    msg.modelProb = prob
    return msg.as_reader()

  def test_needs_a_steady_detection(self):
    f = LeadFilter()
    f.update(self._lead(True), 20., DT_MDL)
    assert not f.present
    for _ in range(5):
      f.update(self._lead(True), 20., DT_MDL)
    assert f.present

  def test_far_lead_needs_more_confidence(self):
    f = LeadFilter()
    for _ in range(40):
      f.update(self._lead(True, d_rel=80., prob=0.55), 20., DT_MDL)
    assert not f.present
    for _ in range(round(LEAD_ENTER_TIME[1] / DT_MDL) - 1):
      f.update(self._lead(True, d_rel=80., prob=0.7), 20., DT_MDL)
    assert not f.present
    f.update(self._lead(True, d_rel=80., prob=0.7), 20., DT_MDL)
    assert f.present

  def test_brief_dropout_is_bridged(self):
    f = LeadFilter()
    for _ in range(10):
      f.update(self._lead(True), 20., DT_MDL)
    for _ in range(round(LEAD_EXIT_TIME[0] / DT_MDL) - 2):
      f.update(self._lead(False), 20., DT_MDL)
    assert f.present
    for _ in range(3):
      f.update(self._lead(False), 20., DT_MDL)
    assert not f.present


class TestFollowPlanner(unittest.TestCase):
  @staticmethod
  def _lead_msg(status, d_rel=0., v_lead=0.):
    msg = messaging.new_message('radarState').radarState.leadOne
    msg.status = status
    msg.dRel = d_rel
    msg.vLead = v_lead
    msg.modelProb = 0.95 if status else 0.
    return msg.as_reader()

  def test_inactive_without_a_set_speed(self):
    scene = Scene(v_cruise=0.)
    out = run(Follower(), scene, 1.)
    assert not out.active
    assert not out.coast_request

  def test_free_road_follows_the_set_speed(self):
    scene = Scene(v_ego=25., v_cruise=25.)
    out = run(Follower(), scene, 2.)
    assert out.active
    assert abs(out.v_target - 25.) < 0.5
    assert not out.coast_request
    assert out.alert_level == 0

  def test_target_never_exceeds_the_set_speed(self):
    scene = Scene(v_ego=20., v_cruise=25.)
    out = run(Follower(), scene, 2.)
    assert out.v_target <= 25.

  def test_target_drops_at_once_and_rises_slowly(self):
    follower, scene = Follower(), Scene(v_ego=22., v_cruise=20.)
    self.assertAlmostEqual(20., run(follower, scene, DT_MDL).v_target)
    scene.cs.cruiseState.speed = 25.
    self.assertAlmostEqual(20. + 5. * DT_MDL / TARGET_RISE_TAU, run(follower, scene, DT_MDL).v_target, places=4)
    scene.cs.cruiseState.speed = 19.
    self.assertAlmostEqual(19., run(follower, scene, DT_MDL).v_target)

  def test_a_new_session_knows_nothing_of_the_last(self):
    follower, scene = Follower(), Scene(v_ego=25., v_cruise=25.)
    scene.set_lead(40., 18.)
    out = run(follower, scene, 2.)
    assert out.coast_request and out.alert_level and out.lead_valid
    scene.cs.cruiseState.speed = 0.
    out = run(follower, scene, DT_MDL)
    assert not (out.active or out.coast_request or out.alert_level or out.lead_valid)
    scene.cs.cruiseState.speed = 25.
    out = run(follower, scene, DT_MDL)
    assert out.active
    assert not (out.coast_request or out.alert_level or out.lead_valid or out.lead_limited)

  def test_slower_lead_requests_a_coast(self):
    scene = Scene(v_ego=25., v_cruise=25.)
    scene.set_lead(70., 20.)
    out = run(Follower(), scene, 1.5)
    assert out.lead_limited
    assert out.coast_request
    assert out.v_target < 25.

  def test_matched_lead_at_distance_holds_speed(self):
    scene = Scene(v_ego=22., v_cruise=25.)
    scene.set_lead(45., 22.)
    out = run(Follower(), scene, 2.)
    assert not out.coast_request
    assert out.alert_level == 0

  def test_fast_approach_alerts(self):
    scene = Scene(v_ego=25., v_cruise=25.)
    scene.set_lead(40., 18.)
    out = run(Follower(), scene, 1.)
    assert out.alert_level >= 1
    assert out.coast_request

  def test_bridged_dropout_keeps_closing_in(self):
    f = LeadFilter()
    for _ in range(10):
      f.update(self._lead_msg(True, 30., 15.), 20., DT_MDL)
    for _ in range(10):
      f.update(self._lead_msg(False), 20., DT_MDL)
    assert f.present
    assert abs(f.d_rel - (30. - 5. * 10 * DT_MDL)) < 0.5

  def test_imminent_collision_is_level_two(self):
    scene = Scene(v_ego=25., v_cruise=25.)
    scene.set_lead(20., 12.)
    out = run(Follower(), scene, 0.5)
    assert out.alert_level == 2

  def test_collision_needs_a_lead_seen_for_sure(self):
    scene = Scene(v_ego=25., v_cruise=25.)
    scene.set_lead(20., 12., prob=0.8)
    assert run(Follower(), scene, 1.).alert_level == 1

  def test_coast_released_once_the_lead_pulls_away(self):
    follower = Follower()
    scene = Scene(v_ego=25., v_cruise=25.)
    scene.set_lead(70., 20.)
    assert run(follower, scene, 1.5).coast_request
    scene.cs.vEgo = 20.
    scene.set_lead(90., 26.)
    out = run(follower, scene, COAST_MIN_DWELL + 1.5)
    assert not out.coast_request

  def test_coast_released_once_the_car_is_down_to_the_lead(self):
    follower = Follower()
    scene = Scene(v_ego=25., v_cruise=25.)
    scene.set_lead(70., 20.)
    assert run(follower, scene, 1.5).coast_request
    scene.cs.vEgo = 20.
    out = run(follower, scene, COAST_MIN_DWELL + 0.5)
    assert not out.coast_request

  def test_lead_barely_slower_is_trimmed_not_coasted(self):
    scene = Scene(v_ego=23., v_cruise=25.)
    scene.set_lead(55., 22.)
    out = run(Follower(), scene, 4.)
    assert not out.coast_request
    assert out.v_target < 25.

  def test_lost_lead_holds_the_target_until_it_is_gone(self):
    follower = Follower()
    scene = Scene(v_ego=20., v_cruise=25.)
    scene.set_lead(35., 20.)
    held = run(follower, scene, 2.).v_target
    scene.set_lead(None)
    out = run(follower, scene, 0.5)
    assert out.lead_valid
    assert out.v_target <= held + 1e-3
    out = run(follower, scene, LEAD_EXIT_TIME[0] + 1.)
    assert not out.lead_valid
    assert out.v_target > held

  def test_close_but_steady_following_is_not_a_collision(self):
    scene = Scene(v_ego=25., v_cruise=25.)
    scene.set_lead(28., 24.)
    out = run(Follower(), scene, 2.)
    assert out.alert_level < 2

  def test_collision_alert_does_not_flicker(self):
    follower = Follower()
    scene = Scene(v_ego=25., v_cruise=25.)
    scene.set_lead(20., 12.)
    assert run(follower, scene, 0.5).alert_level == 2
    scene.set_lead(60., 25.)
    assert run(follower, scene, 0.5).alert_level == 2
    assert run(follower, scene, 1.0).alert_level < 2

  def test_slow_closing_on_a_steep_downhill_does_not_prompt(self):
    scene = Scene(v_ego=25., v_cruise=25., pitch=-0.05)
    scene.set_lead(75., 24.3)
    out = run(Follower(), scene, 3.)
    assert out.alert_level == 0

  def test_downhill_lowers_coasting(self):
    flat = run(Follower(), Scene(v_ego=25.), 1.).a_coast_limit
    downhill = run(Follower(), Scene(v_ego=25., pitch=-0.04), 3.).a_coast_limit
    assert downhill < flat


  def test_slower_lead_far_ahead_is_trimmed_before_it_is_coasted(self):
    scene = Scene(v_ego=27.8, v_cruise=27.8)
    scene.set_lead(65., 25.)
    out = run(Follower(), scene, 3.)
    assert out.lead_limited
    assert not out.coast_request
    assert out.v_target < 27.8

  def test_coast_once_the_lead_needs_most_of_the_coasting(self):
    scene = Scene(v_ego=27.8, v_cruise=27.8)
    scene.set_lead(53., 25.)
    out = run(Follower(), scene, 2.)
    assert out.coast_request
    assert out.alert_level == 0

  def test_relaxed_personality_coasts_earlier(self):
    for personality, coasts in ((log.LongitudinalPersonality.standard, False), (log.LongitudinalPersonality.relaxed, True)):
      with self.subTest(personality=personality):
        scene = Scene(v_ego=27.8, v_cruise=27.8)
        scene.msgs['selfdriveState'].selfdriveState.personality = personality
        scene.set_lead(65., 25.)
        assert run(Follower(), scene, 2.).coast_request == coasts

  def test_slow_closing_inside_the_gap_is_trimmed_not_coasted(self):
    scene = Scene(v_ego=23., v_cruise=25.)
    scene.set_lead(25., 22.)
    out = run(Follower(), scene, 3.)
    assert not out.coast_request
    assert out.v_target < 22.

  def test_coast_released_once_trimming_can_take_over(self):
    follower = Follower()
    scene = Scene(v_ego=27.8, v_cruise=27.8)
    scene.set_lead(53., 25.)
    assert run(follower, scene, 2.).coast_request
    scene.set_lead(110., 25.)
    out = run(follower, scene, COAST_MIN_DWELL + 0.5)
    assert not out.coast_request

  def test_steady_at_the_following_gap_holds_the_lead_speed(self):
    scene = Scene(v_ego=22., v_cruise=25.)
    scene.set_lead(6. + 1.45 * 22., 22.)
    out = run(Follower(), scene, 3.)
    assert not out.coast_request
    self.assertAlmostEqual(22., out.v_target, delta=0.1)


class TestWithPortCarParams(unittest.TestCase):
  """Runs the planner on the car port's own CarParams rather than a hand-filled one."""

  def test_free_road_follows_the_set_speed(self):
    from opendbc.car.avante_md.interface import CarInterface
    CP = CarInterface.get_non_essential_params("AVANTE_MD_2012").as_reader()
    follower = Follower()
    follower.planner = LongitudinalPlanner(CP)
    follower.follow = FollowPlanner(CP)
    out = run(follower, Scene(v_ego=25., v_cruise=25.), 2.)
    self.assertTrue(out.active)
    self.assertAlmostEqual(25., out.v_target, delta=0.5)


def run_gap(follower, scene, d_rel, closing, seconds, v_lead):
  """The gap shrinks at `closing` m/s while vision reports the lead at `v_lead`."""
  out = None
  for _ in range(round(seconds / DT_MDL)):
    scene.set_lead(d_rel, v_lead)
    out = follower.update(scene.view())
    d_rel -= closing * DT_MDL
  return out, d_rel


class TestGapTrend(unittest.TestCase):
  def test_learns_the_closing_speed_from_the_gap(self):
    trend = GapTrend()
    d = 60.
    for _ in range(round(4. / DT_MDL)):
      trend.update(d, 0., 0., DT_MDL)
      d -= 3. * DT_MDL
    assert 1.5 < trend.closing_bound < 3.

  def test_a_jump_in_the_gap_is_another_car(self):
    trend = GapTrend()
    for _ in range(40):
      trend.update(60., 0., 0., DT_MDL)
    trend.update(30., -2., 0., DT_MDL)
    self.assertEqual(-2., trend.rate)
    self.assertEqual(30., trend.gap)

  def test_no_bound_before_a_track(self):
    self.assertIsNone(GapTrend().closing_bound)

  def test_the_cars_own_braking_shows_at_once(self):
    trend = GapTrend()
    d = 50.
    for _ in range(round(5. / DT_MDL)):
      trend.update(d, 0., 0., DT_MDL)
      d -= 2. * DT_MDL
    closing, rate = 2., -2.
    for _ in range(round(1. / DT_MDL)):
      trend.update(d, 0., -0.5, DT_MDL)
      rate += 0.5 * DT_MDL
      d += rate * DT_MDL
    self.assertAlmostEqual(closing - 0.5, -trend.rate, delta=0.2)


class TestFollowPlannerGapTrend(unittest.TestCase):
  def test_approach_vision_misses_is_coasted_within_the_gap_trend_range(self):
    scene = Scene(v_ego=27.8, v_cruise=27.8)
    follower = Follower()
    out, d = run_gap(follower, scene, 60., 3., 1., 27.8)
    for _ in range(round(4. / DT_MDL)):
      if out.coast_request:
        break
      out, d = run_gap(follower, scene, d, 3., DT_MDL, 27.8)
    assert out.coast_request
    assert d / 27.8 < TREND_THW
    assert d > 45.
    assert out.closing > 1.5

  def test_same_approach_without_the_gap_trend_waits(self):
    scene = Scene(v_ego=27.8, v_cruise=27.8)
    scene.set_lead(55., 27.8)
    assert not run(Follower(), scene, 3.).coast_request

  def test_shrinking_gap_to_a_lead_pulling_away_is_ignored(self):
    for v_lead, limited in ((27.8, True), (30., False)):
      with self.subTest(v_lead=v_lead):
        follower = Follower()
        scene = Scene(v_ego=27.8, v_cruise=27.8)
        limits = []
        d = 60.
        for _ in range(round(5. / DT_MDL)):
          out, d = run_gap(follower, scene, d, 3., DT_MDL, v_lead)
          limits.append(out.coast_request or out.alert_level > 0 or out.lead_limited)
        self.assertEqual(limited, any(limits))

  def test_wavering_distance_to_a_far_lead_changes_nothing(self):
    for start, moves in ((87., ((18., 1.3), (0., 1.), (-10., 2.))), (92., ((12., 2.), (0., 1.), (-6., 4.)) * 3)):
      with self.subTest(start=start):
        follower = Follower()
        scene = Scene(v_ego=27.8, v_cruise=27.8)
        limits = []
        d = start
        for closing, seconds in moves:
          for _ in range(round(seconds / DT_MDL)):
            out, d = run_gap(follower, scene, d, closing, DT_MDL, 27.8)
            self.assertGreater(d / 27.8, TREND_THW)
            limits.append(out.coast_request or out.alert_level > 0 or out.lead_limited)
        self.assertFalse(any(limits))

  def test_fast_approach_vision_misses_is_coasted_from_farther_out(self):
    scene = Scene(v_ego=27.8, v_cruise=27.8)
    follower = Follower()
    out, d = run_gap(follower, scene, 110., 9., 1., 27.8)
    while d / 27.8 > TREND_THW and not out.coast_request:
      out, d = run_gap(follower, scene, d, 9., DT_MDL, 27.8)
    assert out.coast_request
    assert TREND_THW + 0.1 < d / 27.8 < TREND_FAST_THW

  def test_coast_on_a_fast_approach_lasts_while_the_car_closes_in(self):
    for closing, misread in ((5.8, 0.), (6., 0.), (6.3, 0.), (6.3, 8.)):
      with self.subTest(closing=closing, misread=misread):
        follower = Follower()
        scene = Scene(v_ego=27.8, v_cruise=27.8)
        v_ego, d, coasts = 27.8, 110., []
        while v_ego > 27.8 - closing + 1.5 and d > 30.:
          out, _ = run_gap(follower, scene, d + (misread if 30 <= sum(coasts) < 40 else 0.), 0., DT_MDL, v_ego)
          coasts.append(out.coast_request)
          scene.cs.aEgo = -0.5 if out.coast_request else 0.
          d -= (v_ego - 27.8 + closing) * DT_MDL
          v_ego += scene.cs.aEgo * DT_MDL
          scene.cs.vEgo = v_ego
        self.assertTrue(coasts[-1])
        self.assertEqual(sorted(coasts), coasts)

  def test_distance_that_settles_nearer_is_not_a_fast_approach(self):
    follower = Follower()
    scene = Scene(v_ego=27.8, v_cruise=27.8)
    d = 110.
    for closing, seconds in ((14., 2.5), (0., 3.)):
      for _ in range(round(seconds / DT_MDL)):
        out, d = run_gap(follower, scene, d, closing, DT_MDL, 27.8)
        self.assertFalse(out.coast_request or out.alert_level > 0)


class TestAccelRequest(unittest.TestCase):
  @staticmethod
  def _scene(shown_kph, lead=None):
    scene = Scene(v_ego=25., v_cruise=27.8)
    scene.cs.vEgoCluster = 25.
    scene.cs.vCruiseCluster = shown_kph
    if lead is not None:
      scene.set_lead(*lead)
    return scene

  def test_asks_for_the_pedal_when_the_plan_wants_more_than_the_set_speed(self):
    follower = Follower()
    scene = self._scene(90.)
    assert not run(follower, scene, ACCEL_REQUEST_TIME - 0.5).accel_request
    assert run(follower, scene, 1.).accel_request

  def test_quiet_without_a_set_speed_near_a_lead_or_on_the_pedal(self):
    for name, scene in (("no set speed", self._scene(255.)), ("close lead", self._scene(90., (40., 25.))),
                        ("pedal", self._scene(88.))):
      with self.subTest(name):
        assert not run(Follower(), scene, ACCEL_REQUEST_TIME + 1.).accel_request
