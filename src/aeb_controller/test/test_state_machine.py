from dataclasses import replace

import numpy as np
import pytest

from aeb_controller.state_machine import (AebParams, AebState, AebStateMachine, compute_ttc, lead_range_m,
                                          crossing_range_m, drop_matched_clusters, path_curvature_1pm, required_decel_mps2)

P = AebParams()
V50 = 50 / 3.6


def settle(sm: AebStateMachine, ego_mps: float, range_m: float | None, closing_mps: float, t0_s: float = 0.0,
           secs: float = 0.4, target_decel_mps2: float = 0.0, dt_s: float = 0.02):
    out = None
    for i in range(int(secs / dt_s) + 1):
        out = sm.step(t0_s + i * dt_s, ego_mps, range_m, closing_mps, target_decel_mps2)
    return out


def test_ttc_inf_when_not_closing():
    assert compute_ttc(30.0, 0.0) == float("inf")
    assert compute_ttc(30.0, -5.0) == float("inf")


def test_ttc_value():
    assert compute_ttc(20.0, 10.0) == 2.0


def test_lead_range_picks_nearest_in_corridor():
    pts_xy_m = np.array([[30.0, 0.5], [12.0, 3.0], [18.0, -1.0], [-5.0, 0.0]])
    assert lead_range_m(pts_xy_m) == 18.0


def test_lead_range_none_when_empty():
    assert lead_range_m(np.empty((0, 2))) is None


def test_no_decel_needed_when_not_closing():
    assert required_decel_mps2(5.0, 0.0, V50, 0.0, P) == 0.0


def test_required_decel_matches_stopping_distance_plus_margins():
    eff_range_m = 30.0 - V50 * P.latency_s - P.margin_m
    assert required_decel_mps2(30.0, V50, V50, 0.0, P) == pytest.approx(V50 ** 2 / (2 * eff_range_m))


def test_braking_target_raises_requirement_only_when_it_matters():
    plain = required_decel_mps2(15.0, 10.0, V50, 0.0, P)
    braking = required_decel_mps2(15.0, 10.0, V50, 3.0, P)
    assert braking > plain
    assert required_decel_mps2(15.0, 10.0, V50, 0.2, P) == plain


def test_idle_when_far_and_escalation_ladder_for_stationary_target():
    sm = AebStateMachine()
    assert settle(sm, V50, 90.0, V50)[0] == AebState.IDLE
    assert settle(sm, V50, 55.0, V50, t0_s=0.5)[0] == AebState.WARNING
    assert settle(sm, V50, 34.0, V50, t0_s=1.0)[0] == AebState.PARTIAL_BRAKE
    assert settle(sm, V50, 28.0, V50, t0_s=1.5)[0] == AebState.FULL_BRAKE


def test_full_brake_commanded_early_enough_to_stop_from_50kmh():
    sm = AebStateMachine()
    gap_m, t_s, state = 90.0, 0.0, AebState.IDLE
    while state != AebState.FULL_BRAKE:
        gap_m, t_s = gap_m - V50 * 0.04, t_s + 0.04
        state = sm.step(t_s, V50, gap_m, V50)[0]
    assert gap_m > V50 ** 2 / (2 * P.max_decel_mps2) + 2.0


def test_single_sample_above_threshold_does_not_start_braking():
    sm = AebStateMachine()
    assert settle(sm, V50, 90.0, V50, secs=0.2)[0] == AebState.IDLE
    assert sm.step(0.30, V50, 34.0, V50)[0] == AebState.WARNING
    assert settle(sm, V50, 34.0, V50, t0_s=0.32)[0] == AebState.PARTIAL_BRAKE


def test_demand_beyond_the_cars_limit_bypasses_the_debounce():
    assert AebStateMachine().step(0.0, V50, 12.0, V50)[0] == AebState.FULL_BRAKE


def test_partial_brake_level_follows_demand_through_the_measured_pedal_map():
    sm = AebStateMachine()
    st, brake, _, a_req_mps2 = settle(sm, V50, 34.0, V50)
    assert st == AebState.PARTIAL_BRAKE
    assert brake == pytest.approx((P.partial_decel_margin * a_req_mps2 - P.brake_offset_mps2) / P.brake_gain_mps2)
    assert P.min_partial_brake < brake < 1.0


def test_partial_brake_decays_slowly_as_demand_falls():
    sm = AebStateMachine()
    brake_a = settle(sm, V50, 34.0, V50)[1]
    brake_b = settle(sm, V50, 80.0, V50, t0_s=0.5, secs=0.5)[1]
    assert brake_b == pytest.approx(brake_a - P.brake_decay_per_s * 0.6, abs=0.03)


def test_partial_brake_never_drops_when_decay_is_off():
    sm = AebStateMachine(replace(P, brake_decay_per_s=0.0))
    brake_a = settle(sm, V50, 34.0, V50)[1]
    assert settle(sm, V50, 80.0, V50, t0_s=0.5, secs=0.5)[1] == brake_a


def test_partial_brake_decay_stops_at_the_minimum_level():
    sm = AebStateMachine(replace(P, release_s=100.0))
    settle(sm, V50, 34.0, V50)
    assert settle(sm, V50, 200.0, V50, t0_s=0.5, secs=3.0)[1] == P.min_partial_brake


def test_brake_latches_until_stopped_then_holds_then_releases():
    sm = AebStateMachine()
    sm.step(0.0, V50, 12.0, V50)
    st, brake, _, _ = sm.step(0.1, 10.0, None, 0.0)
    assert st == AebState.FULL_BRAKE and brake == 1.0
    assert sm.step(0.2, 0.0, 5.0, 0.0)[0] == AebState.HOLD
    assert sm.step(1.0, 0.0, None, 0.0)[0] == AebState.HOLD
    assert sm.step(2.5, 0.0, None, 0.0)[0] == AebState.IDLE


def test_short_spike_in_target_decel_is_ignored():
    plain = required_decel_mps2(30.0, 8.3, V50, 0.0, P)
    spike = settle(AebStateMachine(), V50, 30.0, 8.3, secs=0.3, target_decel_mps2=3.0)[3]
    assert spike == pytest.approx(plain)


def test_sustained_target_decel_is_used():
    plain = required_decel_mps2(30.0, 8.3, V50, 0.0, P)
    sustained = settle(AebStateMachine(), V50, 30.0, 8.3, secs=0.7, target_decel_mps2=3.0)[3]
    assert sustained > plain


def test_strong_target_decel_is_used_immediately():
    plain = required_decel_mps2(30.0, 8.3, V50, 0.0, P)
    assert AebStateMachine().step(0.0, V50, 30.0, 8.3, 6.0)[3] > plain


def test_target_decel_held_after_braking_starts():
    sm = AebStateMachine()
    assert settle(sm, V50, 18.0, 3.0, secs=0.3, target_decel_mps2=6.0)[0] in (AebState.PARTIAL_BRAKE, AebState.FULL_BRAKE)
    settle(sm, V50 - 1, 17.0, 2.0, t0_s=0.5, secs=0.2, target_decel_mps2=0.0)
    assert sm.target_decel_mps2 == 6.0


def test_warning_does_not_flicker_on_a_single_low_sample():
    sm = AebStateMachine()
    assert sm.step(0.00, V50, 55.0, V50)[0] == AebState.WARNING
    assert sm.step(0.05, V50, 90.0, V50)[0] == AebState.WARNING
    assert sm.step(0.60, V50, 90.0, V50)[0] == AebState.IDLE


def test_brake_releases_after_the_threat_has_been_gone_for_a_while():
    sm = AebStateMachine()
    sm.step(0.0, V50, 12.0, V50)
    assert settle(sm, 8.0, None, 0.0, t0_s=0.1, secs=0.8)[0] in (AebState.PARTIAL_BRAKE, AebState.FULL_BRAKE)
    st, brake, _, _ = settle(sm, 8.0, None, 0.0, t0_s=0.9, secs=0.4)
    assert st == AebState.IDLE and brake == 0.0


def test_brake_does_not_release_while_the_threat_is_still_there():
    sm = AebStateMachine()
    sm.step(0.0, V50, 12.0, V50)
    assert settle(sm, 8.0, 30.0, 8.0, t0_s=0.1, secs=2.0)[0] in (AebState.PARTIAL_BRAKE, AebState.FULL_BRAKE)


def test_brake_stays_on_while_crawling_toward_a_stopped_object():
    sm = AebStateMachine()
    sm.step(0.0, V50, 12.0, V50)
    # closing below the noise floor makes the required decel zero, which used to release the brake
    st, brake, _, a_req_mps2 = settle(sm, 0.6, 4.0, 0.3, t0_s=0.1, secs=3.0)
    assert a_req_mps2 == 0.0 and st in (AebState.PARTIAL_BRAKE, AebState.FULL_BRAKE) and brake > 0.0
    assert sm.step(3.2, 0.05, 4.0, 0.0)[0] == AebState.HOLD


def test_brake_releases_once_a_moving_lead_has_been_matched():
    sm = AebStateMachine()
    sm.step(0.0, V50, 12.0, V50)
    st, brake, _, _ = settle(sm, 6.0, 15.0, 0.0, t0_s=0.1, secs=1.5)
    assert st == AebState.IDLE and brake == 0.0


def test_can_brake_again_after_a_release():
    sm = AebStateMachine()
    sm.step(0.0, V50, 12.0, V50)
    settle(sm, 8.0, None, 0.0, t0_s=0.1, secs=1.5)
    assert sm.state == AebState.IDLE
    assert sm.step(2.0, V50, 12.0, V50)[0] == AebState.FULL_BRAKE


def test_full_brake_needs_the_demand_sustained_unless_it_exceeds_the_cars_limit():
    sm = AebStateMachine()
    assert settle(sm, V50, 31.0, V50, secs=0.2)[0] == AebState.PARTIAL_BRAKE
    assert settle(sm, V50, 31.0, V50, t0_s=0.22, secs=0.2)[0] == AebState.FULL_BRAKE


def test_a_brief_overshoot_past_the_full_threshold_does_not_latch_full_brake():
    sm = AebStateMachine()
    settle(sm, V50, 34.0, V50, secs=0.4)
    assert sm.step(0.42, V50, 31.0, V50)[0] == AebState.PARTIAL_BRAKE
    assert settle(sm, V50, 34.0, V50, t0_s=0.44, secs=0.4)[0] == AebState.PARTIAL_BRAKE


def test_full_brake_steps_down_to_partial_when_the_demand_falls():
    sm = AebStateMachine()
    sm.step(0.0, V50, 12.0, V50)
    assert sm.state == AebState.FULL_BRAKE
    assert settle(sm, 8.0, 30.0, 8.0, t0_s=0.1, secs=0.2)[0] == AebState.FULL_BRAKE
    st, brake, _, _ = settle(sm, 8.0, 30.0, 8.0, t0_s=0.4, secs=0.5)
    assert st == AebState.PARTIAL_BRAKE and brake < 1.0


def test_closing_speed_is_clamped_to_what_the_ego_can_physically_close():
    glitch = required_decel_mps2(67.0, 30.0, 5.6, 0.0, P)
    assert glitch == pytest.approx(required_decel_mps2(67.0, 5.6 + P.max_closing_excess_mps, 5.6, 0.0, P))
    assert glitch / P.max_decel_mps2 < P.warn_ratio


def test_a_range_glitch_on_a_stationary_target_far_away_does_not_brake():
    sm = AebStateMachine()
    out = None
    for i, (range_m, closing_mps) in enumerate([(75.3, 4.0), (67.7, 30.0), (70.0, 22.0), (67.1, 18.0)]):
        out = settle(sm, 5.6, range_m, closing_mps, t0_s=i * 0.25, secs=0.2)
    assert out[0] in (AebState.IDLE, AebState.WARNING) and out[1] == 0.0


def test_a_young_track_cannot_close_faster_than_the_ego_drives():
    sm = AebStateMachine()
    _, _, ttc_s, a_req_mps2 = sm.step(0.0, 5.6, 40.0, 5.6 + P.max_closing_excess_mps)
    assert ttc_s == pytest.approx(40.0 / 5.6)
    assert a_req_mps2 == pytest.approx(required_decel_mps2(40.0, 5.6, 5.6, 0.0, P))


def test_an_older_track_may_exceed_the_ego_speed_by_the_usual_margin():
    sm = AebStateMachine()
    settle(sm, 5.6, 40.0, 5.6, secs=P.young_track_s)
    _, _, ttc_s, _ = sm.step(P.young_track_s + 0.05, 5.6, 40.0, 5.6 + P.max_closing_excess_mps)
    assert ttc_s == pytest.approx(40.0 / (5.6 + P.max_closing_excess_mps))


def test_losing_the_track_makes_the_next_one_young_again():
    sm = AebStateMachine()
    settle(sm, 5.6, 40.0, 5.6, secs=1.0)
    sm.step(1.1, 5.6, None, 0.0)
    _, _, ttc_s, _ = sm.step(1.2, 5.6, 40.0, 5.6 + P.max_closing_excess_mps)
    assert ttc_s == pytest.approx(40.0 / 5.6)


BEND_RADIUS_M = 147.0


def point_on_bend(arc_m: float, outward_m: float = 0.0, left: bool = True) -> np.ndarray:
    angle_rad = arc_m / BEND_RADIUS_M
    radius_m = BEND_RADIUS_M + outward_m
    x_m, y_m = radius_m * np.sin(angle_rad), BEND_RADIUS_M - radius_m * np.cos(angle_rad)
    return np.array([[x_m, y_m if left else -y_m]])


@pytest.mark.parametrize("left", [True, False])
def test_a_car_on_a_bend_is_on_the_path_only_when_the_path_follows_the_bend(left):
    curvature = (1.0 if left else -1.0) / BEND_RADIUS_M
    on_arc = point_on_bend(57.0, left=left)
    assert lead_range_m(on_arc) is None
    assert lead_range_m(on_arc, curvature_1pm=curvature) == pytest.approx(on_arc[0, 0])


@pytest.mark.parametrize("left", [True, False])
@pytest.mark.parametrize("outward_m", [-3.0, 3.0])
def test_a_car_in_the_next_lane_on_a_bend_is_not_on_the_path(left, outward_m):
    curvature = (1.0 if left else -1.0) / BEND_RADIUS_M
    assert lead_range_m(point_on_bend(40.0, outward_m, left), curvature_1pm=curvature) is None


def test_the_straight_strip_is_unchanged_without_curvature():
    pts_xy_m = np.array([[30.0, 0.5], [12.0, 3.0], [18.0, -1.0], [-5.0, 0.0]])
    assert lead_range_m(pts_xy_m, curvature_1pm=0.0) == lead_range_m(pts_xy_m) == 18.0


def test_curvature_follows_the_yaw_rate_and_ignores_a_car_that_barely_moves():
    assert path_curvature_1pm(0.1, 14.0) == pytest.approx(0.1 / 14.0)
    assert path_curvature_1pm(-0.1, 14.0) < 0.0
    assert path_curvature_1pm(0.1, 1.9) == 0.0


def track(x_m: float, lat_m: float, vx_mps: float, vlat_mps: float,
          vlat_err_mps: float = 0.1) -> np.ndarray:
    return np.array([[x_m, lat_m, vx_mps, vlat_mps, vlat_err_mps]])


def test_an_object_beside_the_path_that_does_not_move_is_not_a_crossing_threat():
    assert crossing_range_m(track(20.0, 3.0, -8.3, 0.0), 8.3) is None


def test_a_walker_who_will_be_on_the_path_when_the_car_arrives_is_a_threat():
    assert crossing_range_m(track(20.0, -4.0, -8.3, 1.4), 8.3) == pytest.approx((20.0, 8.3))


def test_a_walker_who_will_have_passed_the_path_before_the_car_arrives_is_not_a_threat():
    assert crossing_range_m(track(28.0, -3.0, -8.3, 1.4), 8.3) is None


def test_a_lateral_speed_below_the_minimum_counts_as_zero():
    assert crossing_range_m(track(20.0, -3.0, -8.3, 0.3), 8.3) is None


def test_an_object_standing_on_the_path_is_a_threat_and_one_pulling_away_is_not():
    assert crossing_range_m(track(20.0, 0.3, -8.3, 0.0), 8.3) is not None
    assert crossing_range_m(track(20.0, 0.0, 3.0, 0.0), 8.3) is None


def test_crossing_threats_beyond_the_range_limit_are_ignored_and_the_nearest_one_wins():
    tracks = np.vstack([track(42.0, -6.0, -8.3, 1.4), track(24.0, -3.5, -8.3, 1.4), track(18.0, -3.0, -8.3, 1.4)])
    assert crossing_range_m(tracks, 8.3)[0] == 18.0
    assert crossing_range_m(tracks[:1], 8.3) is None


def test_a_far_walker_counts_only_when_the_sideways_speed_is_certain():
    assert crossing_range_m(track(36.0, -4.0, -16.7, 1.4, 0.2), 16.7) == pytest.approx((36.0, 16.7))
    assert crossing_range_m(track(36.0, -4.0, -16.7, 1.4, 0.5), 16.7) is None
    assert crossing_range_m(track(28.0, -3.0, -16.7, 1.4, 0.5), 16.7) is not None


def test_a_far_object_that_runs_along_with_the_car_is_not_crossing():
    assert crossing_range_m(track(33.0, -5.1, -7.2, 1.0, 0.1), 14.0) is None


def test_a_far_object_that_does_not_move_sideways_is_left_to_the_lead_tracker():
    assert crossing_range_m(track(36.0, 0.3, -16.7, 0.0), 16.7) is None


def test_a_cluster_on_a_camera_object_is_dropped_and_a_separate_one_is_kept():
    camera = np.array([[30.0, 0.2]])
    clusters = np.array([[29.0, 0.5], [30.5, 3.0], [50.0, 0.0]])
    assert drop_matched_clusters(clusters, camera).tolist() == [[30.5, 3.0], [50.0, 0.0]]


def test_with_no_camera_objects_every_cluster_is_kept_and_with_no_clusters_nothing_is():
    clusters = np.array([[29.0, 0.5]])
    assert drop_matched_clusters(clusters, np.empty((0, 2))).tolist() == [[29.0, 0.5]]
    assert len(drop_matched_clusters(np.empty((0, 2)), np.array([[30.0, 0.0]]))) == 0
