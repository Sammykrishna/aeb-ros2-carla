import numpy as np
import pytest

from aeb_controller.tracking import ObjectTracks, RangeTracker

DT_S = 0.05


def feed(tracker: RangeTracker, ranges_m: np.ndarray) -> float:
    for i, r in enumerate(ranges_m):
        tracker.update(i * DT_S, float(r))
    return (len(ranges_m) - 1) * DT_S


def test_stationary_target_closing_speed_is_quiet_despite_noise():
    rng = np.random.default_rng(0)
    t_s = np.arange(0, 1.5, DT_S)
    tracker = RangeTracker()
    now_s = feed(tracker, 60.0 - 13.9 * t_s + rng.normal(0, 0.1, len(t_s)))
    range_m, closing_mps, _ = tracker.estimate(now_s)
    assert closing_mps == pytest.approx(13.9, abs=0.6)
    assert range_m == pytest.approx(60.0 - 13.9 * now_s, abs=0.3)


def test_braking_target_shows_positive_closing_acceleration():
    rng = np.random.default_rng(1)
    t_s = np.arange(0, 3.0, DT_S)
    ranges_m = 40.0 - 0.5 * 2.0 * np.clip(t_s - 1.0, 0.0, None) ** 2 + rng.normal(0, 0.05, len(t_s))
    tracker = RangeTracker()
    now_s = feed(tracker, ranges_m)
    _, closing_mps, accel_mps2 = tracker.estimate(now_s)
    assert closing_mps == pytest.approx(4.0, abs=1.0)
    assert 0.8 < accel_mps2 < 3.5


def test_extrapolates_to_now_to_cover_pipeline_latency():
    tracker = RangeTracker()
    now_s = feed(tracker, 50.0 - 10.0 * np.arange(0, 1.0, DT_S))
    range_m, _, _ = tracker.estimate(now_s + 0.1)
    assert range_m == pytest.approx(50.0 - 10.0 * (now_s + 0.1), abs=0.05)


def test_needs_enough_history():
    tracker = RangeTracker()
    now_s = feed(tracker, np.array([30.0, 29.5, 29.0]))
    assert tracker.estimate(now_s) is None


def test_stale_track_returns_none_and_gap_resets_history():
    tracker = RangeTracker()
    now_s = feed(tracker, 50.0 - 10.0 * np.arange(0, 1.0, DT_S))
    assert tracker.estimate(now_s + 0.5) is None
    tracker.update(now_s + 2.0, 20.0)
    assert len(tracker.t_s) == 1


def test_range_jump_resets_track():
    tracker = RangeTracker()
    now_s = feed(tracker, 50.0 - 10.0 * np.arange(0, 1.0, DT_S))
    tracker.update(now_s + DT_S, 12.0)
    assert len(tracker.t_s) == 1


def walk_in(tracks: ObjectTracks, start_s: float, secs: float, with_car: bool = False, dt_s: float = DT_S):
    for t_s in np.arange(start_s, start_s + secs, dt_s):
        pts = [[30.0 - 8.3 * t_s, -4.0 + 1.4 * t_s]]
        if with_car:
            pts.append([45.0 - 8.3 * t_s, 3.5])
        tracks.update(t_s, np.array(pts))
    return t_s


def test_object_tracks_estimate_the_range_and_lateral_rates_of_each_object():
    tracks = ObjectTracks()
    now_s = walk_in(tracks, 0.0, 0.6, with_car=True)
    est = tracks.estimates(now_s)
    assert len(est) == 2
    walker = est[np.argmin(est[:, 0])]
    assert walker[2] == pytest.approx(-8.3, abs=0.1) and walker[3] == pytest.approx(1.4, abs=0.1)
    assert walker[0] == pytest.approx(30.0 - 8.3 * now_s, abs=0.1)
    assert est[np.argmax(est[:, 0]), 3] == pytest.approx(0.0, abs=0.05)


def test_object_tracks_need_enough_samples_over_enough_time():
    tracks = ObjectTracks()
    now_s = walk_in(tracks, 0.0, 0.12)
    assert len(tracks.estimates(now_s)) == 0


def test_object_tracks_survive_a_gap_in_detections_and_drop_an_object_that_is_gone():
    tracks = ObjectTracks()
    walk_in(tracks, 0.0, 0.4)
    walk_in(tracks, 0.9, 0.4)
    assert len(tracks.tracks) == 1
    assert len(tracks.estimates(1.3)) == 1
    tracks.update(3.0, np.array([[10.0, 0.0]]))
    assert len(tracks.tracks) == 1 and tracks.tracks[0]["x"][0] == 10.0


def test_lateral_speed_error_is_small_for_a_walker_and_large_for_a_jumping_parked_car():
    rng = np.random.default_rng(0)
    walker, parked = ObjectTracks(), ObjectTracks()
    for t_s in np.arange(0.0, 0.5, DT_S):
        walker.update(t_s, np.array([[45.0 - 16.7 * t_s, -4.0 + 1.4 * t_s]]))
        parked.update(t_s, np.array([[45.0 - 16.7 * t_s, 3.2 + rng.normal(0.0, 0.3)]]))
    walker_err_mps, parked_err_mps = walker.estimates(0.5)[0, 4], parked.estimates(0.5)[0, 4]
    assert walker_err_mps < 0.3 < parked_err_mps


def test_a_hit_on_the_flank_of_a_parked_car_does_not_take_over_its_track():
    tracks = ObjectTracks()
    for t_s in np.arange(0.0, 0.5, DT_S):
        tracks.update(t_s, np.array([[41.0 - 13.9 * t_s, 3.3]]))
    tracks.update(0.5, np.array([[36.1, 2.3]]))
    assert len(tracks.tracks) == 2
    tracks.update(0.55, np.array([[41.0 - 13.9 * 0.55, 3.3]]))
    assert len(tracks.tracks) == 2 and abs(tracks.estimates(0.55)[0, 3]) < 0.1
