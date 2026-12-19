import numpy as np
import pytest

from aeb_fusion.lidar_only import cluster_objects, fit_ground, object_points, to_current_frame

RNG = np.random.default_rng(0)


def road(slope: float = 0.0, z0_m: float = -1.8) -> np.ndarray:
    x_m = RNG.uniform(3.0, 45.0, 600)
    y_m = RNG.uniform(-4.0, 4.0, 600)
    return np.c_[x_m, y_m, z0_m + slope * x_m + RNG.normal(0, 0.02, 600)]


def person_points(x_m: float, y_m: float, n: int) -> np.ndarray:
    return np.c_[x_m + RNG.uniform(-0.1, 0.1, n), y_m + RNG.uniform(-0.2, 0.2, n), RNG.uniform(-1.5, -0.7, n)]


def test_ground_fit_finds_a_level_road_even_with_a_car_on_it():
    car = np.c_[RNG.uniform(20.0, 20.3, 80), RNG.uniform(-0.9, 0.9, 80), RNG.uniform(-1.6, -0.3, 80)]
    z0_m, slope = fit_ground(np.vstack([road(), car]))
    assert z0_m == pytest.approx(-1.8, abs=0.05) and slope == pytest.approx(0.0, abs=0.005)


def test_ground_fit_follows_a_slope():
    z0_m, slope = fit_ground(road(slope=0.05))
    assert slope == pytest.approx(0.05, abs=0.005) and z0_m == pytest.approx(-1.8, abs=0.05)


def test_ground_fit_gives_up_on_too_few_points_or_an_absurd_slope():
    assert fit_ground(road()[:20]) is None
    assert fit_ground(road(slope=0.3)) is None


def test_object_points_keep_what_is_between_kerb_and_gantry_height():
    ground = (-1.8, 0.0)
    pts = np.array([[10.0, 0.0, -1.8], [10.0, 0.0, -1.7], [10.0, 0.0, -1.0], [10.0, 0.0, 0.2], [10.0, 0.0, 0.5]])
    assert object_points(pts, ground).shape == (2, 2)


def test_object_heights_are_measured_from_the_slope_not_from_a_flat_road():
    pts = np.array([[40.0, 0.0, -1.8 + 0.05 * 40.0 + 0.1], [40.0, 0.0, -1.8 + 0.05 * 40.0 + 1.0]])
    assert len(object_points(pts, (-1.8, 0.05))) == 1


def test_points_move_back_and_turn_with_the_car():
    assert to_current_frame(np.array([[20.0, 0.0]]), 10.0, 0.0, 0.5) == pytest.approx(np.array([[15.0, 0.0]]))
    turned = to_current_frame(np.array([[10.0, 0.0]]), 0.0, np.pi / 2, 1.0)
    assert turned == pytest.approx(np.array([[0.0, -10.0]]), abs=1e-9)


def test_a_few_points_from_three_frames_make_a_cluster_and_one_frame_does_not():
    pts = person_points(25.0, 0.5, 4)
    assert cluster_objects(pts, np.array([0, 1, 2, 2]), 2)[0, 0:2] == pytest.approx([24.9, 0.5], abs=0.3)
    assert len(cluster_objects(pts, np.zeros(4, int), 0)) == 0


def test_too_few_points_do_not_make_a_cluster():
    assert len(cluster_objects(person_points(25.0, 0.0, 2), np.array([0, 1]), 1)) == 0
    assert len(cluster_objects(person_points(25.0, 0.0, 4), np.array([0, 0, 1, 1]), 1)) == 0


def test_a_wide_wall_is_not_a_cluster_and_two_objects_stay_apart():
    wall = np.c_[np.full(40, 20.0), np.linspace(-5.0, 5.0, 40)]
    assert len(cluster_objects(wall, np.arange(40) % 3, 2)) == 0
    two = np.vstack([person_points(25.0, 2.0, 4)[:, :2], person_points(25.0, -2.0, 4)[:, :2]])
    assert len(cluster_objects(two, np.tile([0, 1, 2, 2], 2), 2)) == 2


def test_cluster_range_comes_from_the_newest_frame():
    # older frames sit nearer when the target moves away, and they should not pull the range in
    pts = np.array([[22.0, 0.0], [22.1, 0.0], [23.0, 0.0], [23.1, 0.0]])
    assert cluster_objects(pts, np.array([0, 1, 2, 2]), 2)[0, 0] == pytest.approx(23.0)


def test_clusters_come_nearest_first_and_points_outside_the_grid_are_ignored():
    pts = np.vstack([person_points(30.0, 0.0, 4)[:, :2], person_points(15.0, 0.0, 4)[:, :2], [[-5.0, 0.0]], [[200.0, 0.0]]])
    out = cluster_objects(pts, np.r_[np.tile([0, 1, 2, 2], 2), 0, 0], 2)
    assert out[:, 0] == pytest.approx([14.9, 29.9], abs=0.3)


def test_a_cluster_with_no_points_in_the_current_frame_is_not_reported():
    pts = person_points(25.0, 0.5, 4)
    assert len(cluster_objects(pts, np.array([0, 1, 2, 2]), 3)) == 0
    assert len(cluster_objects(pts, np.array([0, 1, 2, 2]), 2)) == 1
