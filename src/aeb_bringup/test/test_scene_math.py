import math

import numpy as np
import pytest
import yaml
from ament_index_python.packages import get_package_share_directory

from aeb_bringup.regression import SETS
from aeb_controller.state_machine import AebParams
from aeb_bringup.scenario_cfg import CHILD_MODELS, jitter_cfg
from aeb_bringup.scene_math import (clearance_m, lane_change, path_coords, path_pose, pursuit_curvature,
                                    walker_lead_s)

# a quarter circle of radius 50 turning towards positive y, which is a right turn in carla's frame
ANGLE_RAD = np.linspace(0.0, math.pi / 2, 200)
BEND_XY = np.stack([50.0 * np.sin(ANGLE_RAD), 50.0 - 50.0 * np.cos(ANGLE_RAD)], axis=1)


def load(name: str) -> dict:
    with open(get_package_share_directory("aeb_bringup") + f"/config/{name}.yaml") as f:
        return yaml.safe_load(f)


def test_lane_change_starts_and_ends_at_rest():
    assert lane_change(0.0, 3.0, 3.5) == (0.0, 0.0)
    offset_m, rate_mps = lane_change(3.0, 3.0, 3.5)
    assert offset_m == pytest.approx(3.5) and rate_mps == pytest.approx(0.0, abs=1e-9)


def test_lane_change_does_not_move_before_it_starts():
    assert lane_change(-0.05, 3.0, 3.5) == (0.0, 0.0)


def test_lane_change_is_half_way_at_half_time():
    assert lane_change(1.5, 3.0, 3.5)[0] == pytest.approx(1.75)


def test_walker_lead_covers_walk_and_ramp():
    assert walker_lead_s(4.0, 2.0) == pytest.approx(2.3)


@pytest.mark.parametrize("along_m, lat_m, expected_m", [
    (3.0, 0.0, 0.35),   # ahead of the front bumper
    (0.0, 2.0, 0.75),   # beside the car
    (2.5, 0.0, -0.15),  # touching the front
    (-30.0, 0.0, 27.35)])
def test_clearance_to_car_footprint(along_m, lat_m, expected_m):
    assert clearance_m(along_m, lat_m, 2.4, 2.4, 1.0, 0.25) == pytest.approx(expected_m)


def test_path_coords_follow_the_bend():
    xy, _ = path_pose(BEND_XY, 40.0, 3.5)
    s_m, lat_m = path_coords(BEND_XY, xy)
    assert s_m == pytest.approx(40.0, abs=0.05) and lat_m == pytest.approx(3.5, abs=0.01)


def test_path_lateral_is_positive_to_the_right():
    straight_xy = np.array([[0.0, 0.0], [10.0, 0.0]])
    assert path_coords(straight_xy, np.array([5.0, 2.0])) == pytest.approx((5.0, 2.0))


def test_pursuit_recovers_the_bend_radius():
    pos_xy, yaw_rad = path_pose(BEND_XY, 20.0)
    curvature = pursuit_curvature(pos_xy, yaw_rad, path_pose(BEND_XY, 28.0)[0])
    assert 1.0 / curvature == pytest.approx(50.0, rel=0.02)


def test_every_listed_scene_is_defined_and_judged():
    scenarios, marks = load("scenarios"), load("regression")
    for names in SETS.values():
        for name in names:
            assert name in scenarios and name in marks, name


def test_level_copies_differ_only_in_road_and_length():
    scenarios = load("scenarios")
    for name in SETS["baseline"]:
        base, flat = scenarios[name.removesuffix("_flat")], scenarios[name]
        # the moving lead starts closer so that both cars stay on the 120 m straight
        allowed = {"spawn", "duration_s", "gap_m"} if name == "CCRm_50_20_flat" else {"spawn", "duration_s"}
        assert {k for k in flat if flat[k] != base.get(k)} <= allowed, name


def test_crossing_jitter_only_lowers_the_speed():
    cfg = load("scenarios")["PED_cross_30"]
    for seed in range(20):
        out = jitter_cfg(cfg, np.random.default_rng(seed))
        assert 28.0 <= out["ego_kmh"] <= 30.0 and out["walk_offset_m"] == 4.0 and out["target_model"] in CHILD_MODELS


def test_standing_jitter_never_moves_the_pedestrian_closer():
    cfg = load("scenarios")["FP_ped_side"]
    assert all(jitter_cfg(cfg, np.random.default_rng(s))["side_clearance_m"] >= 1.0 for s in range(20))


def test_cutin_jitter_moves_the_trigger():
    cfg = load("scenarios")["CUTIN_far"]
    triggers = {jitter_cfg(cfg, np.random.default_rng(s))["cutin_ttc_s"] for s in range(5)}
    assert len(triggers) == 5 and all(abs(t - 4.0) <= 0.2 for t in triggers)


def test_launch_params_match_the_controller_defaults():
    # the launch file overrides the defaults, so a stale value here silently undoes a change in AebParams
    launched = load("aeb_params")["aeb_controller"]["ros__parameters"]
    defaults = vars(AebParams())
    assert {k: v for k, v in launched.items() if k in defaults} == {k: defaults[k] for k in launched if k in defaults}
