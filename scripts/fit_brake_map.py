import argparse
import csv

import carla
import numpy as np

from aeb_bringup.carla_scenario_node import DT_S, ZERO, hold_velocity, is_straight, spawn_on_lane, sync_settings

PEDALS = np.round(np.arange(0.1, 1.01, 0.1), 1)
BIN_EDGES_MPS = np.array([0.5, 2.0, 4.0, 6.0, 8.0, 10.0, 12.0])
# the controller decides between these speeds, and below 2 m/s it only has to finish a stop
FIT_LO_MPS, FIT_HI_MPS, FIT_MIN_PEDAL = 2.0, 12.0, 0.2
LEVEL_SPAWN = (45, -3, 285.0)


def brake_from_50(world: carla.World, wp: carla.Waypoint, pedal: float) -> tuple[np.ndarray, np.ndarray]:
    car = spawn_on_lane(world, "vehicle.tesla.model3", wp)
    town_map = world.get_map()
    try:
        for _ in range(20):
            world.tick()
        fwd = car.get_transform().get_forward_vector()
        for _ in range(20):
            hold_velocity(car, fwd, 50 / 3.6)
            world.tick()
        speeds_mps, grades_pct = [], []
        while len(speeds_mps) < 600 and (not speeds_mps or speeds_mps[-1] > 0.05):
            car.apply_control(carla.VehicleControl(brake=float(pedal)))
            car.set_target_angular_velocity(ZERO)
            world.tick()
            speeds_mps.append(car.get_velocity().length())
            pitch_deg = town_map.get_waypoint(car.get_location()).transform.rotation.pitch
            grades_pct.append(abs(np.tan(np.radians(pitch_deg))) * 100.0)
        return np.array(speeds_mps), np.array(grades_pct)
    finally:
        car.destroy()
        world.tick()


def band_decel_mps2(speeds_mps: np.ndarray, lo_mps: float, hi_mps: float) -> float:
    idx = np.flatnonzero((speeds_mps >= lo_mps) & (speeds_mps < hi_mps))
    if idx.size < 3:
        return float("nan")
    return float((speeds_mps[idx[0]] - speeds_mps[idx[-1]]) / ((idx[-1] - idx[0]) * DT_S))


def lag_s(speeds_mps: np.ndarray, steady_mps2: float) -> float:
    decel_mps2 = -np.diff(np.concatenate([[50 / 3.6], speeds_mps])) / DT_S
    return float((np.argmax(decel_mps2 >= 0.63 * steady_mps2) + 1) * DT_S)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--road", choices=("level", "hill"), default="level")
    parser.add_argument("--csv", help="also write the deceleration of every pedal level and speed band to this file")
    args = parser.parse_args()
    client = carla.Client("localhost", 2000)
    client.set_timeout(120.0)
    world = client.get_world()
    if not world.get_map().name.endswith("Town04"):
        world = client.load_world("Town04")
    original_settings = world.get_settings()
    try:
        world.apply_settings(sync_settings(world))
        world.tick()
        if args.road == "level":
            wp = world.get_map().get_waypoint_xodr(*LEVEL_SPAWN)
        else:
            # the road the earlier straight scenes and scripts/brake_probe.py use
            wp = next(w for w in world.get_map().generate_waypoints(20.0) if not w.is_junction and is_straight(w, 150.0))
        bins = list(zip(BIN_EDGES_MPS[:-1], BIN_EDGES_MPS[1:]))
        print(f"{args.road} road, deceleration in m/s2 by speed band (m/s)")
        print("pedal  " + "  ".join(f"{lo:>4.1f}-{hi:<4.1f}" for lo, hi in bins) + "   lag    stop from 50   max grade")
        table = np.full((PEDALS.size, len(bins)), np.nan)
        for i, pedal in enumerate(PEDALS):
            speeds_mps, grades_pct = brake_from_50(world, wp, pedal)
            table[i] = [band_decel_mps2(speeds_mps, lo, hi) for lo, hi in bins]
            steady_mps2 = np.nanmedian(table[i, 1:])
            stop_m = speeds_mps.sum() * DT_S if speeds_mps[-1] <= 0.05 else float("nan")
            print(f"{pedal:5.1f}  " + "  ".join(f"{d:9.2f}" for d in table[i])
                  + f"   {lag_s(speeds_mps, steady_mps2):.2f} s  {stop_m:9.1f} m   {grades_pct.max():6.2f} %")

        if args.csv:
            with open(args.csv, "w", newline="") as f:
                writer = csv.writer(f)
                writer.writerow(["road", "pedal", "band_lo_mps", "band_hi_mps", "decel_mps2"])
                writer.writerows((args.road, pedal, lo, hi, f"{table[i, j]:.3f}")
                                 for i, pedal in enumerate(PEDALS) for j, (lo, hi) in enumerate(bins))

        mids_mps = BIN_EDGES_MPS[:-1] + np.diff(BIN_EDGES_MPS) / 2
        use = (PEDALS[:, None] >= FIT_MIN_PEDAL) & (mids_mps[None, :] > FIT_LO_MPS) & (mids_mps[None, :] < FIT_HI_MPS)
        pedal_grid = np.broadcast_to(PEDALS[:, None], table.shape)
        x, y = pedal_grid[use & ~np.isnan(table)], table[use & ~np.isnan(table)]
        gain_mps2, offset_mps2 = np.polyfit(x, y, 1)
        rmse_mps2 = float(np.sqrt(np.mean((offset_mps2 + gain_mps2 * x - y) ** 2)))
        print(f"\nfit over pedal >= {FIT_MIN_PEDAL} and {FIT_LO_MPS}-{FIT_HI_MPS} m/s: "
              f"decel = {offset_mps2:.2f} + {gain_mps2:.2f} * pedal, rms error {rmse_mps2:.2f} m/s2")
        print(f"full pedal in that band: {np.nanmedian(table[-1, 1:]):.2f} m/s2")
    finally:
        world.apply_settings(original_settings)


if __name__ == "__main__":
    main()
