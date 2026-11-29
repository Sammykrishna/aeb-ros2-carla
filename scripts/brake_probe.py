import carla
import numpy as np

from aeb_bringup.carla_scenario_node import DT_S, ZERO, hold_velocity, is_straight, spawn_on_lane, sync_settings

PEDALS = (0.4, 0.6, 0.8, 1.0)


def brake_to_stop(world: carla.World, wp: carla.Waypoint, brake: float) -> tuple[np.ndarray, np.ndarray]:
    car = spawn_on_lane(world, "vehicle.tesla.model3", wp)
    try:
        for _ in range(20):
            world.tick()
        fwd = car.get_transform().get_forward_vector()
        for _ in range(20):
            hold_velocity(car, fwd, 50 / 3.6)
            world.tick()
        speeds_mps, slips = [], []
        while len(speeds_mps) < 200 and (not speeds_mps or speeds_mps[-1] > 0.1):
            car.apply_control(carla.VehicleControl(brake=brake))
            car.set_target_angular_velocity(ZERO)
            world.tick()
            speeds_mps.append(car.get_velocity().length())
            slips.append(min(w.long_slip for w in car.get_telemetry_data().wheels))
        return np.array(speeds_mps), np.array(slips)
    finally:
        car.destroy()
        world.tick()


def mean_decel_mps2(speeds_mps: np.ndarray, lo_kmh: float, hi_kmh: float) -> float:
    band = np.flatnonzero((speeds_mps * 3.6 >= lo_kmh) & (speeds_mps * 3.6 <= hi_kmh))
    if band.size < 2:
        return float("nan")
    return float((speeds_mps[band[0]] - speeds_mps[band[-1]]) / ((band[-1] - band[0]) * DT_S))


def main():
    client = carla.Client("localhost", 2000)
    client.set_timeout(60.0)
    world = client.get_world()
    original_settings = world.get_settings()
    carla_default = world.get_settings()
    carla_default.synchronous_mode, carla_default.fixed_delta_seconds = True, DT_S
    carla_default.substepping, carla_default.max_substep_delta_time, carla_default.max_substeps = True, 0.01, 10
    try:
        wp = next(w for w in world.get_map().generate_waypoints(20.0) if not w.is_junction and is_straight(w, 150.0))
        print("physics sub-step  pedal  decel 45-25  decel 18-2 (m/s2)  stop from 50  most negative wheel slip above 8 km/h")
        for settings in (carla_default, sync_settings(world)):
            world.apply_settings(settings)
            world.tick()
            for brake in PEDALS:
                speeds_mps, slips = brake_to_stop(world, wp, brake)
                print(f"{settings.max_substep_delta_time * 1000:11.1f} ms  {brake:5.1f}  {mean_decel_mps2(speeds_mps, 25, 45):11.1f}  "
                      f"{mean_decel_mps2(speeds_mps, 2, 18):10.1f}  {speeds_mps.sum() * DT_S:19.1f} m  "
                      f"{slips[speeds_mps * 3.6 > 8].min():8.2f}")
    finally:
        world.apply_settings(original_settings)


if __name__ == "__main__":
    main()
