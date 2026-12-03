import numpy as np

TARGET_MODELS = ["vehicle.audi.a2", "vehicle.audi.tt", "vehicle.citroen.c3", "vehicle.nissan.micra",
                 "vehicle.seat.leon", "vehicle.toyota.prius"]
CHILD_MODELS = [f"walker.pedestrian.{i:04d}" for i in range(9, 15)]


def jitter_pedestrian(cfg: dict, rng: np.random.Generator) -> dict:
    crossing = cfg["type"] == "crossing"
    # un r152 allows the test speed to be missed only downwards, by up to 2 km/h
    speed_kmh = cfg["ego_kmh"] + (rng.uniform(-2.0, 0.0) if crossing else rng.uniform(-1.0, 1.0))
    out = dict(cfg, ego_kmh=speed_kmh, gap_m=cfg["gap_m"] * rng.uniform(0.95, 1.05),
               target_model=str(rng.choice(CHILD_MODELS)))
    if not crossing:
        out["side_clearance_m"] = cfg["side_clearance_m"] + rng.uniform(0.0, 0.2)
    return out


def jitter_cfg(cfg: dict, rng: np.random.Generator) -> dict:
    if cfg["type"] in ("crossing", "standing"):
        return jitter_pedestrian(cfg, rng)
    out = dict(cfg, ego_kmh=cfg["ego_kmh"] + rng.uniform(-1.0, 1.0))
    if "brake_after_s" in cfg:
        out["brake_after_s"] = cfg["brake_after_s"] + rng.uniform(-0.2, 0.2)
    if cfg.get("no_target"):
        return out
    if cfg["target_kmh"] > 0:
        out["target_kmh"] = cfg["target_kmh"] + rng.uniform(-1.0, 1.0)
    out["gap_m"] = cfg["gap_m"] * rng.uniform(0.95, 1.05)
    out["lateral_offset_m"] = cfg.get("lateral_offset_m", 0.0) + rng.uniform(-0.2, 0.2)
    out["target_model"] = str(rng.choice(TARGET_MODELS))
    for key in ("cutin_ttc_s", "cutin_after_s"):
        if key in cfg:
            out[key] = cfg[key] + rng.uniform(-0.2, 0.2)
    return out
