# Fitting the brake map again, and moving the baseline to level road

## Why

The controller turns a wanted deceleration into a brake pedal level through a fitted line, decel = 0.67 + 3.83 × pedal, and it assumes the car can give 4.5 m/s2 at most. Both numbers came from runs that were mostly up the hill under nine of the ten earlier scenes. The [wider tests](coverage_plan.md) moved everything new to a level road, and the 30-run baseline is now moving there too, so the map has to describe the car on level ground.

## What others do

Autoware's [brake map calibrator](https://github.com/autowarefoundation/autoware_universe/tree/main/vehicle/autoware_accel_brake_map_calibrator) keeps a table of deceleration by pedal and speed. It throws away data taken with the road pitched more than 0.02 rad, about 2 percent, or while the pedal or the deceleration is changing fast, it allows about 0.3 s from pedal to deceleration, and it says the region near a stop, below about 6 m/s, deserves the most care. By that standard my old fit used the wrong data: the hill climbs 2.5 to 6 percent, and the samples came from recorded runs where the pedal moved all the time.

## The measurement

`scripts/fit_brake_map.py` spawns the ego car (a Tesla Model 3) on a road, holds it at 50 km/h, then brakes it to a stop with a fixed pedal, for pedal levels 0.1 to 1.0. The deceleration is measured over 2 m/s speed bands, leaving out the band above 12 m/s where the brake is still building up. The rule chosen before measuring: keep the controller's straight line if it fits within 0.2 m/s2 RMS over pedal 0.2 to 1.0 and 2 to 12 m/s, otherwise move to a table.

| Pedal | Level road, m/s2 | Hill, m/s2 |
|---|---|---|
| 0.2 | 0.82 to 0.86 | 1.27 to 1.40 |
| 0.4 | 1.62 to 1.66 | 2.02 to 2.11 |
| 0.6 | 2.42 to 2.47 | 2.80 to 2.88 |
| 0.8 | 3.23 to 3.27 | 3.60 to 3.62 |
| 1.0 | 4.03 to 4.08 | 4.39 to 4.41 |

The level road gives decel = 0.03 + 4.02 × pedal with an RMS error of 0.02 m/s2, the same at every speed from 0.5 to 12 m/s, and 4.05 m/s2 at full pedal. The hill gives 0.54 + 3.84 × pedal, which is close to the old map. The difference between the two is gravity: at 4 to 6 percent it adds 0.4 to 0.6 m/s2, which was most of the old offset. The deceleration reaches 63 percent of its final value 0.05 to 0.15 s after the pedal, inside the 0.2 s delay the controller already allows. A straight line is plenty, so the controller keeps it.

On level road the old map asked for too little pedal. Wanting 3.3 m/s2, it set the pedal to 0.69 and got about 2.8. It also believed 4.5 m/s2 was available when 4.05 is, so it waited longer than it should have before braking fully.

## The change

The controller gets brake_offset_mps2 = 0.03, brake_gain_mps2 = 4.02 and max_decel_mps2 = 4.05. The offline tools (`scripts/ideal_brake.py` and `scripts/controller_sim.py`) use the same level road map. Nothing else changes.

## Moving the baseline

The 30-run baseline becomes the level road copies of the ten earlier scenes. Nine already exist. The moving lead needs more road than the 120 m straight has when it starts 80 m behind, so its level copy starts 50 m behind, about 6 s to collision at 50 against 20 km/h, and runs for 9 s, which keeps both cars on the straight. The hill scenes stay defined, as a set called hill, so the old numbers can be reproduced, but they are no longer judged.

## Rules, written before any run with the new map

The early braking limits keep their definition: 0.5 s of closing above the first brake of the controller with perfect measurements (`scripts/ideal_brake.py`). That point moves earlier with the new map, so the limits are recomputed from it before the runs, and both old and new values are listed.

The 30-run level baseline, seeds 0 to 29, must meet every mark in `config/regression.yaml`: at least 90 percent avoided for the stationary, moving and gently braking leads with no braking beyond the early limit, a median impact of at most 27 km/h and a 95th percentile of at most 31 km/h for the hard braking lead, and no braking at all in the three quiet scenes. No recording may show the brake let go while the car rolls toward a stopped car.

What I expect, written down so a surprise shows: the first brake comes a few metres earlier, because the controller now knows the car is weaker. Partial braking follows the demand more closely, so the stationary runs stop with somewhat more room, and the hard braking lead hits a little slower than the 24.3 km/h median measured on level road with the old map. Seeds 0 to 19 of the nine existing level scenes were run with the old map after the release fix, so those seeds give a direct comparison.

The coverage set is run once more with ten seeds per scene, for information. The map changes every braking scene, and any scene that passes two or more fewer runs than before gets looked at in the recordings.

## How it came out

Added after the runs. All 430 runs were valid, and the level baseline does not pass: one mark is missed.

The first batch did not test the change. The controller node reads its settings from `config/aeb_params.yaml`, and that file still said 4.5 m/s2, so it overrode the new default and those runs used the new pedal map with the old limit. A new test now fails if any value in that file differs from the controller's default. I kept that batch, because it shows what the pedal map does on its own, and ran everything again with both parts of the change.

Seeds 0 to 19, in three steps: the old map, the new pedal map with the old limit, and the full change.

| Scene | First brake, mean | Stopping room, mean | Impact, median |
|---|---|---|---|
| CCRs_20_flat | 8.7, 8.6, 9.3 m | 4.55, 4.56, 4.43 m | none |
| CCRs_30_flat | 15.1, 15.1, 16.2 m | 3.22, 3.29, 3.53 m | none |
| CCRs_40_flat | 24.2, 24.2, 26.8 m | 3.10, 3.18, 3.21 m | none |
| CCRs_50_flat | 34.5, 34.7, 38.6 m | 3.30, 3.29, 3.43 m | none |
| CCRb_50_d2_flat | 25.2, 25.5, 27.0 m | 3.71, 3.38, 3.40 m | none |
| CCRb_50_d6_flat | 10.4, 10.3, 10.3 m | contact | 24.8, 25.5, 25.1 km/h |

The pedal map alone changed almost nothing, because the limit decides when braking starts. The full change brakes 1 to 4 m earlier and stops with a little more room, as expected. The hard braking lead did not hit slower. Its first brake did not move, since there the car is only seen late, so that prediction was wrong.

On all 30 seeds, every stationary, moving and gently braking lead run avoided contact, the hard braking lead hit at a median of 24.7 km/h with a 95th percentile of 27.4 km/h, and the quiet scenes never braked. The moving lead stayed on the straight (0.0 percent grade, under 0.06 m of drift). The only releases in the recordings are the 30 moving lead runs letting go after matching the lead's speed, which is what the release rule allows.

The miss is CCRb_50_d2_flat seed 10, which braked at 33.3 m against a 32.5 m limit. It belongs to a wider pattern. The lower limit lowers every braking threshold by 10 percent, and short range jumps that used to stay under the old threshold now cross the new one. In 18 of 90 runs of CCRs_40, CCRs_50 and CCRb_50_d2 the car braked earlier than the controller would with perfect measurements, against none in the old map and pedal map only runs. There are two kinds of jump. When a stopped car is first seen, its range bounces by several metres for about half a second (CCRs_50 seed 1 read 61.9, 58.3, 61.7, 56.8 and 52.5 m within 0.45 s, which raised the closing speed to its cap and braked at 48 m). While the gently braking lead is being tracked, its range can drop by about a metre in one frame (seed 10 went from 34.2 to 33.0 m while the true gap moved smoothly). Both are the tracker weakness already found in the moving lead scene on the hill, and the right fix is there, not in the brake limit or the early braking limit.

The coverage set passed exactly as many runs per scene as in the release fix round.
