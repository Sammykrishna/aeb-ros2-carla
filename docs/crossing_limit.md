# Seeing a crossing child beyond 30 m

## The problem

[fusion_child.md](fusion_child.md) showed that at 60 km/h the brake starts at 30 m in every run, because the crossing prediction ignores anything further away, and that 8 of 10 of those runs hit the child. With the limit at 40 m the same objects would brake at about 37 m. But then 3 of 120 quiet recordings get a false crossing. In all three it is a parked car about 3.2 m to the side. Its measured sideways position jumps by about 0.25 m, since a few LiDAR points land on a different part of the car each frame, and a line through a third of a second of that can show 0.6 m/s toward the lane.

## What others do

[Autoware's tracker](https://autowarefoundation.github.io/autoware_universe/main/perception/autoware_multi_object_tracker) calls an object static below a speed threshold. A [study of static objects in Autoware](https://arxiv.org/html/2606.09350v1) reports that with reasonable thresholds still objects are often taken for moving ones. Work on [pedestrian emergency braking](https://publications.tno.nl/publication/34645967/oF2Btqbt/Tolksdorf-2026-Enhancing.pdf) argues for decisions that carry the uncertainty of the pedestrian's state. A plain higher speed threshold would also cost the child, who only walks at 1.4 m/s.

## The change

The line fit that gives the sideways speed also gives its standard error, from the scatter of the points around the line, the number of points and the time they span. Between 30 and 40 m an object counts as crossing only if its sideways speed is at least `k` standard errors. The scatter is taken as at least 0.1 m, so three points that happen to line up do not look certain. Inside 30 m nothing changes. An object that is not moving sideways is left to the lead tracker, as today.

40 m, because perfect range brakes at 36 to 37 m at 60 km/h and the replay gained almost nothing beyond 40.

## Rules, written before any replay or run with the change

**Choosing k**, from 2, 3, 4, 5 and 6. The quiet recordings are the 120 of the earlier calibration, 60 with the parked car beside a bend or an empty bend, and the quiet scenes of `bags_lidar` with the LiDAR clusters. Even seeds choose, odd seeds check. I take the smallest k for which it and every larger k have no crossing between 30 and 40 m in any even quiet recording, and then add one step for safety. The odd recordings must then have none either. On the child at 60 km/h in `bags_fb2` the median first brake must be at 34 m or more. If either fails I stop and report it.

**Closed loop**, seeds 30 to 39, which nothing has seen, ten runs each:

- Child at 60 km/h: at most 3 of 10 hit, none above 24 km/h, which is today's worst.
- Child at 20, 30 and 40 km/h: no impact.
- Quiet scenes, no brake command: standing pedestrian, between parked cars, faster merging car, empty road, next lane, following car, empty and occupied bends. `FP_curve_left` already brakes falsely about once in ten. If it does so here I run the same seeds with the old limit, and the new one may not be worse.
- The far cut-in, the stopped car and the gently braking lead at 50 km/h, and the two stopped cars in bends meet their marks in `config/regression.yaml`.

**The first try failed this rule, and what I changed, written before looking at the odd recordings.** On the 104 even recordings a far crossing was left in 2 of them at k = 5, and k = 6 cost the child all of the gain. Both were the barrier beside the road, 5 m to the right, seen by the LiDAR clusters. The hits slide along it as the car drives, so it reads as one object that drifts inward at 1 m/s with a small error. But it also seems to close at only 7 m/s while the car drives 14. Something that crosses the road does not run along with the car, so it closes at about the car's own speed. Between 30 and 40 m an object now also has to close at no less than the car's speed minus 2 m/s. A walker at 5 km/h cannot differ by more than 1.4 m/s in any direction, so the 2 is not fitted to the recordings.

I also lower the smallest scatter from 0.1 to 0.05 m, because 0.1 delayed the child and not the parked cars, whose own scatter is larger. This one was chosen on the even recordings. With both, the strongest still object on them reaches 3.3 standard errors. The rule for k is unchanged: 4 is the smallest that passes, and one step for safety makes it 5. The checks on the odd recordings and the child, and the closed loop, stand as written.

## Offline result

From `scripts/crossing_limit_replay.py`, quiet recordings with a crossing between 30 and 40 m, and the child's median first brake over ten runs at 60 km/h:

| k | 2 | 3 | 4 | 5 | 6 |
|---|---|---|---|---|---|
| Even quiet recordings, of 104 | 4 | 2 | 0 | 0 | 0 |
| Odd quiet recordings, of 97 | 3 | 1 | 0 | 0 | 0 |
| Child at 60 km/h | 36.7 m | 36.7 m | 36.7 m | 36.3 m | 35.0 m |

k = 5 passes both offline checks. The child is braked for at 36.3 m, against 29.9 m today and 36.9 m with perfect range. The ten child recordings are not independent evidence for the amendment, because I looked at five of them when I made it. The odd quiet recordings are. Most of the quiet recordings are older than the LiDAR clusters, and only those of `bags_lidar` include them.

## Closed loop, first run

170 runs, seeds 30 to 39. Every rule is met but one.

| Scene | Rule | Result |
|---|---|---|
| Child at 60 km/h | at most 3 of 10 hit, none above 24 km/h | 2 of 10 hit, 20 and 21 km/h |
| Child at 20, 30 and 40 km/h | no impact | none in 30 |
| Far cut-in, stopped car, gently braking lead, stopped cars in two bends | marks met | 50 of 50 |
| Quiet scenes | no brake command | **1 false brake in 80 runs**, between parked cars, seed 32, at 26 m |

The false brake is not from the new limit. Replaying the recording with the old limit gives the same brake at the same place. The camera missed the parked car on the left for a few frames, a LiDAR hit on its flank took over its track 1 m closer to the lane, and the jump read as 0.9 m/s toward the path. Then the track had no more hits and was extrapolated for up to 0.6 s, into the path. This weakness came with the LiDAR clusters and was there before this change.

## Second change, rules written before the replay

The false speed was 3.4 times its own error, so the check that I use beyond 30 m would have thrown it out. I apply it at every range: a sideways speed below `k` standard errors counts as zero, like one below 0.5 m/s does today. The closing speed check stays beyond 30 m only, because a car that cuts in does run along with the car.

Replayed on the recordings of this run (`bags_limit`) and of `bags_fb2`, k = 5 is taken if the median first brake moves by at most 0.5 m in every child and cut-in scene, no single run brakes more than 2 m later, and the recorded false brake is gone with no new one in the 80 quiet runs. If 5 fails I try 4 with the same rule, and if that fails too I stop.

Then the closed loop again, on seeds 40 to 49, with the rules from above for the same 17 scenes. The near cut-in is added and may not hit in any run, as in its last two sets of ten.

**It fails, and I take it out again.** Both settings silence the false brake and move no median by more than 0.4 m, but one child run at 60 km/h (`bags_fb2`, seed 26) brakes 8.6 m later. That child gave four LiDAR hits in half a second, and its sideways speed is 3.3 times its error. The parked car's false speed is 3.4 times. No threshold on this number can tell the two apart.

## Third try, rules written before the replay

The fault is earlier, in the tracker. It joined a hit at 35.9 m to a car that had to be at about 33.7 m by then, because it compares a new point with the last place the object was seen, and accepts anything within 2.5 m. The usual way is to compare with where the object should be now. Once a track has enough hits to give a speed, a new point has to lie within 1.5 m of the predicted position. A younger track keeps the old rule. 1.5 m is about three times the sideways jumps of 0.5 m seen on parked cars, and I try no other value.

The rule for taking it is the one above, word for word, against the version of the first closed loop, and the closed loop on seeds 40 to 49 after it is the same. If this fails too, the false brake stays, is reported as known, and the 40 m limit is judged on its own.

**Replay result, from `scripts/track_gate_replay.py`: a miss as the rule is written.** The false brake is gone, none of the 101 quiet recordings brakes, and no median moves later. But one run (`bags_fb2`, child at 40 km/h, seed 23) brakes at 23.3 m and not at 26.3 m, 3 m later where I allowed 2. Perfect range brakes at 23.3 m in that run too, so the old tracker braked early on a wrong speed, and the new one is right. The rule compared with the old version and could not see that.

I do not count that as a pass. I depart from the rule in one thing: I still run the closed loop on seeds 40 to 49, unchanged, as evidence that had no part in any of this. Whether the tracker change stays is decided with both results on the table.

## Closed loop, second run

180 runs, seeds 40 to 49, with the 40 m limit and the new tracker gate.

| Scene | Rule | Result |
|---|---|---|
| Quiet scenes | no brake command | none in 80 |
| Child at 20, 30 and 40 km/h | no impact | none in 30 |
| Far and near cut-in, stopped car, gently braking lead, stopped cars in two bends | marks met, near cut-in never hit | 60 of 60 |
| Child at 60 km/h | at most 3 of 10 hit, none above 24 km/h | **5 of 10 hit, worst 29.5 km/h. Missed** |

Every mark in `config/regression.yaml` is met, but my own stricter one for 60 km/h is not. The tracker gate is not the reason. Replaying the ten recordings with the old tracker gives the same first brake in every one. In the five runs that hit, the child had too few LiDAR hits between 40 and 30 m to be confirmed as crossing, in the worst one 3 of 24 frames had an object, and the brake came at 26 to 30 m, where the old limit would have put it. In none of the 20 runs did the new limit brake later than the old one.

Over both sets, 7 of 20 runs hit. With the 30 m limit it was 8 of 10, on seeds 20 to 29. The first set looked better than it was, which is what ten runs can do.

## What is left

In four of those five runs the camera saw the child in 14 or 15 of the 24 frames between 48 and 28 m, and there was no LiDAR point to give it a range. So [fusion_child.md](fusion_child.md) is right only for a controller that stops looking at 30 m. With the limit at 40 m, a range from the camera box is worth testing again, at 60 km/h and beyond 30 m only. It did harm at 30 km/h.
