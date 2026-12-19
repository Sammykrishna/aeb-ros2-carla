# A LiDAR only path for when the camera misses

## The problem

[detector_recall.md](detector_recall.md) measured it. The camera box is missing at the range where braking has to start: for the child beyond about 20 to 25 m at every speed, and for the car at 50 km/h beyond about 45 m in clear weather and 20 to 30 m in fog, night, rain and low sun. Everything after the box depends on it, since fusion only looks for LiDAR points inside a box. A raw point cloud probe on recorded child runs added a second loss: at 20 to 30 m the child returns about one point per frame above the road, at least one in 52 to 86 percent of frames and two or more in only 14 to 24 percent, and fusion needs two.

## What others do

Nothing I found describes exactly this, so I take the pieces. [Perception Simplex](https://arxiv.org/pdf/2209.01710) runs a plain geometric LiDAR channel, ground removal and clustering, next to a neural camera detector, to catch the detector's missed obstacles, and its [companion analysis](https://arxiv.org/pdf/2208.14403) argues that geometry is easier to verify than a network and bounds what such a channel can detect. [LCF3D](https://arxiv.org/abs/2601.09812) matches LiDAR detections against camera boxes, drops the LiDAR ones with no camera match as false positives and treats camera boxes with no LiDAR match as LiDAR misses, which is the opposite use of the same association. A [CARLA study with an AEB override](https://www.mdpi.com/2076-3417/16/13/6722) reports 8.6 percent unnecessary braking for a LiDAR only baseline against 1.7 percent for camera plus LiDAR fusion. So the lesson is that a LiDAR only path must be conservative, because raw LiDAR clusters include everything that is not a road user.

## The design

A new node, `lidar_clusters`, in the fusion package. It reads only the point cloud and the ego speed and yaw rate, so it keeps working when the camera or the detector does not.

1. **Ground.** A plane fitted to the points each frame, by trimmed least squares over the points near the road, as a height and a slope along the car. Points between 0.25 m and 2.2 m above it are objects. The lower limit drops the road and kerbs, the upper limit drops gantries and bridges the car passes under.
2. **Pooling frames.** The object points of the last 6 frames, 0.3 s, moved into the current frame with the ego speed and yaw rate. A child returns about one point a frame at 25 m, so a single frame cannot show it, and a pool of six can.
3. **Clusters.** An occupancy grid of the pooled points with 0.3 m cells, joined by OpenCV connected components. A cluster counts if it has at least 3 points from at least 2 different frames and is at most 4 m wide. Its position is the nearest point's range and the median lateral position of the points within 0.5 m of it, as in the camera fusion.
4. **Merging.** The controller takes the clusters that sit within 2 m in range and 1.5 m sideways of a camera fused object off the list, as the camera object is the same thing and has a class. The rest are objects for the same selection as before: the path predicted from the yaw rate, the crossing prediction and the tracker. If no camera object arrives for 0.15 s, the clusters go through on their own.

I change nothing in the braking logic.

## Rules, written before any run

I develop the thresholds on seeds 0 and 1 of the recordings in `bags_lidar` and judge on the other seeds (2 and 3 for the child, 2 for the rest). After that the closed loop uses seeds 10 to 19, which nothing has seen. The thresholds I allow myself to tune are the pooled frames, the minimum points, the height limits and the cell size, and I list every change in this document.

Offline, per 5 m bin of true gap, with a hit being a cluster within 1.5 m in range and 1 m sideways of the true position:

- Car at 50 km/h, clear: at least 90 percent of frames with a cluster in the bins 35 to 45 m.
- Child at 30 km/h: at least 90 percent in 15 to 25 m, the stretch the camera plus fusion has at 60 and 26 percent. If this fails I report what it reaches. It is where I expect the sparsest returns.
- Quiet scenes, the standing pedestrian beside the path, driving between parked cars, the next lane, the empty bend and the empty road at night, all recorded seeds: no cluster inside the path corridor in any frame. These scenes have nothing on the path by design. The following car and the cut-ins have something on the path and are judged in the closed loop.

Closed loop, seeds 10 to 19:

- Every mark that is met today stays met: the standing and moving cars, the bends, the child at 20, 30 and 40 km/h.
- Quiet scenes, 10 seeds each, no brake command: the standing pedestrian, between parked cars, the faster car, the next lane on straight and bend, the empty road and the following car, plus the empty road in fog, night, rain and low sun.
- The car at 50 km/h in fog and at night, 10 seeds each: no impact above 25 km/h, which today fails in fog in all runs and in 2 of 10 at night.
- The child at 40 km/h: no more hits than today's 4 of 20, and the worst impact no higher than 21 km/h.

Any one quiet-scene brake command in the closed loop counts as a failure of the fallback and I stop to find the cause.

## What this cannot show

The simulated LiDAR has no fog or rain loss, so the weather results flatter it. A real LiDAR loses range in both and returns fewer points from wet surfaces. It also sees the world exactly in the simulator: no dirt on the window, no other LiDARs, a flat Town04 road. A passing result is evidence that the design works on the simulator's idea of LiDAR, not that it is safe on a road.

## Settings, chosen on seeds 0 and 1

The first replay with a pool of 6 frames, at least 3 points from at least 2 frames, gave the car a cluster in every frame out to 50 m and the quiet scenes no in-path frame, but the child at 30 km/h only 0.72 in 20 to 25 m, under the 0.9 of the rule. I swept the pool (6, 8, 10 frames), the minimum points (2, 3) and the minimum frames (2, 3) on seeds 0 and 1, with the cell fixed at 0.3 m. The quiet scenes had no in-path frame under any setting, so they did not choose. Seven of the twelve settings gave the child at least 0.9 in both 15 to 20 and 20 to 25 m. Taking the most conservative of those, which is the largest minimum points, then frames, then the shortest pool, gives a pool of 8 frames (0.4 s), at least 3 points and at least 3 different frames. The child then reaches 0.96 and 1.00 in the two bins, 0.52 in 25 to 30 m, and the child at 40 km/h 1.00 out to 30 m. The less conservative settings reached further, a pool of 10 with 2 points gave 0.92 in 25 to 30 m, and I did not take them because the quiet scenes are only five scenes and the point of the fallback is that it stays quiet.

## First closed loop run, and the failure it found

On seeds 10 to 19 the first version passed almost everything: the quiet scenes never braked in 80 runs and 40 weather runs, the car in fog went from 1 of 10 passes to 10 of 10 and at night from 8 to 10, and the child at 40 km/h from 3 hits of 10 to none. It broke one mark: the braking lead at 50 km/h (CCRb_50_d2_flat) braked at 38.4 m in seed 10, against a limit of 32.5 m, and no earlier run of that seed or of the other 169 runs of the scene braked later than 33.3 m. It reproduced exactly when I reran it with the clouds recorded, and with the fallback off the same seed braked at 26.4 m.

The cause was in the recorded clouds. At 38 m the lead car is hit by a single LiDAR ring, 0 to 4 points a frame, and in four frames it had 0 to 2. The pool bridged the gap with older frames, and a cluster's range came from the newest frame that had a point in it. Those old points are moved with the car's own motion but not the target's, so for a lead that drives at the car's speed they read as an object closing at 14 m/s: the cluster range went from 38.5 to 35.0 m in 5 frames while the true gap did not change, and the controller warned and braked. I had written that limitation into a comment and relied on it anyway.

The fix is that older frames can say something is there but not where. A cluster is reported only if it has points in the current frame, and its position comes from those. The ghost is gone from that recording: no in-lane cluster is ever more than 1.5 m nearer than the lead, and the cluster is missing for three frames at 38 m instead.

This cost the child its per frame recall. In 15 to 25 m at 30 km/h it is now 0.84 and 0.52 on seeds 0 and 1 and 0.69 and 0.76 on seeds 2 and 3, so the offline child rule of 0.9 fails as written. I swept the pool, the minimum points and the frames again on seeds 0 and 1 and no setting reaches 0.9 in 20 to 25 m, the best is 0.52, because one ring hits the child and not every frame has a point. I keep the settings and the rule as written, report it as failed, and let the closed loop say what the controller does with a sparser stream: its trackers accept gaps of up to 0.6 s. The car rule holds, with a cluster in every frame from 10 to 50 m on both sets of seeds, and the quiet scenes still have no in-path frame.

The closed loop is rerun with the fixed version, on seeds 20 to 29 that nothing has seen, and on seeds 10 to 19 of the scene that failed.

## How it came out

The settings are the ones above, fixed before the second run: a pool of 8 frames, at least 3 points from at least 3 frames, a cell of 0.3 m, and a position from the current frame only. The evidence for this final version is closed loop seeds 20 to 29, which nothing had seen, plus seeds 10 to 19 of the braking lead that had failed. The first version's results on seeds 10 to 19 are listed beside them for reference, and are marked.

| Scene | Rule | Final version, seeds 20 to 29 | First version, seeds 10 to 19 |
|---|---|---|---|
| Car in fog at 50 km/h | no impact above 25 km/h | 10 of 10 pass, no impact. Fallback off, same seeds: 0 of 10, worst 29 km/h | 10 of 10. Off: 1 of 10 |
| Car at night at 50 km/h | no impact above 25 km/h | 10 of 10 pass. Off: 8 of 10, worst 23 km/h | 10 of 10. Off: 8 of 10 |
| Child at 30 km/h in fog and at night | not a rule | 10 of 10 pass in both, closest 5.4 m | the same, closest 5.4 and 4.9 m against 3.8 and 2.9 m with the fallback off |
| Child at 20, 30 and 40 km/h | 0, 0 and at most 25 km/h | no impact in 30 of 30 runs | no impact in 30 of 30. Before the fallback, 40 km/h hit in 3 of 10, worst 21 km/h |
| Child at 60 km/h | mark of 45 km/h | 8 of 10 touch, worst impact 24 km/h | 9 of 10 touch, worst 38 km/h. Before the fallback all 10, worst 51 km/h |
| Stopped car, moving car, braking at 2 m/s2, two bends | stay met | all met, 10 of 10 each, and the braking lead rerun on seeds 10 to 19 is all within its limit too | all met except one early brake of the braking lead, seed 10, at 38.4 m |
| Hard braking lead | judged on mitigation | worst impact 27 km/h, as before | the same |
| Quiet scenes: standing pedestrian, between parked cars, faster car, next lane, following car, empty road, empty bends | no brake command | one false brake in 80 runs, see below | none in 80 runs |
| Empty road in fog, night, rain and low sun | no brake command | none in 40 runs | none in 40 runs |
| Close cut-in | not a rule | avoided in 10 of 10 | avoided in 10 of 10 |

The first brake on the stopped car at 50 km/h is at 44 m, where it was at 37 m, since the LiDAR sees the car at 70 m before the camera box is steady. That is where a perfectly measured controller brakes, and it stays inside the early brake mark of 3.5 s.

Rules that failed, as written:

- **The child at 30 km/h, offline.** The per frame rule of 0.9 in 15 to 25 m fails with the corrected version (0.64 to 0.76 over the two bins on the four recorded seeds). The closed loop, 30 of 30 runs without an impact at 20, 30 and 40 km/h, does not show it hurting, so the rule measured the wrong thing for a controller whose trackers accept gaps, and I report that and do not call it passed. The offline numbers are in `benchmarks/lidar_cluster_recall.csv` and the chart.
- **No brake in any quiet scene.** `FP_curve_left` had one false brake in 20 runs with the fallback on, in seed 27 of the final version's run, a full brake at 14.8 m from the parked car in the next lane. It did not reproduce in five reruns of that seed. With the fallback off, the same ten seeds also had one false brake, in seed 23. So the bend selection, whose thin margin the path selection document already described, fails about once in ten on fresh seeds with or without the fallback. I cannot rule the fallback out for the one run, as I did not record it. None of the other 79 runs of those scenes in the final version, and none of the 40 empty road runs in weather, braked.

Two findings that were not asked for. The close cut-in, hit in all 10 runs by the original controller and avoided after the pedestrian change, stays avoided. And the first brake on a stopped car at 50 km/h moves from 37 to 44 m, since the LiDAR sees the car at 70 m before the camera box is steady, so the car now brakes as early as the best possible controller, which stays inside the early brake mark of 3.5 s.

![Share of frames with the object, per true gap, for the camera box, the old fused object and the LiDAR clusters](media/detector_recall.png)

What this still does not show. The simulator's LiDAR does not lose range in fog or rain, so the fog and night results are the best case for this design, not an estimate of what a real LiDAR would give. The scenes have one road user and a flat Town04 road with nothing else standing in the lane, so what a LiDAR only path does with guardrail ends, signs on the verge, rubble or a dense urban scene is not tested, and the 8.6 percent unnecessary braking another study found for a LiDAR only baseline is a warning that I have not been tested against. Clusters have no class, so a plastic bag in the lane of the same size as a child would count. The ground fit only handles a slope along the road, no banking.
