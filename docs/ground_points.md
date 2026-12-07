# Road returns in the fused range

## The problem

With the refitted brake map, the level baseline missed one mark: a gently braking lead run braked at 33.3 m against a 32.5 m limit, and 18 of 90 runs of CCRs_40, CCRs_50 and CCRb_50_d2 braked earlier than the controller would with perfect measurements ([brake_map.md](brake_map.md)). I first took this for a tracker weakness, but the tracker was fed bad ranges. Fusion takes the nearest LiDAR return inside the camera box, and every bad reading sits 1.65 to 1.81 m below the LiDAR, which is mounted 1.8 m up, so at road level. The good readings off a car's rear sit about 0.8 m above the road.

There are two kinds. A ring of returns from the road keeps a fixed distance from the ego car, so once the box reaches down to the road, that ring can be the nearest point: CCRb_50_d2_flat seed 10 read 33.0 m for five frames while the true gap closed from 34.0 to 33.1 m. And when a stopped car is first seen at 55 to 65 m, only the lowest LiDAR rings reach it, some of them pass under the rear bumper, and the range comes back 2 to 7 m too long, from the road or the underside of the car further on. CCRs_50_flat seed 1 read 61.9, 58.3, 61.7, 56.8 and 52.5 m within half a second. Over all 300 level baseline recordings, 21 to 32 percent of the stopped car detections in the first 0.6 s after first sight were more than 1 m from the true gap. Either kind makes the closing speed look too high, and with the new 4.05 m/s2 limit the braking threshold is 10 percent lower, so these bumps now cross it.

## What others do

Fusion pipelines that take LiDAR points from a camera box remove the ground first. Ford's [camera LiDAR fusion patent](https://patents.justia.com/patent/12050273) prunes points by minimum and maximum height before using them, a [CARLA and ROS 2 perception stack](https://arxiv.org/pdf/2511.11310v1) masks points below a height threshold, and an [arXiv paper on LiDAR, camera and map fusion](https://arxiv.org/html/2410.22314v1) fits the ground plane per grid cell and removes it before frustum association. On the tracking side, Autoware's [multi object tracker](https://autowarefoundation.github.io/autoware_universe/main/perception/autoware_multi_object_tracker) counts a track as confident after 3 measurements by default. Ours already needs 5 samples over 0.2 s, so the tracker stays as it is.

## The change

Fusion ignores LiDAR points lower than 0.2 m above the road, which for this mount is z below -1.6 m in the LiDAR frame. A fixed height is enough on the level road the baseline now uses. On a slope, or while the ego car pitches under braking, the road ahead sits higher in the LiDAR frame and some returns will pass the cut. That is no worse than today, and a fitted ground plane is the next step if it matters. Nothing else changes.

I chose the height by recording CCRb_50_d2_flat seed 10 and CCRs_50_flat seed 1 again with their point clouds and replaying fusion on them offline. Both early brakes came back, at 33.1 and 46.8 m. Without the cut each had 3 readings more than 0.5 m off the run's typical error. With a cut at 0.1, 0.2 or 0.3 m above the road neither had any. The cost is that the stopped car is first measured at 53 m instead of 65 m, still about a second before a perfectly measured controller would brake. I took 0.2 m to leave room for road and suspension noise.

## Rules, written before any run with the change

Unit tests: a road point nearer than the car inside the box is ignored, and a box with only road points gives no range.

The 30-run level baseline, seeds 0 to 29, must meet every mark in `config/regression.yaml`, with no recording showing the brake let go while the car rolls toward a stopped car. In CCRs_40, CCRs_50 and CCRb_50_d2 together, at most 2 of 90 runs may brake earlier than the controller with perfect measurements (`scripts/ideal_brake.py`), against 18 now. In every baseline scene, fewer than 2 percent of detections in the first 0.6 s after first sight may be more than 1 m from the true gap.

What I expect: the first brake in the stationary scenes stays about where it is now on average but with a much smaller spread, since the early outliers go away. The stopping room stays at least 3 m. The hard braking lead is barely affected, because it is close and its returns come from well above the road.

The coverage set runs once more with ten seeds per scene, for information. Pedestrians and cars may be first measured a little later, so any scene that passes two or more fewer runs than with the refitted map gets looked at in the recordings.

## How it came out

Added after the runs. All 430 runs were valid. Both new unit tests pass, and so do all 99 tests.

The 30-run level baseline meets every mark in `config/regression.yaml`. Every stationary, moving and gently braking lead run stopped at least 3.0 m short, the hard braking lead hit at a median of 24.8 km/h with a 95th percentile of 28.2 km/h, and the quiet scenes never braked. The gently braking lead now brakes at most at 28.3 m, against the 32.5 m limit that it broke before. The only releases in the recordings are the moving lead letting go after matching the lead's speed, and two hard braking lead runs after the collision, when the simulation had already stopped.

The range errors are gone. In the first 0.6 s after first sight, 0.4 to 1.5 percent of detections in the stationary scenes are more than 1 m from the true gap, against 21 to 32 percent before, and none of the other scenes have any.

The early braking rule is not met. 5 of 90 runs braked earlier than the controller with perfect measurements, against 18 before and at most 2 allowed, all of them CCRs_50_flat, at 42.7 to 46.6 m against an ideal of at most 42.5 m. The worst is a time to collision of 3.31 s, inside the 3.5 s limit. The ranges in those runs are now right, so the cause is the tracker. In seed 9 the car was first measured at 53.9 and 53.2 m, 0.3 m long, then lost for 0.25 s, then measured within 0.05 m. The tracker fits a straight line as soon as it has 5 samples over 0.2 s, and over that short span the 0.3 m step reads as 1 m/s of extra closing speed. That is exactly the excess the controller accepts above the ego speed, and at 48 m it is enough to cross the braking threshold.

As expected, the first brake in the stationary scenes kept its average (CCRs_50 37.7 m against 38.6 m, CCRs_40 26.4 m against 26.8 m) and its spread shrank, most clearly in CCRs_40 (24.7 to 27.7 m against 23.5 to 32.0 m). The stopping room stayed above 3.1 m.

In the coverage set no scene lost two or more runs. The near cut-in went from 1 pass to 0, the parked car on a 40 km/h curve from 5 to 7. The crossing pedestrian at 60 km/h is now first braked for 1.1 m later, 11.8 m against 12.9 m, because the lowest returns from a far pedestrian are now ignored, and its median impact rose from 47.3 to 47.9 km/h. It failed before and still fails.

The tracker side of this was fixed afterwards, see [young_track.md](young_track.md).
