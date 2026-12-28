# Autonomous emergency braking on ROS 2 and CARLA

This is an emergency braking system for a car, built from separate ROS 2 nodes and tested in the CARLA simulator with Euro NCAP style scenarios. A YOLO detector finds the car ahead in the camera image, a fusion node measures how far away it is using LiDAR, and a controller decides when to warn and when to brake. Every run can be recorded to a rosbag and checked afterwards.

I started from a CARLA project that worked as one big script and wanted to see what happens when it is split into proper ROS 2 pieces and held to honest measurements. The first working version looked fine in a demo and hid several real problems, and most of this README is about finding them. Everything runs on one laptop with an RTX 4050 (6 GB), Ubuntu 24.04, ROS 2 Jazzy and CARLA 0.9.16.

## See it run

Each clip is one real run (seed 0) on level road, recorded from a chase camera. The bar and text show the controller state and brake level, and the speed and gap come from the simulator. More detail on each clip is in [docs/visuals.md](docs/visuals.md).

<table>
<tr>
<td width="33%"><img src="docs/media/chase_CCRs_50_flat.gif" alt="Stopped car ahead at 50 km/h"><br>Stopped car at 50 km/h. First brake at 41 m, stops 3.2 m short.</td>
<td width="33%"><img src="docs/media/chase_CCRm_50_20_flat.gif" alt="Slower car ahead"><br>Slower lead at 20 km/h. The AEB matches its speed, then releases, keeping 3.1 m.</td>
<td width="33%"><img src="docs/media/chase_CCRb_50_d2_flat.gif" alt="Lead car braking gently"><br>Lead braking at 2 m/s2. First brake at 26 m, stops 3.4 m behind.</td>
</tr>
<tr>
<td><img src="docs/media/chase_CCRb_50_d6_flat.gif" alt="Lead car braking hard"><br>Lead braking at 6 m/s2 from 12 m. Not avoidable, hits at 29 km/h.</td>
<td><img src="docs/media/chase_PED_cross_20.gif" alt="Pedestrian crossing"><br>Child crossing at 20 km/h. Stops 0.35 m short. 30 and 40 km/h now work too, 60 does not.</td>
<td><img src="docs/media/chase_FP_adjacent_flat.gif" alt="Car in the next lane"><br>Stopped car in the next lane. The right answer is to do nothing.</td>
</tr>
</table>

On a bend the controller follows the path predicted from its yaw rate, so it brakes for the parked car in its lane and ignores the one in the next lane.

<table>
<tr>
<td width="50%"><img src="docs/media/chase_CURVE_stop_50.gif" alt="Parked car on a bend"><br>Parked car on a 50 km/h bend. First brake at 36 m, stops 3.2 m short.</td>
<td width="50%"><img src="docs/media/chase_FP_curve_left.gif" alt="Parked car in the next lane on a bend"><br>Parked car in the next lane on a bend. No brake.</td>
</tr>
</table>

## How it works

```mermaid
flowchart LR
    carla[CARLA 0.9.16] --> bridge[carla_scenario_node]
    bridge -->|camera| detector[yolo_detector]
    bridge -->|LiDAR| fusion[aeb_fusion]
    bridge -->|LiDAR| clusters[lidar_clusters]
    detector -->|2D boxes| fusion
    fusion -->|3D objects| controller[aeb_controller]
    clusters -->|LiDAR only objects| controller
    bridge -->|odometry| controller
    controller -->|brake command| bridge
```

`aeb_detector` runs YOLO11s at 960 px and publishes 2D boxes. `aeb_fusion` takes the nearest LiDAR return inside each box, ignoring points less than 0.2 m above the road, and publishes a 3D position. `lidar_clusters` is a second path that needs no camera. It fits the road plane, pools the last 8 frames of points between 0.25 and 2.2 m above it, moves them with the car's own motion, clusters them and reports a cluster only if it has points in the current frame. `aeb_controller` is a lifecycle node. It adds the clusters that no camera object explains to the objects it keeps, and goes on with the clusters alone if the camera stops. It keeps the objects within 1.5 m of the path predicted from the ego yaw rate and speed, tracks the range of the nearest over the last second, estimates the closing speed and decides what to do. `aeb_bringup` holds the launch file, the scenario definitions, the CARLA bridge, rosbag recording, the regression runner and the launch tests. Safety critical commands use reliable QoS, and the controller goes by message timestamps, not arrival time, because queueing jitter at 14 m/s looks like metres of range noise.

The controller uses no fixed time to collision thresholds. Every cycle it works out how hard the car would have to brake to stop before the target, allowing for a 0.2 s response delay and a 3 m margin, and divides that by the most the car can deliver, 4.05 m/s2 on level road. Below 30 percent of that it stays idle, from 30 it warns, from 65 it brakes with a pedal level that follows the demand, and from 90 percent held for 0.3 s it brakes fully. Braking states must hold briefly before they are entered, a braking lead only counts once its deceleration estimate is confirmed, and the brake level decays slowly as the demand falls. The brake releases when the threat has gone for a second, unless the car is still rolling toward a stopped object. The closing speed is capped at the ego speed plus 1 m/s, and at the ego speed itself for the first half second of a track.

## Results

Ten scenarios on level road, 30 seeds each. The seed nudges speeds by about 1 km/h, the gap by 5 percent, the target's offset by 20 cm, the lead's braking time by 0.2 s, and picks one of six car models. Seven are collision scenarios in the style of Euro NCAP car to car rear tests and three are checks that the AEB stays quiet. All 300 runs were valid.

| Scenario | Pass | Min gap, mean (range) | First brake, mean | Worst impact |
|---|---|---|---|---|
| Stationary target, 20 km/h | 30 of 30 | 4.6 m (3.8 to 5.2) | 9.2 m | none |
| Stationary target, 30 km/h | 30 of 30 | 3.6 m (3.2 to 5.4) | 16.1 m | none |
| Stationary target, 40 km/h | 30 of 30 | 3.2 m (3.2 to 3.3) | 26.5 m | none |
| Stationary target, 50 km/h | 30 of 30 | 3.4 m (3.2 to 4.8) | 36.7 m | none |
| Slow lead, 20 km/h | 30 of 30 | 3.3 m (3.0 to 4.0) | 16.0 m | none |
| Lead braking at 2 m/s2 | 30 of 30 | 3.4 m (3.3 to 4.6) | 26.7 m | none |
| Lead braking at 6 m/s2, 12 m gap | 0 of 30 | collision | 10.4 m | 34 km/h |
| Empty road, car in the next lane, close following | 90 of 90 | no brake | none | none |

The hard braking lead cannot be avoided and is judged on mitigation, a median impact of at most 27 km/h and a 95th percentile of at most 31. It comes in at 24.7 and 27.4. The tests also fail if the car brakes too early: `scripts/ideal_brake.py` works out when a controller with perfect measurements would first brake, and the limit sits 0.5 s of closing beyond that. Every mark in `config/regression.yaml` is met. Thirty clean runs only show a pass rate of at least about 89 percent, so this is good evidence and not a guarantee. The full table is in [docs/regression_report.md](docs/regression_report.md). The 20 and 30 km/h rows and the quiet scenes were last run before the final tracker change, which can only lower the closing speed.

## What I found and fixed

**The detector was not the whole problem.** YOLOv8n at 640 px picked the car up at about 34 m. I benchmarked ten model and size combinations on recorded frames, and YOLO11s at 960 px sees the car from about 72 m for 7.7 ms a frame. The benchmark used three clips of one car on one map, so it is a guide and not a ranking.

![Detection range against inference time for ten detector configurations](docs/media/detector_tradeoff.png)

**Fusion was throwing detections away.** At 40 m a car is about 20 pixels wide, and fusion used the middle half of the box and demanded three LiDAR points. Replaying recorded data through seven variants showed that taking the full box and the nearest return fixed it, with a range in 98 percent of frames at 35 to 45 m, up from 8.

![Share of frames where fusion produced a range, before and after](docs/media/fusion_by_distance.png)

**The controller reacted to noise.** The estimate of the lead's braking had a standard deviation of 0.7 to 1.8 m/s2 when the truth was zero, so the car braked 16 m too early for a slow lead and kept the brake latched. Confirming the estimate, requiring braking states to hold, and letting the brake decay brought the slow lead to 3.2 m behind its target instead of 20.7.

**My simulator loop braked late.** The bridge called `spin_once` once per tick, which handles a single callback, so brake commands queued for 110 ms. It now spins until the tick is due. This was a bug in the test setup and made the controller look better in some scenes and worse in others.

**CARLA locked the wheels at low speed.** A braked car slowed normally down to 20 km/h and then stopped at close to 3 g, because PhysX locks a wheel whose spin would cross zero within one step. Giving the physics 16 sub steps per 50 ms tick removes it, as `scripts/brake_probe.py` shows, and full pedal stops from 50 km/h in 22.6 m instead of 19.0. [Others hit the same thing](docs/prior_work.md).

**The next lane scene was not in a lane.** It put the parked car on the shoulder, where it tumbled, so every earlier pass tested nothing. The harness now refuses a target outside a driving lane and marks a run invalid if the target moves more than half a metre. A scene counts only after a control run with brakes off shows that it does what its name says (`scripts/validate_scenes.py`).

**The road was a hill, and the brake map was wrong for level road.** Nine of ten scenes climbed 2.5 to 6 percent, which helped the brakes. On level road the car delivers 4.05 m/s2 at full pedal, not 4.4. I refitted the map to 0.03 + 4.02 times the pedal and lowered the limit to 4.05 ([brake_map.md](docs/brake_map.md)). The hill also hid a bug: the brake released while the car still crept toward a stopped car, and gravity used to finish the stop. In 4 of 60 level runs one touched the lead at 2 km/h. The controller now keeps braking while it rolls toward a stopped object ([release_fix.md](docs/release_fix.md)).

![Speed, gap and brake command before and after the release fix](docs/media/release_fix.png)

![Measured deceleration against pedal, with the old and new map](docs/media/brake_map.png)

**Road returns confused the range.** The lower limit made the controller more sensitive, and 18 of 90 runs of three scenes braked earlier than a controller with perfect measurements. The range comes from the nearest LiDAR point in the camera box, and when the box reached the road, a ring of road returns could be nearest or the only point, so 21 to 32 percent of detections in the first 0.6 s were more than 1 m off. Ignoring points under 0.2 m above the road brought that to 0.4 to 1.5 percent and the early brakes to 5 ([ground_points.md](docs/ground_points.md)).

![Range error and side view of LiDAR points in the camera box](docs/media/ground_points.png)

**A young track faked closing speed.** The five that remained were all the 50 km/h stopped car. The tracker fits a line through its first five samples, and a 0.3 m range step reads as 1 m/s of extra closing speed. The state machine now caps the closing speed at the ego speed for a track's first half second. In the closed loop, 0 of 90 runs brake early, every mark is still met, and nothing else moved. The parked car on a 40 km/h curve went from 7 to 5 passes of 10, but its recorded brake commands are identical tick for tick with and without the cap, so that is simulator variation ([young_track.md](docs/young_track.md)). Each of these changes had its pass rules written down before the runs.

![First brake gap per run for five configurations, with early brakes in orange](docs/media/first_brakes.png)

**On a bend the straight strip chose the wrong cars.** The controller used to look at objects within 1.5 m of a straight line ahead. On a 147 m bend a parked car in the lane is 8 to 13 m off that line when first seen, so the car braked too late, and a car in the next lane is swung into it, so it braked for that every time. The bridge now publishes the yaw rate, and the controller keeps the objects within 1.5 m of the arc predicted from yaw rate and speed. In the simulator both parked car scenes were avoided in 20 of 20 runs, against 5 of 10 and 0 of 10, and the next lane scenes never braked in 40 runs. The margin is thin. Replaying the recordings with the curvature 10 to 15 percent off brings false brakes or a missing brake, and the simulator's yaw rate is exact, so a real one needs more care ([path_selection.md](docs/path_selection.md)).

![A bend seen from above with the predicted path and the straight strip, and how the result changes with the curvature](docs/media/path_selection.png)

**Faster trackers were not worth it.** I screened a shorter window, a two window tracker, a change detector and a multiple model filter on 300 recordings. Only the current tracker never braked early, even with frames missing. The multiple model filter reacts far faster to a hard braking lead and is the most promising lead, but its noise model ignores range jumps of several metres at long range ([prior_work.md](docs/prior_work.md)).

## Does the middleware matter?

I swept Fast DDS (shared memory and UDP), Cyclone DDS and Zenoh against four QoS profiles, ten seeds each. On an idle machine nothing separated them, with 320 of 320 runs passing and a median latency of 19 to 20 ms. With 16 busy loops on every core, Fast DDS with best effort delivered only 25 to 35 percent of detections and often failed, Cyclone DDS and Zenoh delivered 96 to 98 percent, and reliable with a queue of 10 rescued Fast DDS. My original default was among the worst cells, so the default is now reliable with a queue of 10, at the cost that a best effort sensor driver can no longer connect. This sweep ran before the loop and physics fixes, I have not repeated it, and the cause (large fragmented images under best effort) is a guess I did not confirm.

![Share of detections delivered and runs without a collision under full CPU load](docs/media/sweep_load.png)

## Wider tests

I added pedestrians, cut-ins, curves and weather, with a [plan](docs/coverage_plan.md) written before the controller saw them, 10 runs each and 20 for the bends. The pedestrian limits follow UN R152.

| Scene | Pass mark | Result |
|---|---|---|
| Child crosses at 20 km/h | no impact | pass, 10 of 10 |
| Child crosses at 30 and 40 km/h | no impact at 30, up to 25 km/h at 40 | pass, 20 of 20 clean at 30, worst impact 21 km/h at 40 |
| Child crosses at 60 km/h | up to 45 km/h | pass, 13 of 20 avoided, worst impact 29.5 km/h |
| Car at 50 km/h in fog or at night | no impact above 25 km/h | pass, 10 of 10 each. Without the LiDAR path: 0 and 8 of 10 |
| Standing pedestrian beside the path, between parked cars, faster car merging, empty road in four weathers | never brakes | pass |
| Car cuts in at 4 s to collision | at least 90% avoided | pass, 10 of 10 |
| Car cuts in at 3 s to collision | no mark | avoided in 20 of 20 |
| Parked car on a bend, 40 km/h | no impact | pass, 20 of 20 |
| Parked car on a bend, 50 km/h | no impact above 25 km/h | pass, 20 of 20 avoided |
| Parked car in the next lane on a bend, either side | never brakes | one false brake in 40 runs with the LiDAR path, see below |

The bends went first, once the controller followed a predicted path instead of a straight strip. A crossing child is now judged by where they will be when the car arrives, which fixed 30 and 40 km/h and the close cut-in ([pedestrian_prediction.md](docs/pedestrian_prediction.md)). Then I measured the detector against the true range ([detector_recall.md](docs/detector_recall.md)) and found that the camera was a single point of failure: beyond about 25 m it loses the child, and in fog it loses the car beyond 25 m, and fusion only looks for LiDAR points inside a camera box. The LiDAR only path above ([lidar_fallback.md](docs/lidar_fallback.md)) took the car in fog from 0 of 10 passes to 10 of 10 and the 60 km/h child from a worst impact of 51 to 24 km/h.

![Share of frames with the object per true gap for the camera box, the old fused object and the LiDAR clusters](docs/media/detector_recall.png)

Two of its rules failed and I left them failed. My first version braked early on one braking lead run, because old LiDAR points moved with the car and not the target read as an object closing at 14 m/s. The fix was to take a cluster's position from the current frame only, which cost the child some per frame recall and fixed the run. The child still has a LiDAR point in only about half the frames at 20 to 25 m, so the offline recall rule of 0.9 fails, though the closed loop does not. And one parked car on a bend braked in 20 runs of that scene with the LiDAR path on, and one in 10 with it off, so the bend selection still fails about once in ten on fresh seeds. The simulator's LiDAR does not lose range in fog and rain, so these weather results are the best case. [coverage_report.md](docs/coverage_report.md) has the earlier run, from before these two changes.

At 60 km/h the controller itself was the limit, because it ignored crossing objects beyond 30 m. It now looks to 40 m, but out there an object has to move sideways clearly and close at about the car's own speed, which keeps out parked cars and roadside barriers. That took the hits from 8 of 10 runs to 7 of 20. The first run of it also caught a false brake between parked cars that was older than the change, and new points are now matched to where an object should be and not to where it was last seen. Both changes missed one of my own stricter rules, and the runs that still hit are those in which the child returns too few LiDAR points ([crossing_limit.md](docs/crossing_limit.md)). A sharper camera sees the child 10 m further, but it was up to 4 ms over my delay limit, so it stays an option that is off by default ([camera_resolution.md](docs/camera_resolution.md)).

The weather runs before the LiDAR path, on Epic quality and before the brake map refit, so the pattern and not the numbers counts: rain and low sun passed but saw the car later, night crashed in 2 of 10 runs, and in fog all 10 crashed. The empty road never produced a false brake ([weather_report.md](docs/weather_report.md)).

![Clear, rain, fog, low sun and night as the ego camera sees them](docs/media/weather_scenes.jpg)

## What is still not good

The hard braking lead still collides at about half speed. Counting from when the lead starts braking, the brake command follows at about 620 ms, while a controller handed the true speeds would command at 190 ms. A crash model says a brake reaching the car within 200 ms avoids two thirds of those runs and one after 400 ms avoids none, so more speed probably needs earlier cues than range alone, such as brake lights or radar velocity. The stationary runs stop 3 to 5 m short, partly by design. It is all simulation with one ego car and one map, 30 runs per scene leaves an interval of about 11 points, and I have not tried shadows or oncoming traffic. I have not rechecked my offline controller simulation since the physics fix, so it only screens options. A fixed cut at 0.2 m above the road assumes level ground, and a ground plane fit would be needed on a slope. The bend selection assumes a constant radius, uses the simulator's exact yaw rate and has not met a bend entry, and it tolerates only a few percent of error in the curvature.

## Running it

```bash
source /opt/ros/jazzy/setup.bash
cd ~/projects/aeb_ws
python3 -m venv --system-site-packages .venv
source .venv/bin/activate
pip install -r requirements.txt
pip install ~/CARLA_0.9.16/PythonAPI/carla/dist/carla-0.9.16-cp312-*.whl
python -m colcon build --symlink-install
source install/setup.bash
```

Build with `python -m colcon` so the entry points use the venv interpreter, since the system Python cannot import `carla`. Start CARLA at Low quality, because a 6 GB card is tight, then run scenarios.

```bash
~/CARLA_0.9.16/CarlaUE4.sh -quality-level=Low -RenderOffScreen -nosound &
scripts/run_scenarios.sh CCRs_50_flat CCRb_50_d6_flat FP_none_flat
```

`WATCH=1` adds a chase camera with a live label and works with a windowed CARLA (`-windowed -ResX=1280 -ResY=720`). `RECORD=1` writes a rosbag per run. Load Town04 before starting the pipeline, because switching maps with YOLO on the GPU crashed the card once, which the script does for you.

```bash
python -m aeb_bringup.regression --runs 30                              # level road baseline, writes docs/regression_report.md
python -m aeb_bringup.regression --set coverage --runs 10 --out regression_runs_cov --report docs/coverage_report.md
python -m aeb_bringup.regression --set weather --runs 10 --out regression_runs_weather --report docs/weather_report.md   # CARLA at Epic
python scripts/validate_scenes.py --runs 3                              # control runs for the wider scenes
```

The runner exits with an error if any scenario misses its expectation in `config/regression.yaml`, so it works as a CI gate. It saves each run as a small JSON file, resumes after a crash, retries an infrastructure error once and cleans up leftover nodes. The middleware sweep is `python -m aeb_bringup.sweep --runs 10` (add `--load 16` for the busy machine), and a single launch takes `qos_reliability:=reliable qos_depth:=10`.

To record a clip with the live readout, start the scenario and run the recorder beside it. Charts are drawn from the data in `benchmarks/`, and matplotlib lives in the system Python.

```bash
python scripts/record_chase.py clip.mp4 --title "Stopped car ahead" &
ros2 launch aeb_bringup aeb.launch.py scenario:=CCRs_50_flat seed:=0
/usr/bin/python3 scripts/make_charts.py release_fix first_brakes brake_map ground_points path_selection
```

The tests need no simulator and cover the controller, tracker, fusion geometry, scene geometry, regression statistics, the launch parameters and the controller's lifecycle. That is 142 tests.

```bash
python -m pytest -q src/aeb_controller/test/test_state_machine.py src/aeb_controller/test/test_tracking.py \
  src/aeb_detector/test/test_views.py src/aeb_fusion/test/test_geometry.py src/aeb_fusion/test/test_lidar_only.py \
  src/aeb_bringup/test/test_aeb_lifecycle.py \
  src/aeb_bringup/test/test_scenario_math.py src/aeb_bringup/test/test_regression_stats.py \
  src/aeb_bringup/test/test_scene_math.py src/aeb_common/test/test_qos.py
```

Recorded bags are not committed, at about 3 GB per run. `scripts/tracker_screen.py`, `latency_analysis.py`, `ground_replay.py` and `young_track_replay.py` and `path_replay.py` replay them offline, so record with `--bags bags_regression` and keep the simulator idle while they run.

## What is in the repository

```
src/aeb_common/       the QoS profile every node shares
src/aeb_detector/     YOLO node
src/aeb_fusion/       fusion node, geometry.py (nearest return, road cut), lidar_only.py and the cluster node
src/aeb_controller/   lifecycle node, tracking.py, state_machine.py
src/aeb_bringup/      launch file, scenarios.yaml, params, CARLA bridge, regression and sweep runners, tests
scripts/              run_scenarios.sh, record_chase.py, make_charts.py, fit_brake_map.py, ideal_brake.py,
                      controller_sim.py, tracker_screen.py, validate_scenes.py, replay and analysis scripts
benchmarks/           detector benchmark and recall, offline fusion test, brake map, first brake and replay CSVs
docs/                 reports, write-ups for each fix, prior_work.md, coverage_plan.md, visuals.md and media/
```

## What comes next

The wider tests set the order, and the bends, the pedestrians and the LiDAR path are done. The detector is not fine-tuned: the camera loses the child at the pixel count of a 960 by 540 image at 90 degrees, so a longer lens or a larger image comes before training, and a LiDAR path that gives clusters a class and a real LiDAR's weather loss are the open questions. The bend selection needs a sturdier curvature, with the lateral position taken from the centre of the camera box and a smoothed or lane based curvature. After that come a faster reaction to a hard braking lead, where the multiple model filter with a better noise model is the best lead, a ground plane fit for sloped roads, rerunning the weather and middleware sweeps on the current setup, and the open question of why Fast DDS best effort drops so much.

Licensed under Apache 2.0.
