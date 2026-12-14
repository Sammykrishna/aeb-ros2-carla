# The AEB at work, and what changed on the way

Everything here comes from the level road runs after the brake map refit, the road return fix, the young track cap and the path selection on bends. The clips are single runs with seed 0, and the numbers in each caption are read from that run. For the results over thirty seeds, see [ground_points.md](ground_points.md). The GIFs are small so they load quickly, and each one links to a sharper video.

## Six scenes

### A stopped car ahead

![Ego car at 50 km/h brakes for a stopped car](media/chase_CCRs_50_flat.gif)

The ego car drives at 50 km/h toward a car that is not moving. The AEB first brakes at 41 m, gets to full brake, and stops 3.2 m short. The colored bar and the readout at the top show the state of the controller and the pedal level, and the numbers on the right are the real speed and the real gap from the simulator. [Sharper video](media/chase_CCRs_50_flat.mp4).

### A slower car ahead

![Ego car at 50 km/h closes on a car doing 20 km/h](media/chase_CCRm_50_20_flat.gif)

The car ahead drives at 20 km/h. The AEB brakes at 16.5 m, matches the speed of the car in front, lets go once the threat is gone, and keeps 3.1 m at the closest. This is the one scene where letting go of the brake is correct. [Sharper video](media/chase_CCRm_50_20_flat.mp4).

### A lead car that brakes gently

![The lead car brakes at 2 m/s2](media/chase_CCRb_50_d2_flat.gif)

Both cars start at 50 km/h, 40 m apart, and the lead car brakes at 2 m/s2. The AEB brakes at 26 m and stops 3.4 m behind it. [Sharper video](media/chase_CCRb_50_d2_flat.mp4).

### A lead car that brakes hard

![The lead car brakes at 6 m/s2 from 12 m ahead](media/chase_CCRb_50_d6_flat.gif)

The same start, but only 12 m apart and the lead car brakes at 6 m/s2. The AEB cannot avoid contact from here. It goes to full brake at 9 m and the ego car still hits at 29 km/h, which is why this scene is judged on impact speed and not on avoiding contact. [Sharper video](media/chase_CCRb_50_d6_flat.mp4).

### A pedestrian who steps out

![A pedestrian crosses in front of the ego car at 20 km/h](media/chase_PED_cross_20.gif)

At 20 km/h the AEB brakes 4 m from the crossing point and gets no closer than 0.35 m to the pedestrian. At higher speeds the pedestrian scenes still fail, which the [coverage report](coverage_report.md) shows. [Sharper video](media/chase_PED_cross_20.mp4).

### A stopped car in the next lane

![Ego car passes a stopped car in the neighbouring lane without braking](media/chase_FP_adjacent_flat.gif)

A car stands still in the next lane. The right behavior is to do nothing, and the controller stays in IDLE with the brake at zero the whole way. [Sharper video](media/chase_FP_adjacent_flat.mp4).

### Parked cars on a bend

![Ego car brakes for a parked car on a 50 km/h bend](media/chase_CURVE_stop_50.gif)

On a bend the straight strip ahead of the car misses a parked car in the lane until it is 16 to 21 m away, which is too late at 50 km/h. The controller now predicts the car's path from its yaw rate and keeps the objects near that path, so the parked car counts from the first sight. The AEB brakes at about 36 m and stops 3.2 m short. [Sharper video](media/chase_CURVE_stop_50.mp4).

![Ego car passes a parked car in the next lane on a bend without braking](media/chase_FP_curve_left.gif)

The same bend with a car parked in the next lane. The road swings that car into the straight strip at 35 m, and the old controller braked for it in every run. On the predicted path it stays 2.6 m clear, and the brake stays at zero. [Sharper video](media/chase_FP_curve_left.mp4).

## What changed along the way

### The brake let go too early

![Speed, gap and brake command, before and after the release fix](media/release_fix.png)

On level road, four of sixty stopped car runs released the brake while still rolling at 2 to 5 km/h, because the speed difference was so small that the required braking looked like nothing. With no brake the simulated car crept on toward the car it had braked for. The controller now keeps braking while it is still rolling toward something that is itself standing still. The details are in [release_fix.md](release_fix.md).

### The brake map described the wrong road

![Measured deceleration against pedal on level road and on the hill, with the old and the new map](media/brake_map.png)

The old map came from runs that were mostly uphill, where gravity helped the brakes. On level road it asked for too little pedal and believed the car could brake harder than it can. The dots are measured with `scripts/fit_brake_map.py`, the lines are the old and the new map. See [brake_map.md](brake_map.md).

### Road returns confused the range

![Range error and side view of the LiDAR points in the camera box](media/ground_points.png)

The range comes from the nearest LiDAR point inside the camera box. When the box reached down to the road, a ring of road returns could be the nearest point, or the only one, and the range came out too short or far too long. Fusion now ignores points less than 0.2 m above the road. The top row compares the measured range with the true gap with and without that cut, and the bottom row shows the points in the box at the worst frame. See [ground_points.md](ground_points.md).

### Fewer false early brakes

![First brake gap in five configurations, with the runs that braked earlier than a perfectly measured controller marked](media/first_brakes.png)

Each dot is one run. The grey band is where a controller with perfect measurements would brake first, and orange dots braked earlier. The refitted pedal map alone changes little. The lower 4.05 m/s2 limit brings the early brakes, 18 of 90 runs in these three scenes, and the road cut brings them down to 5, all in the 50 km/h scene. Those came from the tracker fitting a line through its first few samples, where a 0.3 m range step reads as a full metre per second of closing speed. For the first half second of a track, the closing speed may now not exceed the speed of the ego car, and the last column shows no early brakes at all in 90 runs. See [young_track.md](young_track.md).

### Choosing the object on a bend

![A bend seen from above with the predicted path and the straight strip, and how the result changes when the curvature is off](media/path_selection.png)

On the left a parked car in the lane and one in the next lane, against the straight strip and the path predicted from yaw rate. On the right the recordings replayed with the curvature scaled. In the simulator the yaw rate is accurate to a few percent and everything works, but the margin is only about a metre, so a curvature that is 10 to 15 percent off already brings false brakes or a missing brake. See [path_selection.md](path_selection.md).

## How these were made

The clips come from `scripts/record_chase.py`, which attaches a chase camera to the ego car while a scenario runs and draws the AEB readout onto each frame from the ROS topics. The camera is separate from the car's own camera on purpose. The first version of the live watch mode drew lines in the world, and the ego camera saw them, turned green and stopped detecting the other car, so every watch mode run collided. The lines are gone and only a floating label remains.

```bash
~/CARLA_0.9.16/CarlaUE4.sh -RenderOffScreen -quality-level=Low &
python scripts/record_chase.py clip.mp4 --title "Stopped car ahead" &
ros2 launch aeb_bringup aeb.launch.py scenario:=CCRs_50_flat seed:=0
```

The charts come from `scripts/make_charts.py`, which draws the ones it is asked for. The data behind them is committed in `benchmarks/`: `brake_map_level.csv` and `brake_map_hill.csv` from `scripts/fit_brake_map.py --csv`, `level_first_brakes.csv` from `scripts/level_first_brakes.py`, and `ground_replay.csv` with `ground_box_points.csv` from `scripts/ground_replay.py`, which replays fusion on recorded point clouds.

```bash
/usr/bin/python3 scripts/make_charts.py release_fix first_brakes brake_map ground_points
```
