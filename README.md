# Autonomous emergency braking on ROS 2 and CARLA

This project is an emergency braking system for a car, built from separate ROS 2 nodes and tested in the CARLA simulator with Euro NCAP style scenarios. A YOLO detector finds the car ahead in the camera image, a fusion node measures how far away it is using LiDAR, and a controller decides when to warn and when to brake. Every run can be recorded to a rosbag and checked afterwards.

I started with a CARLA project that worked in one big script and wanted to see what happens when it is split into proper ROS 2 pieces and held to honest measurements. The short version is that the first working version looked fine in a demo and hid several real problems. Most of this README is about finding those problems and what fixed them.

Everything here runs on one laptop with an RTX 4050 and 6 GB of VRAM, Ubuntu 24.04, ROS 2 Jazzy and CARLA 0.9.16.

## See it run

These clips are rebuilt from the camera frames recorded in the rosbags. The green box is YOLO, "AEB sees" is the range the fusion node reports, and the coloured strip and text show what the controller is doing. "True gap" comes from the simulator and is only there to check the AEB against. The clips are older than two fixes to my test setup, and today the car ends several metres closer to a parked target than the first one shows.

In the first run the ego car drives at 50 km/h towards a parked car. The AEB starts braking at about 36 m and stops 11.7 m short.

![Ego car at 50 km/h approaching a stationary car](docs/media/pov_ccrs50.gif)

The second run is the hardest scenario I set up. The lead car is only 12 m ahead and brakes hard at 6 m/s2. The AEB reacts and cuts the impact speed from 50 to 25 km/h, but it does not avoid the crash.

![Lead car brakes hard 12 metres ahead](docs/media/pov_ccrb_d6.gif)

## How it works

```mermaid
flowchart LR
    carla[CARLA 0.9.16] --> bridge[carla_scenario_node]
    bridge -->|camera| detector[yolo_detector]
    bridge -->|LiDAR| fusion[aeb_fusion]
    detector -->|2D boxes| fusion
    fusion -->|3D objects| controller[aeb_controller]
    bridge -->|odometry| controller
    controller -->|brake command| bridge
```

There are four packages.

`aeb_detector` runs YOLO11s at 960 px and publishes 2D boxes. `aeb_fusion` projects the LiDAR points into each box and takes the depth of the nearest cluster, which gives a 3D position for the car. `aeb_controller` is a ROS 2 lifecycle node. It tracks the range over the last second, works out how fast the gap is closing, and decides what to do. `aeb_bringup` holds the launch file, the scenario definitions, the CARLA bridge that talks to the simulator, rosbag recording and the launch tests.

Safety critical commands use a reliable QoS profile and sensor streams default to reliable with a queue of ten. Both are launch parameters, and the middleware sweep below explains why I settled on those values. The controller also goes by the timestamp on each message, not the time it arrived, because queueing jitter at 14 m/s looks like metres of range noise.

### How the controller decides

The controller does not use fixed time-to-collision thresholds. Every cycle it asks how hard the car would have to brake right now to stop before the target, allowing for the response delay and a safety margin. It compares that with the most the car can actually deliver, which I measured at 4.5 m/s2 (the simulated brakes give about 0.67 + 3.83 times the brake command). With the [corrected physics](#the-simulator-stopped-cars-too-sharply-at-low-speed) the car gives 4.4 on the road most of these scenes use, and only 4.05 on level ground, because that road [turned out to be a hill](#the-road-was-a-hill). I have not fed either figure back into the controller.

Below 30 percent of that limit it stays idle. Above it, it warns. From 65 percent it brakes with a pedal level that follows the demand, and from 90 percent, sustained for 0.3 s, it brakes fully. Two things stop it from reacting to noise: a braking state has to hold for a short time before it is entered, and a hard braking lead car only counts once the estimate is confirmed. If the threat goes away for a second the brake releases, unless the car is still rolling toward a stopped object, in which case it brakes on to a stop. The brake level also decays slowly as the demand falls instead of staying at its peak.

## What the results say

I ran ten scenarios: seven collision scenarios in the style of Euro NCAP car-to-car rear tests, and three false-positive checks where the AEB must stay quiet. The table shows one run of each scenario at its fixed settings. The repeated runs further down are the better evidence, and they changed what I believed about two of these rows.

The single runs, the clips above, the stopping distance chart and the time series further down were all recorded before I found [a delay in my own simulator loop](#my-simulator-loop-was-braking-late) and [why the simulator stopped cars almost instantly](#the-simulator-stopped-cars-too-sharply-at-low-speed). In them the brake command arrives late, and the car pulls up in less distance than it should. The next lane row was [not a valid test](#the-car-in-the-next-lane-was-not-in-a-lane) either. The thirty run results are up to date.

| Scenario | What happens | Result | First brake | Stops short by |
|---|---|---|---|---|
| Stationary target, 20 km/h | ego approaches a parked car | pass | 8.5 m | 7.0 m |
| Stationary target, 30 km/h | same | pass | 15 m | 8.9 m |
| Stationary target, 40 km/h | same | pass | 23 m | 11.2 m |
| Stationary target, 50 km/h | same | pass | 36 m | 11.7 m |
| Slow lead car | ego at 50, lead at 20 km/h | pass | 16 m | 3.2 m |
| Braking lead car | both at 50, lead brakes at 2 m/s2 | pass | 19 m | 4.6 m |
| Hard braking lead car | both at 50, 12 m gap, lead brakes at 6 m/s2 | **collision at 25 km/h** | 11 m | not avoided |
| Empty road | 12 s at 50 km/h, nothing ahead | pass, no brake | none | not applicable |
| Car in the next lane | ego drives past a parked car 3.5 m to the side | not a valid test, see below | none | not applicable |
| Close following | lead car 15 m ahead at the same speed | pass, no brake | none | not applicable |

The false-positive checks are the part I would not skip: it is easy to build something that brakes in every test and call it safe.

### The detector was not the whole problem

My first detector was YOLOv8n at its default 640 px input. It only picked the car up at about 34 m. I benchmarked ten combinations of model and input size on the frames recorded from earlier runs, using the true gap from the simulator to measure how far away each model first saw the car.

![Detection range against inference time for ten detector configurations](docs/media/detector_tradeoff.png)

YOLO11s at 960 px sees the car from about 72 m and costs 7.7 ms per frame, only a couple of milliseconds more than where I started. The larger YOLOv8m reaches about the same range but takes 20 ms. A caveat: the benchmark used three clips of one car on one map, so treat the numbers as a guide and not a ranking.

### Fusion was quietly throwing the detections away

Even with the better detector, the AEB only started tracking the car at around 25 m. YOLO was detecting it in 100 percent of frames at every distance, but the fusion node was dropping most of those detections.

The reason is that at 40 m the car is only about 20 pixels wide, and fusion only used the middle half of the box and demanded at least three LiDAR points inside it. A 32 channel LiDAR often has fewer than that on a distant car. I replayed the recorded LiDAR and boxes through seven variants offline before touching the live system. Just loosening the thresholds made it worse, because stray road and background points pulled the median out by about a metre. Taking the full box and using the nearest LiDAR return as the range fixed both problems.

![Share of frames where fusion produced a range, before and after](docs/media/fusion_by_distance.png)

After the change fusion produces a range in 98 percent of frames at 35 to 45 m, up from 8 percent. Overall the range is there in 96 percent of frames and the average error is 0.04 m. My first version used the median of the nearest cluster for the range, which left an error of about 0.2 m. The median sits behind the bumper because it averages over the whole rear face of the car, and that bias mattered later, when a lead car braking gently was brought into focus by the repeated runs.

### The controller had its own problems

With perception fixed, the controller was the limit. The recorded bags showed that its estimate of the target's deceleration was far noisier than I assumed. When the true value was zero, the estimate had a standard deviation of 0.7 to 1.8 m/s2 and spiked above my 0.5 m/s2 threshold in up to 40 percent of samples. For a slow moving lead car the controller kept deciding the car ahead was braking and started braking itself about 16 m too early, and because the brake was latched at its peak it stayed there until it stopped.

The fixes were the ones described above: confirm the deceleration estimate before using it, require braking states to be sustained, let the brake release and decay, and widen the gap between the partial and full braking thresholds. I screened thresholds in an offline simulation of the real controller before spending simulator time, and then checked every change against CARLA.

![Distance left to the target when the car stopped, before and after the controller fixes](docs/media/stop_gaps.png)

After these fixes the slow lead car ended 3.2 m behind its target instead of 20.7 m, and the braking lead 4.6 m instead of 16.6 m.

Here are the two runs from the clips above as time series. On the left the brake comes on at once, then decays as the demand falls, and the final jump is the brake being held after the car has stopped. On the right the lead car starts braking at 1.0 s but the controller cannot see enough closing speed to act until about 1.6 s.

![Speed, gap and brake command over time for two scenarios](docs/media/timelines.png)

### Thirty varied runs per scenario

A single run proves very little, so I added a regression test that runs every scenario thirty times. Each run gets a seed that nudges the setup. The ego and lead speeds move by about 1 km/h, the starting gap by 5 percent, the target's sideways offset by 20 cm, the moment a lead car starts braking by 0.2 s, and the target is one of six car models. The seed makes the setup reproducible, but not the whole run, because the pipeline has its own timing noise. All of these scenes except the hard braking lead run on a [climbing road](#the-road-was-a-hill), which I found later.

![Stopping distance for thirty varied runs of each scenario](docs/media/regression_gaps.png)

| Scenario | Runs | Pass | Pass rate | 95% interval | Min gap, mean (range) | First brake, mean | Worst impact |
|---|---|---|---|---|---|---|---|
| CCRb_50_d2 | 30 | 30 | 100% | 89% to 100% | 3.8 m (3.6 to 4.5) | 24.1 m | none |
| CCRb_50_d6 | 30 | 0 | 0% | 0% to 11% | -0.0 m (-0.1 to 0.0) | 10.4 m | 27 km/h |
| CCRm_50_20 | 30 | 30 | 100% | 89% to 100% | 3.4 m (2.7 to 6.2) | 14.9 m | none |
| CCRs_20 | 30 | 30 | 100% | 89% to 100% | 5.0 m (4.8 to 5.2) | 8.5 m | none |
| CCRs_30 | 30 | 30 | 100% | 89% to 100% | 3.8 m (2.9 to 6.2) | 15.0 m | none |
| CCRs_40 | 30 | 30 | 100% | 89% to 100% | 3.2 m (2.9 to 3.3) | 23.2 m | none |
| CCRs_50 | 30 | 30 | 100% | 89% to 100% | 3.3 m (3.2 to 3.5) | 34.8 m | none |
| FP_adjacent | 30 | 30 | 100% | 89% to 100% | none | no brake | none |
| FP_follow | 30 | 30 | 100% | 89% to 100% | none | no brake | none |
| FP_none | 30 | 30 | 100% | 89% to 100% | none | no brake | none |

All 300 runs finished and every scenario met its expectation. Nine passed all thirty runs, including every false-positive check: 90 runs with no brake command on the empty road, past a car in the next lane or while following closely. Thirty clean runs only show that the pass rate is at least about 89 percent, so a clean streak is good evidence and not a guarantee. The next lane scene was run again after I fixed it, and the other nine come from one batch.

The hard braking lead is the exception, and the ego car hits the lead in every run. Its goal is mitigation: a median impact of at most 27 km/h and a 95th percentile of at most 31 km/h, counting an avoided crash as zero. This batch has a median of 24.7 and a 95th percentile of 27.0, with impacts between 20 and 27 km/h. Thirty further seeds, 30 to 59, have a median of 23.4 and a 95th percentile of 27.5. The first brake comes at about 10 m with the ego car still at about 50 km/h, because the tracker needs a moment of range data before it can tell the lead is slowing hard.

I should be open about where those limits came from, because I changed them twice after seeing results. The first version required every run to stay at or below 35 km/h, and one seed hit at 38 km/h after hitting at 32 in the batch before. The two batches had medians of 28.7 and 28.8 km/h, so nothing had got worse, and a limit on the single worst of thirty runs was failing on ordinary tail noise. I replaced it with a median of 32 and a 95th percentile of 40. After the loop fix below, those were loose enough that the old late braking still passed them, so I tightened them to 27 and 31. Both batches recorded with the old loop fail those, and the two batches above pass them without any further change. A limit on percentiles would still let one very bad run in thirty slip through, even a crash at full speed, so the worst impact stays in the table where it can be seen.

The test also fails if the car brakes too early. A run that stops well clear can still have braked long before there was anything to brake for, and that used to count as a pass. For each scene with a real threat, `scripts/ideal_brake.py` works out the earliest moment the controller would brake if it had perfect measurements, and the limit sits 0.5 s of closing beyond that, written as time to collision for steady targets and as distance for the braking lead. The hard braking lead has no such limit. Run against earlier batches, the limits flag the early braking I had found by hand and pass the three good batches of 300 runs.

The braking lead at 2 m/s2 used to be a coin flip. In an early ten run batch it passed 9 of 10 and stopped anywhere from 0.9 m to 12 m short. Two small things stacked up. A lead braking at 2.0 m/s2 sat exactly on my 2.0 m/s2 threshold for believing the lead was braking, and the fused range came in bursts that made the braking estimate jump. Moving the range to the nearest LiDAR return and the threshold down to 1.5 m/s2 fixed it. All thirty runs now stop clear with a gap of 3.6 to 4.5 m, and the first brake comes at 21 to 27 m.

### My simulator loop was braking late

The numbers in this section were measured before the physics fix in the next one. I timed every step between a lead car starting to brake and the ego car slowing down, and one step made no sense. A brake command took a median of 110 ms to get from the controller into the simulator. The cause was my own bridge node. It called `spin_once` once per 50 ms tick and then slept, but `spin_once` handles a single callback, so brake commands sat in a queue behind other messages for several ticks. The loop now keeps spinning until the next tick is due. In recorded runs the command took 65 to 280 ms to reach the car with the old loop and under 70 ms with the new one.

| Scenario | First brake, old to new | Min gap, old to new |
|---|---|---|
| Stationary target, 20 km/h | 7.7 to 8.4 m | 6.6 to 7.3 m |
| Stationary target, 30 km/h | 14.0 to 15.0 m | 9.2 to 9.5 m |
| Stationary target, 40 km/h | 22.2 to 23.2 m | 7.9 to 6.4 m |
| Stationary target, 50 km/h | 33.3 to 35.1 m | 10.2 to 8.9 m |
| Slow lead car | 13.7 to 15.0 m | 5.3 to 3.4 m |
| Braking lead, 2 m/s2 | 23.2 to 24.1 m | 9.8 to 8.7 m |
| Braking lead, 6 m/s2 | 9.7 to 10.4 m | median impact 28.8 to 24.2 km/h |

All values are means over the same thirty seeds unless marked. On average the brake now reaches the car earlier in every scenario, yet several of them stop closer, which looked wrong at first. I recorded the slow lead with both loops to find out why. With the old loop, four of five runs went into full braking for more than two seconds, because the gap kept shrinking while the command was still on its way. With the new loop none of five did. The controller stayed in partial braking and stopped about 3 m behind the lead, which is the safety margin it was designed to keep. The old, larger gap was the controller overreacting to a delay it should never have had. The braking lead at 2 m/s2 showed the same thing in one of its five recorded runs. I did not record the stationary scenarios this way, so for the two that now stop closer I am only assuming the cause is the same.

This is a fix to the test setup, not a better AEB. The controller is exactly the same, and the 4.6 km/h drop in median impact comes from removing a delay that was my own bug.

In the earlier best effort batch, two next-lane runs crashed the harness before they began, because a Nissan Micra settled 0.3 to 0.4 m away from where I placed it and my start geometry check rejected it. That says nothing about the AEB. The placement now corrects itself by the measured error, and both seeds then ran and passed. CARLA also segfaulted once partway through the batch, and the runner resumed cleanly after a restart.

### The simulator stopped cars too sharply at low speed

Some runs that avoided the hard braking lead ended with the gap at about zero, which made me suspicious. Braking a car in CARLA with nothing around it showed why. With a firm pedal it slowed normally down to about 20 km/h and then stopped almost at once, at close to 3 g. No road car does that.

Others have reported this, and [what I found about their fixes](docs/prior_work.md) was mostly ways around it. The cause is in PhysX, the physics engine under CARLA 0.9. When one physics step would push the spin of a braked wheel through zero, the wheel is locked and stays locked until the brake is released. CARLA's default step of 10 ms is coarse enough for that to happen. Giving the physics 16 steps in every 50 ms tick instead of 5 removes it, and nothing about the car changes. `scripts/brake_probe.py` measures both settings.

| Pedal | 45 to 25 km/h, default | 18 to 2 km/h, default | 45 to 25 km/h, fixed | 18 to 2 km/h, fixed |
|---|---|---|---|---|
| 0.4 | 2.0 m/s2 | 2.4 m/s2 | 2.0 m/s2 | 2.1 m/s2 |
| 0.6 | 2.7 m/s2 | 14.4 m/s2 | 2.8 m/s2 | 2.9 m/s2 |
| 0.8 | 3.5 m/s2 | 27.3 m/s2 | 3.6 m/s2 | 3.6 m/s2 |
| 1.0 | 4.3 m/s2 | 27.3 m/s2 | 4.4 m/s2 | 4.4 m/s2 |

These were measured on the climbing road. At full pedal a stop from 50 km/h there now takes 22.6 m instead of 19.0 m. Here is what that did to the same thirty seeds, with the controller unchanged.

| Scenario | Median stopping gap, old to new |
|---|---|
| Stationary target, 20 km/h | 7.5 to 5.0 m |
| Stationary target, 30 km/h | 9.7 to 3.4 m |
| Stationary target, 40 km/h | 4.2 to 3.3 m |
| Stationary target, 50 km/h | 8.9 to 3.3 m |
| Slow lead car | 3.4 to 3.4 m |
| Braking lead, 2 m/s2 | 8.7 to 3.8 m |

Every collision scene still met its expectation. On the hard braking lead the old setting reported 5 avoided crashes in 60 runs and the new one reports none, while the median impact hardly moved. Those five escapes were the locked wheels. The car also delivers 4.4 m/s2 at best on that road and 4.05 on level ground, less than the 5.0 m/s2 that the UN regulation for these systems requires an emergency brake to ask for, so all of this describes a weak braking car.

### The car in the next lane was not in a lane

The first batch with the new physics failed the next lane check, with four false brakes and one collision at full speed. The controller was not the cause. All scenes but the hard braking one start in the rightmost lane, and this one placed its parked car 3.5 m to the right, which is the shoulder. There the car did not stay put. In the two cases I watched under CARLA's default physics it ended up on its side or upside down, and with the finer physics step it tumbled further, sometimes into our lane.

So every earlier pass of this scene, in this README too, never tested what it said it tested. In the failed batch the car was reported in only 32 percent of frames while it was ahead. I had checked where it was when it was placed and never looked again. It now stands in the driving lane to the left, where it stayed still and upright for 60 seeds and is reported at the right position in 92 percent of frames. The harness refuses to start if the target is not in a driving lane, and marks a run invalid if the target slides more than half a metre or tips more than 10 degrees. The other scenes have their target in the ego car's own lane, and their recordings show it never moved more than 2 cm sideways.

### Reacting faster to a braking lead

The tracker estimates closing speed and the lead's braking from the last 1.0 s of range data. A 0.7 s window reacts sooner to a hard braking lead, so I once ran the whole regression with it. It braked on the slow lead, which never brakes, in 4 of 30 runs, at 25 to 30 m instead of about 15 m. I rejected it. That test ran on the old physics, and the regression at the time did not even notice the early braking.

My next idea was to use two windows, a short one only to catch hard braking and the long one for everything else. This is a hand made version of what estimation people call a multiple model filter, so before touching the controller I compared it on the new recordings with such a filter and with a change detector that shortens the window when the ranges stop matching the prediction. I [wrote the rules down first](docs/prior_work.md): no braking earlier than the limits, even with 10 percent of frames dropped, no braking without a threat, no later on the gentle braking lead, and among whatever survives, the earliest brake on the hard one. `scripts/tracker_screen.py` replays 300 recordings through the real controller logic. Its replay of the current tracker matches the recorded brake commands with a median difference of zero.

| Tracker | Early braking replays, all frames / 10% dropped | Brake command after the lead brakes hard | Modelled impact |
|---|---|---|---|
| current 1.0 s window | 0 / 0 | 619 ms | 23.9 km/h |
| 0.7 s window | 5 / 40 | 470 ms | 18.9 km/h |
| best two window version (0.8 s) | 0 / 4 | 571 ms | 22.8 km/h |
| best change detector | 1 / 17 | 470 ms | 18.9 km/h |
| multiple model filter, calm settings | 0 / 6 | 270 ms | 8.2 km/h |
| multiple model filter, eager settings | 14 / 143 | 178 ms | 0.0 km/h |

The first count is out of 180 recordings with an early braking limit and the second out of 1800 replays of them with frames missing. The rows show the best or a typical setting out of 18 candidates in all.

Only the current tracker passes, so I kept it. The best two window version came close, braking early only when frames were missing, but it gains about 50 ms. Every candidate that reacted much faster braked too early somewhere. The screen also caught the 0.7 s window braking early on the slow lead, which is what the simulator had shown.

The multiple model filter is the interesting one, and I would not call it rejected for good. It is far faster on the hard braking lead, but on half or more of the gentle braking recordings it did not command the brake before the recorded brake changed the run. On one recording I traced, its estimate of the lead's braking fell to zero halfway through. Both it and the change detector depend on a noise level that I measured on steady following, 0.3 cm, which ignores the range jumps of up to several metres that show up at long range. A better noise model could change their results. I did not retune anything after seeing the numbers, because that would need fresh recordings to judge it fairly.

### Does the middleware matter?

The reason I moved to ROS 2 was to be able to ask this. Every node now takes a QoS reliability and queue depth as parameters, and a small probe node measures how old each fused detection is when it arrives and how many arrive at all. I swept four middleware setups (Fast DDS with its default shared memory, Fast DDS forced onto UDP, Cyclone DDS and Zenoh) against four QoS profiles (best effort or reliable, with a queue of 1 or 5 and 1 or 10), ten seeds each, in two scenarios: a stationary car at 50 km/h and the lead braking at 2 m/s2. All of it is at default middleware settings with no tuning.

This sweep ran before the simulator loop fix and the physics fix, so every run in it carried the extra brake delay and the sharp stop. The delivery and latency figures come from the probe in its own process and still describe the middleware. The pass counts are probably lower than they would be today, and the delay may not have been equal across configurations. I have not repeated the sweep.

On an idle machine nothing separates them. All 320 runs in those two scenarios passed. The median latency from sensor stamp to fused detection was 19 to 20 ms in every configuration, the 95th percentile never passed 24 ms, and 89 to 98 percent of detections arrived. If I had stopped there, the answer would have been that it does not matter.

Then I ran the same sweep while 16 busy-loop processes kept every core of the machine occupied, which is closer to what a real computer running a perception stack looks like on a bad day.

![Share of detections delivered and runs without a collision under full CPU load, by middleware and QoS](docs/media/sweep_load.png)

The load did the most damage by itself: only 151 of 320 runs passed, against all 320 on the idle machine, and median latency doubled to 39 ms. Within that, the middleware made a large and uneven difference.

- **Fast DDS with best effort lost most of its detections.** Only 25 to 35 percent reached the controller, in both the shared memory and UDP-only setups. The stationary target at 50 km/h passed between 1 and 5 runs out of 10 in those four cells, and the braking lead passed none.
- **Cyclone DDS and Zenoh did not.** They delivered 96 to 98 percent of detections in every QoS profile, best effort included, at a median latency of 36 to 42 ms.
- **Reliable with a queue of 10 rescued Fast DDS.** Delivery went back to 96 or 97 percent. A reliable queue of 1 was enough with shared memory, but over UDP it still delivered only half.
- **Delivery tracked safety.** Runs that received fewer than half of their detections passed 12 times out of 89. Runs that received at least 90 percent passed 133 times out of 220.

Pooled over the four QoS profiles, the stationary 50 km/h scenario passed 34 of 40 runs on Cyclone DDS and 35 of 40 on Zenoh, against 20 of 40 on Fast DDS with shared memory and 22 of 40 over UDP. For the braking lead the counts were 14 and 12 against 7 and 7. The 95 percent intervals for the braking lead overlap, so that scenario only hints in the same direction, and the stationary scenario is the clearer one.

The uncomfortable part is that my original default, best effort with a queue of 5 on Fast DDS, was among the worst cells in the grid. It was a fine choice for sensor streams on an idle machine and a poor one on a busy machine, and I would not have found out without measuring. I have since switched the default to reliable with a queue of 10, and the thirty run regression above uses it. On an idle machine that change made almost no difference, as the sweep predicted. The catch is compatibility: a sensor driver that publishes best effort can no longer connect to these nodes, and has to be set to reliable too.

I would not read more into these numbers than they hold. Even when 90 percent of detections arrived, only 60 percent of runs passed, so delivery is not the whole story. The simulator shares the CPU with the load, so the busy machine slows CARLA and my pacing as well as the middleware, and I did not separate those. I think large messages are the reason Fast DDS suffers, because a 1.5 MB image is split into many fragments and best effort never resends a lost one, but I have not confirmed that with packet counters. And this is ten seeds per cell on one machine with one kind of synthetic load, so a different load or a tuned middleware configuration could shift the picture.

## Wider tests

Everything above is about a car straight ahead on a straight road. I added crossing and standing pedestrians, cut-ins, curves and weather, with a rule that came straight out of the broken next lane scene: a new scene counts only after a control run, where the car ignores the brake, shows that it does what its name says. A threat has to end in a crash with the intended object, a quiet scene has to finish untouched, and a crossing child has to walk at 5 km/h and meet the middle of the car within 10 cm. `scripts/validate_scenes.py` checks this. The pedestrian scenes and their impact limits follow UN R152. The [plan](docs/coverage_plan.md), with what others do and every pass mark, was written before the controller saw any of these scenes, and I have not changed the controller since.

The checks paid off before there was a single result. They caught a pedestrian that started walking half a tick late and a "low sun" that sat beside the car where it should have been in front. Along the way I also found that CARLA raises no collision event when a car hits a pedestrian, so the harness works out contact from positions.

Every new scene ran ten times. Together with the weather and level road runs below that is 370 runs, none of them invalid. Ten runs give wide intervals, and ten out of ten only shows a pass rate of at least about 72 percent.

| Scene | Pass mark | Result |
|---|---|---|
| Child crosses, car at 20 km/h | no impact | pass, 10 of 10 avoided |
| Child crosses, 30 km/h | no impact | **fail**, hit in all 10 at 10 to 15 km/h |
| Child crosses, 40 km/h | no impact above 25 km/h | **fail**, 3 of 10 within the limit, worst 27 |
| Child crosses, 60 km/h | no impact above 45 km/h | **fail**, impacts of 45.0 to 47.8 |
| Standing pedestrian 1 m beside the car's path | never brakes | pass |
| Driving between two parked cars | never brakes | pass |
| Parked car on a bend, 40 km/h | no impact | **fail**, 6 of 10 avoided, worst 14 km/h |
| Parked car on a bend, 50 km/h | no impact above 25 km/h | **fail**, impacts of 31 to 37 km/h |
| Parked car in the next lane on a bend, either side | never brakes | **fail**, false brake in all 20 |
| Car cuts in at 4 s to collision | at least 90% avoided | pass, 10 of 10 |
| Car cuts in at 3 s to collision | at least 90% avoided | **fail**, hit in all 10 |
| Faster car merges ahead | never brakes | pass |

Most of this comes from one design choice. The controller only looks at objects whose centre is within 1.5 m of a straight line ahead.

- A crossing child is usually detected before reaching that strip, but nothing happens until they are inside it. The brake follows 0.2 s later. At 30 km/h that is 6 to 8 m from the child, and the car needs about 8 m to stop even once the brake is fully on.
- On a bend the parked car is in view from about 57 m but only enters the straight strip at 16 to 21 m. From 50 km/h the car needs about 24 m. The same geometry puts a car parked in the next lane inside the strip at around 35 m, and the AEB brakes for it every time.
- In the close cut-in the brake comes 0.35 to 0.45 s after the other car's centre crosses into the strip. Part of that is waiting to detect it there, and 0.2 s is the tracker collecting enough range samples, because it only keeps samples from inside the strip.

I expected the pedestrian and bend failures and said so in the plan. I did not expect the close cut-in to fail. My model of a controller with perfect measurements had called it avoidable from every start, but it assumed a 0.15 s delay and the braking of the hill described next. Rerun after the fact with level road braking, it is avoidable in 82 percent of starts with that delay and in 31 percent with 0.4 s, so the 90 percent mark was too hopeful. I have left it as written.

### The road was a hill

While placing pedestrians I noticed that the road under nine of my ten earlier scenes climbs, from 2.5 percent at the start to 6 percent further on. R152 allows 1 percent. Only the hard braking lead, which needs less road, had landed on a level one. At full pedal the car slows at 4.40 m/s2 on the hill and 4.05 on level road, and the difference grows at light pedal, 2.10 against 1.64 at 0.4. My brake map was fitted mostly on runs up that hill.

I ran the earlier scenes again on level road with their first ten seeds. The slow lead car needs more level road than Town04 offers, so it is missing.

| Scenario | Hill: passes, mean gap | Level road: passes, mean gap |
|---|---|---|
| Stationary target, 20 km/h | 10 of 10, 5.0 m | 10 of 10, 4.6 m |
| Stationary target, 30 km/h | 10 of 10, 3.8 m | 10 of 10, 2.8 m |
| Stationary target, 40 km/h | 10 of 10, 3.2 m | 10 of 10, 3.2 m |
| Stationary target, 50 km/h | 10 of 10, 3.3 m | 10 of 10, 3.2 m |
| Braking lead, 2 m/s2 | 10 of 10, 3.7 m | **9 of 10**, 3.4 m |

All three false-positive checks stayed quiet, and the hard braking lead, level both times, had the same median impact of 24.3 km/h. Mostly the controller absorbs the weaker braking because it keeps recalculating. The hill was hiding a bug, though. The brake releases when the threat looks gone for a second, even if the car is still creeping towards a stopped car. On the climb, gravity finished the stop. On level road a released car is still rolling at about 2 km/h ten seconds later. This happened in 4 of the 60 level runs with a stationary or braking car ahead. Two braked again in good time, one stopped 10 cm short, and one touched the lead at 2 km/h. The controller now keeps braking while it rolls toward a stopped object. On the same seeds exactly those four runs changed, all stopping 3.2 to 4.8 m short at the first attempt, and ten new seeds per scene showed no early release. [The fix and its checks](docs/release_fix.md) are written up separately.

### Weather

CARLA's weather changes only what the camera sees, so this tests the camera and the detector. It says nothing about braking on a wet road or LiDAR in fog. Low quality draws no fog, so these runs use Epic quality, with a clear run of each scene for comparison.

![Clear, rain, fog, low sun and night as the ego camera sees them](docs/media/weather_scenes.jpg)

| Ten runs each, level road | Clear | Rain | Low sun | Night | Fog |
|---|---|---|---|---|---|
| Parked car at 50 km/h, avoided | 10 | 10 | 10 | **8** | **0** |
| First brake, mean | 36 m | 33 m | 30 m | 27 m | 20 m |
| Car detected at 20 to 30 m, share of frames | 100% | 100% | 91% | 86% | 40% |
| Car detected at 30 to 40 m | 100% | 77% | 64% | 30% | 0% |
| Car detected at 40 to 50 m | 83% | 26% | 7% | 1% | 0% |
| Child crossing at 30 km/h, mean impact | 13 km/h | 14 km/h | 14 km/h | 14 km/h | 13 km/h |
| Empty road, false brakes | 0 | 0 | 0 | 0 | 0 |

In fog the car first shows up between 20 and 28 m, which is about the distance needed to stop from 50 km/h before any delay, and every run ends in a crash at 6 to 29 km/h. Both night crashes were against the Nissan Micra, at 8 and 11 km/h. Rain and low sun pass, but the car is seen later, and the closest stop shrinks from 3.1 m in clear weather to 2.2 m in rain and 1.8 m in low sun. Fusion kept almost every box the detector produced, so the camera is what limits these runs.

The unchanged pedestrian row says nothing good about weather. The brake waits for the child to enter the strip, and by then they are so close that every weather detects them in nearly every frame. Further out it differs a lot. At 10 to 20 m the child is detected in 94 percent of frames in clear weather, 80 in rain, 78 in low sun, 50 in fog and 37 at night. At 20 to 30 m even the clear Epic runs manage only 9 percent, against 54 to 82 percent in the Low quality pedestrian runs above. Any fix that predicts where the child is heading will run into this.

## What is still not good

The hard braking lead car still collides, at about half the original speed. On thirty recorded runs, counting from the moment the lead starts braking, the closing speed shows up after about 270 ms, the estimate of the lead's braking crosses its threshold at about 370 ms and is confirmed at about 590 ms, and the brake command follows at about 620 ms. A controller handed the true speeds would command at about 190 ms. A simple physics model of the crash, which came within 1 km/h of the simulator on those runs, says a brake that reaches the car within 100 ms avoids all thirty, within 200 ms avoids 20, and after 400 ms avoids none. Relaxing the confirmation timers changed almost nothing in an earlier replay, and [other trackers](#reacting-faster-to-a-braking-lead) trade speed for early braking. Getting much further probably needs a better noise model or earlier cues than range alone, such as brake lights or radar velocity.

The stationary target runs stop 3 to 6 m short. Some margin is deliberate. On level road the car needs about 25 m to stop from 50 km/h before any margin, and my offline simulation showed that braking any later collided under plausible model errors such as weaker brakes or extra delay. Real cars brake much harder, so a real system could wait longer.

Other limits worth knowing. Thirty runs per scenario still leaves an interval of about 11 percentage points. It is all simulation, with one ego car model and one map. The [wider tests](#wider-tests) show an AEB that fails for crossing pedestrians above 20 km/h, on bends, in a close cut-in, in fog and sometimes at night, and I have not tried shadows or oncoming traffic. I have not rechecked my offline controller simulation since the physics fix, so I only trust it to screen options. With the current scenario code, one moving lead seed on the hill brakes at 37.5 m, a time to collision of 4.8 s, after a jump in the measured range when the car is first seen. Both the old and the fixed controller do this, so the tracker needs to handle a first sighting better.

## Things I got wrong along the way

A few of the mistakes changed the results, so they are worth being open about.

One scenario reported a pass while the ground-truth gap was negative. The target was not actually in the ego car's lane, so the car drove past it. I replaced the guessed car length with a gap measured from the bounding boxes, placed the target along the ego heading, and made the harness fail loudly when the start geometry is off or when two cars overlap without a collision event.

Another early collision turned out to be a start-up race. YOLO takes about three seconds to produce its first result, and the scenario had already started. The detector now warms up before it subscribes, and the scenario waits until every node is ready.

I also believed for a while that the partial brake stage was over-braking, based on a deceleration fit that included the spikes at impact. Fitting again with medians showed the brake map is linear and the old mapping was about right. And I once narrowed the gap between the partial and full thresholds because my simulation said it was safe, which made the real controller jump to full braking within a fraction of a second on every stationary run.

The first batch of repeated runs found three problems that the single runs had hidden, and I fixed them before the final batch.

A Toyota Prius parked 83 m away made the fused range jump from 75 m to 68 m at long range, where the LiDAR is sparse. The tracker read that as a closing speed of 30 m/s, and the AEB braked at full strength 67 m from a stationary car. A target cannot close faster than the ego car is driving, so the controller now caps the closing speed at the ego speed plus one metre per second.

Two failures in the next-lane scenario were not the AEB at all. The ego car has no steering, and I was re-aiming its velocity along its current heading every tick, so a small yaw grew into a drift of nearly two metres. In one run it clipped the parked car at 49 km/h without braking. The ego now holds a fixed line, and any run where it drifts more than half a metre is marked invalid so it cannot be graded by accident. Across the final 300 runs the largest drift was 1 cm.

I also assumed that a failing seed would fail the same way again. Those three did, because geometry caused them, but the braking lead showed that the same seed can pass on one run and collide on another.

## Running it

Set up once.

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

Build with `python -m colcon` so the entry points use the venv interpreter. The system Python cannot import `carla`.

Start CARLA, then run scenarios. Keep the quality on Low, because a 6 GB card is tight. The weather set is the exception.

```bash
~/CARLA_0.9.16/CarlaUE4.sh -quality-level=Low -RenderOffScreen -nosound &
scripts/run_scenarios.sh CCRs_50 CCRb_50_d6 FP_none
```

`WATCH=1` adds a chase camera with a live readout and works with a windowed CARLA (`-windowed -ResX=1280 -ResY=720`). `RECORD=1` writes a rosbag for each run into `bags/`. The script loads Town04 before starting the pipeline, because switching maps with YOLO already on the GPU crashed the 6 GB card once.

Check the results from the bags and rebuild the charts and clips.

```bash
python scripts/analyze_bags.py bags
python scripts/make_pov_gif.py
/usr/bin/python3 scripts/make_charts.py     # matplotlib lives in the system Python
```

One chart compares the final run against an older one, so `make_charts.py` expects that older run in a local `bags_v7/` folder. Bags are not committed because they are about 3 GB per run.

The regression test needs a running CARLA server.

```bash
python -m aeb_bringup.regression --runs 30                 # about 100 minutes, writes docs/regression_report.md
AEB_REGRESSION=1 AEB_REGRESSION_RUNS=3 python -m pytest src/aeb_bringup/test/test_regression_sim.py
```

The wider scenes have their own sets. Run the control check first, since a result only counts for a scene that passes it. It covers the new scenes by default and takes `--scenarios` for the rest.

```bash
python scripts/validate_scenes.py --runs 3
python -m aeb_bringup.regression --set coverage --runs 10 --out regression_runs_cov --report docs/coverage_report.md
python -m aeb_bringup.regression --set flat --runs 10 --out regression_runs_flat --report docs/flat_report.md
python -m aeb_bringup.regression --set weather --runs 10 --out regression_runs_weather --report docs/weather_report.md
```

For the weather set, start CARLA with `-quality-level=Epic`. On a 6 GB card, load Town04 and wait half a minute before starting, so that video memory settles and the detector fits.

The runner exits with an error if any scenario misses its expectation in `config/regression.yaml`, which makes it usable as a CI gate. It saves each run as a small JSON file, resumes after a crash, retries an infrastructure error once, and cleans up any nodes left over from a launch that timed out. The pytest wrapper skips itself unless `AEB_REGRESSION=1` is set and CARLA is reachable.

The middleware sweep uses the same runner. Install `ros-jazzy-rmw-cyclonedds-cpp` and `ros-jazzy-rmw-zenoh-cpp` first, then:

```bash
python -m aeb_bringup.sweep --runs 10                          # idle, about 3 hours
python -m aeb_bringup.sweep --runs 10 --load 16 --scenarios CCRs_50 CCRb_50_d2 --out sweep_runs_load16
```

It also resumes after a crash. CARLA segfaulted twice under load for me, so a restart loop around the command is worth having. A single launch accepts `qos_reliability:=reliable qos_depth:=10`, and `RMW_IMPLEMENTATION` picks the middleware as usual.

The tracker screen needs a recording of every regression run, which `--bags` makes. Keep the simulator idle while it replays them.

```bash
python -m aeb_bringup.regression --runs 30 --bags bags_regression
python scripts/tracker_screen.py bags_regression
```

The latency breakdown works from recorded bags. It reads the hard braking lead, the 2 m/s2 braking lead and the following scenario from `bags_latency/`, one folder per scenario and seed, with the run summary beside it.

```bash
for name in CCRb_50_d6 CCRb_50_d2 FP_follow; do
  for seed in 0 1 2 3 4; do
    dir=$PWD/bags_latency/$name-$seed
    mkdir -p $dir
    ros2 launch aeb_bringup aeb.launch.py scenario:=$name seed:=$seed record:=true bag_dir:=$dir \
      "bag_exclude:=camera/image|lidar/points" summary_path:=$dir.json
  done
done
python scripts/latency_analysis.py bags_latency
```

Leaving the images and point clouds out keeps these bags small. Run any scenario through `scripts/run_scenarios.sh` first, so that Town04 is already loaded.

The tests need no simulator.

```bash
python -m pytest src/aeb_controller/test/test_state_machine.py src/aeb_controller/test/test_tracking.py \
  src/aeb_fusion/test/test_geometry.py src/aeb_bringup/test/test_aeb_lifecycle.py \
  src/aeb_bringup/test/test_scenario_math.py src/aeb_bringup/test/test_regression_stats.py \
  src/aeb_bringup/test/test_scene_math.py \
  src/aeb_common/test/test_qos.py
```

That is 96 tests. They cover the controller logic, the tracker, the fusion geometry, the scene geometry, the regression statistics and the controller's lifecycle transitions through `launch_testing`. The auto-generated flake8 and pep257 stubs that `ros2 pkg create` adds enforce ROS style and are not part of this list.

## What is in the repository

```
src/aeb_common/       the QoS profile every node shares
src/aeb_detector/     YOLO node
src/aeb_fusion/       fusion node and geometry.py (nearest cluster depth)
src/aeb_controller/   lifecycle node, tracking.py, state_machine.py
src/aeb_bringup/      launch file, scenarios.yaml, params, CARLA bridge, regression and sweep runners, statistics, latency probe, tests
scripts/              run_scenarios.sh, analyze_bags.py, controller_sim.py, make_charts.py, make_pov_gif.py,
                      latency_analysis.py, brake_probe.py, ideal_brake.py, tracker_screen.py, validate_scenes.py
benchmarks/           detector benchmark, offline fusion test, and their CSV results
docs/                 regression and sweep reports and data, prior_work.md, coverage_plan.md, and media/
```

`controller_sim.py` is the offline controller simulation I used to screen thresholds. It uses the measured brake map and the measured estimate noise. Run it with `validate` to compare it against the last recorded CARLA results.

## What comes next

The wider tests set the order. First the controller should judge objects by where they are heading and not only where they are, using its own yaw rate for bends and the object's sideways motion for pedestrians and cut-ins. Its brake map should also be fitted again on level road. Every one of those changes has to be judged on new seeds, with all the quiet scenes still quiet. After that come the faster reaction to a hard braking lead, where the multiple model filter with a better noise model is the most promising lead, and the open middleware questions: why Fast DDS best effort drops so much, how tuned settings compare, and what a lossy network does.

Licensed under Apache 2.0.
