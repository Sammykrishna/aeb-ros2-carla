# Choosing the object on the car's path

## The problem

The controller only looks at objects whose centre is within 1.5 m of a straight line ahead. On the bends of the wider tests that goes wrong in both directions ([coverage_report.md](coverage_report.md)). A parked car in the car's own lane on a 147 m bend is 8 to 13 m to the side of that line when it is first seen at 57 m, and enters it only at 16 to 21 m. At 50 km/h the car needs about 24 m, so it hits at a median of 35 km/h, and at 40 km/h only 5 of 10 runs avoid it. A car parked in the next lane does the opposite. The road bends it into the straight strip at about 35 m, and the AEB brakes for it in all 20 runs.

## What others do

The usual answer is to predict the car's path from its yaw rate and speed and keep the objects near that path. A [preceding vehicle selection patent](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/9580072) estimates the curve radius from yaw rate and speed and treats lane membership as a probability, because the radius from yaw rate is never exact. A [patent on a path from wheel speeds](https://patents.google.com/patent/US12377835B2/en) builds the curvature from wheel speeds to avoid the noise of the yaw rate during quick steering, and notes that no curvature is available when the car stands still. A [German study of ACC target selection](https://austria-forum.org/web-books/en/driverassistance00en2017isds/000112) compared a path with constant curvature against a single track model and found the model better at long horizons. The failure is known from both sides. A [patent on roadside targets](https://patents.google.com/patent/US8577552) says false warnings are most common on curves because the path is harder to estimate there, and a [turn state AEB patent](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/11891035) shrinks the lateral threshold at high yaw rates. Too much predicted curvature drops a real target, too little keeps a roadside one. None of these is a validated study, so this is a pattern and not a benchmark.

## The change

The bridge publishes the ego yaw rate in the odometry, as a gyro would. The controller takes the curvature as yaw rate over speed, and below 2 m/s it falls back to a straight path, since the ratio is meaningless when the car barely moves. An object is on the path when its distance from the predicted arc is under 1.5 m, the same half width as before. The arc is exact, not a parabola, because the two differ by 0.5 m at 60 m on a 147 m bend. At zero curvature this is the old straight strip, so the straight scenes cannot change. The range is still the distance ahead of the car, which differs from the arc length by 0.4 m at 57 m on these bends.

I keep the half width and take nothing else from the patents. Constant curvature is the simple model, and the known weak spot is a bend entry, which these scenes do not have, since the ego is already turning when they start.

## Rules, written before any code or run

Unit tests: on a straight path nothing changes. On a 147 m bend, either way, a car on the arc at 57 m is selected and one 3 m off it is not. The curvature is zero below 2 m/s.

The yaw rate sign must match the bend. On a left bend the odometry shows a positive yaw rate and the parked car is at a positive y.

In the simulator, seeds 0 to 19 of the four bend scenes. Both parked car scenes must meet their existing marks in every run, no impact at 40 km/h and none above 25 km/h at 50 km/h, which is stricter than the 0.9 pass rate of their straight twins. I add a mark now that the first brake may be no earlier than a time to collision of 3.0 s at 40 km/h and 3.5 s at 50 km/h, the limits of the straight scenes at those speeds, to `config/regression.yaml`. The two next lane scenes must never produce a brake command in all 40 runs.

A robustness check on the same recordings, offline. Replaying the recorded objects with the curvature scaled by 0.75 and by 1.25 must still give no brake command in the next lane scenes, and in the parked car scenes a first brake within 3 m of the unscaled one. Where the recorded car had already braked, only the part before its first brake counts.

A sanity run of 10 seeds each of CCRs_50_flat, CCRb_50_d2_flat and FP_adjacent_flat must meet all their marks. The yaw rate is exactly zero there, so nothing should move. The pedestrian and cut-in scenes are on straight road and are not rerun.

What I expect: both parked car scenes pass like their straight twins, with the first brake at about 37 to 41 m at 50 km/h, and the next lane scenes stay quiet.

What this cannot show: the yaw rate comes from the simulator and is exact, where a real gyro has noise and bias, and the road is a constant radius bend that the ego follows perfectly. Those are the reasons for the scaling check, which is a crude stand in for them.

## How it came out

Added after the runs. All 110 unit tests pass, and all 110 simulator runs completed.

The yaw rate sign matched the bend in all four scenes, positive on the two left bends and negative on the two right ones. The measured curvature was 0.0065 and 0.0075 per metre, so the bends are really about 153 m and 134 m in radius and not the nominal 147 m, and within a scene the ratio of yaw rate to speed stayed within about 3 percent of its median.

In the simulator the problem is gone. Both parked car scenes were avoided in all 20 runs, with at least 3.16 m left, against 5 of 10 at 40 km/h and 0 of 10 at 50 km/h before. The median impact at 50 km/h was 34.7 km/h and is now none. The two next lane scenes produced no brake command at all in 40 runs, where all 20 runs braked before. Every mark in `config/regression.yaml` is met, including the early brake limits I added. At 40 km/h no run braked earlier than the straight road controller with perfect measurements would, and at 50 km/h 3 of 20 did, at 46.0, 46.1 and 47.7 m against 42.5 m, still inside the 3.5 s limit. The 30 sanity runs of the straight scenes met all their marks, and CCRs_50_flat kept its first brake at 36.7 m on average, the same as before.

The replay is a fair copy of the recordings. At the true curvature it reproduces the recorded runs, with no brake in the next lane scenes and first brakes within 1 m of the real ones. With the curvature at zero, the old straight strip, it brings the old failures back, a false brake in all 40 next lane runs and the late brakes on the parked car.

The robustness rule is not met. With the curvature scaled by 0.75 the next lane scenes false brake in 32 of 40 runs and the first brake of the 50 km/h parked car moves by up to 17 m. At 1.25 there is no false brake, but 3 of 20 runs of the 50 km/h parked car show no brake in the replay, though the ones that do brake move by at most 2.8 m. The finer sweep in `benchmarks/path_replay.csv` shows how narrow the tolerance is. Within 5 percent of the true curvature the next lane scenes stay quiet, and the first brake of the 50 km/h parked car moves by up to 2.5 m on the high side and by up to 10 m in some runs on the low side. At 0.90 one of the 40 next lane runs false brakes, at 0.85 eleven do, and at 1.15 and above two or three of the 20 parked car runs lose the brake. For the stopped car, a missing brake in a replay is partly an open loop effect, because the recorded car was already slowing, so the shifts of the runs that do brake are the firmer evidence.

This is what the geometry predicts. A parked car in the lane is about 0.5 m off the path by its nearest point and a car in the next lane about 2.6 m, and a curvature error of a few percent moves the predicted path by 0.2 to 0.6 m at 40 to 57 m. There is about a metre of margin in each direction, and the simulator's yaw rate is accurate enough to stay inside it. A real one would be less so. A gyro bias of 0.002 rad/s would be 2 percent of this bend's curvature at 14 m/s, which is affordable, but a road whose curvature changes ahead of the car is not covered by anything here.

Two changes would widen the margin and I have not made either. Fusion takes the lateral position from the nearest LiDAR point, which is the near corner of the next lane car and loses up to 0.9 m of separation, so taking the lateral position from the centre of the camera box would help. And the curvature could be smoothed or taken from a lane model, not from the instantaneous yaw rate. The first needs its own rules and a rerun of the fusion checks.
