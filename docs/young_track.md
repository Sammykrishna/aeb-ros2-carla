# Closing speed of a young track

## The problem

After the road return fix ([ground_points.md](ground_points.md)), 5 of 90 runs of CCRs_40, CCRs_50 and CCRb_50_d2 still braked earlier than a controller with perfect measurements would, all of them the 50 km/h stopped car, at 42.7 to 46.6 m against an ideal of at most 42.5 m. The ranges in those runs are right. What goes wrong is the first half second after the car is first measured. The tracker fits a straight line through its first 5 samples over 0.2 s, and over that span a 0.3 m range step reads as 1 m/s of closing speed, which is exactly the excess the controller accepts above the ego speed. At 48 m that is enough to cross the braking threshold. A stopped car cannot close faster than the ego car drives, so the extra is always noise.

## What others do

Trackers treat a new track as unproven until it has some history. MathWorks' [forward collision warning example](https://www.mathworks.com/help/driving/ug/forward-collision-warning-using-sensor-fusion.html) starts every track as tentative and confirms it after repeated detections, and a radar [track initialization patent](https://patents.justia.com/patent/11454716) keeps a track in an initialization stage with a gate sized from the first measurements until its displacement and Doppler condition holds. A [paper from the University of Stuttgart](https://www.iss.uni-stuttgart.de/forschung/publikationen/buehren_itst2007a.pdf) estimates a new track's state by linear regression over the first cycles, which is what ours does, and warns that a poorly initialized filter can diverge. A second [patent on track velocity initialization](https://patents.google.com/patent/US12253594) keeps several hypotheses for the speed of a new object until the evidence picks one. I found nothing written for exactly this case, a closing speed gate on a young track in an AEB, so this is the general pattern applied to our one weak spot: a wide gate early that tightens as the estimate matures.

## The change

The state machine already clips the closing speed to the ego speed plus 1.0 m/s. For the first 0.3 s after a track gets its first estimate, which is about 0.5 s after its first measurement, the allowed excess is now 0. The window ends before the tracker switches to its quadratic fit at 0.6 s of history, so the linear fit is covered completely. The ego speed is the right ceiling because the controller is built for targets ahead that move in the same direction or stand still. The change lives in `AebStateMachine.step` and has two parameters, `young_track_s` and `young_closing_excess_mps`. A lost track starts the clock again, and nothing else changes.

## Rules, written before any run

I settled these before the offline replay and before any simulator run.

Unit tests: a young track cannot close faster than the ego drives, an older one may exceed it by the usual 1.0 m/s, and a lost track makes the next one young again.

Offline, `scripts/young_track_replay.py` replays the recorded fused ranges of the 30-run baseline through the state machine with the cap off and on. The replay with the cap off must reproduce the recorded first brake gaps to within 1 m, or it cannot be trusted. With the cap on, at most 2 of the 90 runs may brake earlier than the ideal controller, and no first brake may come more than 1.5 m later than with the cap off. Because the recorded ego car braked early in those runs, a replay can only say whether the controller still brakes at the early moment. It cannot say how a run ends.

In the simulator, seeds 0 to 29 of CCRs_40, CCRs_50, CCRb_50_d2, CCRb_50_d6 and CCRm_50_20 must meet every mark in `config/regression.yaml`, at most 2 of the 90 runs in the first three may brake early, and the hard braking lead may not hit more than 2 km/h faster than the 24.8 km/h median it has now. The slower stopped car scenes and the quiet scenes are not rerun. The cap can only lower the closing speed, so it cannot cause a false brake, and the replay shows the same first brake there. The coverage set runs again with ten seeds per scene, and any scene that passes two or more fewer runs than with the road cut gets looked at in the recordings.

What I expect: the five early brakes in CCRs_50 go away, a few first brakes in that scene move about a metre later, and nothing else moves.

## How it came out

Added after the runs. All 280 simulator runs completed, and all 102 unit tests pass.

The offline replay matches the recorded first brake gaps to within 0.97 m with the cap off, so it can be trusted for what it covers. With the cap on, none of the 90 runs brakes earlier than the ideal controller, against 5 with it off. The only first brakes that move are in CCRs_50, by at most 1.10 m later, and every other scene is identical. Four of the five formerly early runs show no brake at all in the replay. That is the open loop effect described above, since the recorded car was already slowing, and it says nothing about how those runs end.

In the simulator the early brakes are gone, and that is the result that counts. In CCRs_40, CCRs_50 and CCRb_50_d2 together, 0 of 90 runs braked earlier than the ideal controller, against 5 before and at most 2 allowed. All five scenes meet every mark in `config/regression.yaml`. The highest first brake in CCRs_50 fell from 46.6 m to 41.3 m, inside the ideal band, and the median moved from 39.0 m to 38.2 m. The first brakes in CCRs_40 and CCRb_50_d2 are the same as before, and the lowest first brake in CCRs_50 is 28.9 m, against 30.2 m before, which stopped with the same room. The stopping room stayed at 3.17 m or more for the stopped cars and 3.33 m or more for the gently braking lead. The moving lead keeps 3.01 m at the least, against 3.04 m before, so it is only 0.01 m above its mark and a little noise could cross it. The hard braking lead hit in all 30 runs as before, at a median of 24.7 km/h with a 95th percentile of 27.4 km/h, against 24.8 and 28.2.

In the coverage set 12 of 13 scenes passed exactly as many runs as before. The parked car on a 40 km/h curve went from 7 to 5, which my rule says to look into. Four of its ten seeds braked at identical gaps in both sets and the other six moved in both directions, for example from 17.1 to 15.4 m and from 16.4 to 17.5 m. The same scene passed 6, 5, 5, 7 and 7 of 10 in the earlier configurations, including 5 and 7 for two that differ only in the brake map. Replaying the earlier recordings of this scene with the cap off and on gives brake commands that are identical on every tick of all ten runs, so the cap never acts in this scene and the drop is the variation between simulator runs. The pedestrian and cut-in scenes that failed before still fail, with median impact speeds within 1.5 km/h of before.

What this does not show: 0.3 s is the value I reasoned out from the tracker's linear fit window, and I did not sweep it. The ceiling at the ego speed also assumes a target that stands still or moves the same way, as the rest of the controller does. The 20 and 30 km/h stopped car scenes and the quiet scenes were not rerun, for the reason given above. The early braking rule is now met, which closes the open item from [ground_points.md](ground_points.md).
