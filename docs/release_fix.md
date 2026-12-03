# Letting go of the brake too early

## The bug

On the level road copies, four of the sixty runs with a stopped car ahead let go of the brake before the car had stopped: CCRs_30_flat seeds 3 and 7, CCRs_50_flat seed 5 and CCRb_50_d2_flat seed 6. The recordings show the same thing every time. The car was down to 0.6 to 1.3 m/s, the stopped car was still detected 3.5 to 5 m ahead, and the required deceleration had dropped below a quarter of the car's limit for a second, because at that speed the remaining stopping distance is tiny next to the 3 m margin. The controller took that as "threat gone" and released. With no brake and no throttle the simulated car keeps crawling at about 0.55 m/s on level ground, so it rolled on toward the car it had just braked for. Two runs braked again, one stopped 0.10 m short, and one touched at 1.9 km/h. On the hill the old scenes ran on, gravity stopped the car within two seconds of the release, which is why this never showed before.

## What others do

I found no published AEB release rule with numbers. A heavy vehicle training page describes [AEB holding the vehicle at standstill after an emergency stop](https://www.wodongatafe.edu.au/heavy-vehicle-safety-systems/advanced-emergency-braking-aeb/operation-of-aeb) so it cannot roll away. [phsria0825/CARLA-ADAS_Lv2_Plus](https://github.com/phsria0825/CARLA-ADAS_Lv2_Plus/blob/main/control/scc_controller.py) keeps its AEB on while the lead is within 8 m and still being closed on, and lets go only near standstill. [rholzheuer/Ros2JetAutoFiles](https://github.com/rholzheuer/Ros2JetAutoFiles/blob/main/aeb_node.py) adds a distance based hold for the same reason: a time to collision rule goes quiet near standstill. MathWorks' [AEB with sensor fusion](https://www.mathworks.com/help/driving/ug/autonomous-emergency-braking-with-sensor-fusion.html) example shows the car braking to a complete stop but does not state a release rule on the page.

## The change

While braking, the controller no longer lets go while the car is still rolling toward an object in its path that is itself stopped, meaning it moves at less than 1 m/s along the road. The 1 m/s matches the closing speed error the controller already allows for. It brakes on to a stop and holds as before. A release is still allowed when the object leaves the path or moves away at speed, such as a slower car ahead that the ego has matched. Nothing else changes.

## Rules, written before any run with the change

Unit tests:

- A car crawling at 0.6 m/s toward a stopped object 4 m ahead keeps braking until it stops, and then holds.
- A car that has slowed to match a moving lead still releases after the usual second.
- A car braking for an object that then leaves its path still releases.

CARLA runs, ten per scene unless stated:

- Level road copies, the same seeds 0 to 9 as before: no run lets go of the brake while rolling toward the stopped car (checked in the recordings), the four runs above stop at the first attempt, nothing touches in the stopped and braking car scenes, and the empty road, next lane and following scenes still never brake.
- Level road copies, new seeds 10 to 19: the same marks.
- The moving lead on the hill, seeds 0 to 9: it still releases once the speeds match, and still avoids contact.
- The wider coverage set, seeds 0 to 9: no scene passes fewer runs than before. I expect the false brakes on curves, which already fail, may now go on to a full stop, because the parked car stays in the straight path for longer.

## How it came out

Added after the runs. All 330 runs were valid.

Both new unit tests pass. The crawling test fails on the old controller, so it does catch the bug. The full list of 96 tests passes.

On the level road with the same seeds, exactly the four runs above changed, and every other run landed within 0.3 m of its earlier result:

| Run | Before | After |
|---|---|---|
| CCRb_50_d2_flat seed 6 | touched at 1.9 km/h | stopped 3.46 m short |
| CCRs_30_flat seed 3 | stopped 0.10 m short | stopped 3.15 m short |
| CCRs_30_flat seed 7 | released, braked again, stopped 3.13 m short | stopped 4.81 m short at the first attempt |
| CCRs_50_flat seed 5 | released, braked again, stopped 3.17 m short | stopped 4.58 m short at the first attempt |

No recording, on old or new seeds, shows a release while the car rolled toward the stopped car. The only two releases left come after a hard braking lead collision, when the simulation had already ended. On the new seeds 10 to 19, every stationary and braking car run stopped at least 2.96 m short, the hard braking lead had a median impact of 25.1 km/h against 24.3 km/h before, and the quiet scenes never braked.

The moving lead on the hill still let go once the speeds matched and never touched. It did miss the early braking limit, though. Seed 8 braked at 37.5 m, a time to collision of 4.8 s, after the measured range jumped from 44.5 to 46.6 to 40.3 m within half a second of the car first being seen. That happens before any release decision, and the old controller, rerun on the same seed with today's scenario code, did exactly the same. The earlier baseline runs did not show it on that seed, so the scenario changes made in the coverage round have probably shifted the first sighting. This is a weakness of the tracker, not of the release rule, and it is left open. Seed 7 braked early at 24.5 m in the first batch and not in the rerun, which matches the five early brakes in 200 earlier runs of this scene.

In the coverage set, one count went down: the parked car on a 40 km/h curve passed 5 of 10 instead of 6. In the run that changed, the car braked fully from the moment the parked car entered the straight path and never let go, both times. The parked car entered the path 1.7 m later than before, which is within the run-to-run spread of first brakes on curves (the averages moved by less than 0.4 m in every scene), and the earlier run had only stopped 0.7 m short. I count this as noise, but it does break the rule as written. My prediction about the curve false brakes was wrong. None of them went on to a full stop, because the parked car leaves the straight path before the car is slow, so they still let go, at 18 to 25 km/h against 21 to 27 km/h before.
