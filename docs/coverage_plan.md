# Wider test coverage: what others did and the rules for this round

I searched the web and GitHub in November 2026 before writing any new scene. Everything under "Rules" was written before the controller had been run on any of them.

## What others did

- [UN Regulation 152](https://www.marklines.com/statics/unece/pdf_202006/R152e.pdf) (2020 text) gives the pedestrian test exactly. A child target crosses at 5 km/h, at right angles, aimed to hit the middle of the car's front within 0.1 m if the car did not brake (paragraph 6.6.1), at 20, 30 and 60 km/h. Paragraph 5.2.2.4 lists the highest impact speed allowed at each speed. Annex 3, Appendix 2 has two scenes where nothing may happen: driving between two parked cars 4.5 m apart, and passing a standing pedestrian 1 m from the side of the car. The text has no cut-in, curve, rain or fog test.
- [ekut-es/carla_ncap](https://github.com/ekut-es/carla_ncap) builds Euro NCAP pedestrian scenes in CARLA. Walkers are driven with `WalkerControl`, and whichever of the car or the walker would arrive first is held back by interpolating on distance. I found no check that the impact lands where intended.
- CARLA's [scenario_runner](https://github.com/carla-simulator/scenario_runner/blob/master/srunner/scenarios/object_crash_vehicle.py) starts the pedestrian when the car's time to arrival drops below a reaction time, and moves it with physics off. Its [cut-in](https://github.com/carla-simulator/scenario_runner/blob/master/srunner/scenarios/cut_in.py) accelerates a neighbouring car past the ego and then changes lane.
- CARLA issue [#3774](https://github.com/carla-simulator/carla/issues/3774) (open) describes the trade-off for walkers. Physics driven walkers do not follow a scripted path exactly, and teleported ones glide without a walking animation. The animation matters here because the detector is a camera network.
- [fuxinnan/carla-aeb-aes](https://github.com/fuxinnan/carla-aeb-aes) places actors with its own motion model, records a manifest for every run, and uses straight roads only.
- CARLA's [weather settings](https://carla.readthedocs.io/en/latest/python_api/#carla.WeatherParameters) change only the RGB camera. In the documentation's words they "neither affect the actor's physics nor other sensors".
- The usual way to choose the object in the car's path on a curve is to predict the path from yaw rate and speed. This controller uses a straight corridor 1.5 m to each side.

## What I took from this

- Pedestrian scenes follow R152, including its impact speed table, so the pass mark is not mine.
- Walkers are tried with `WalkerControl` first, and kept only if the measured speed is within R152's 5 ± 0.2 km/h and the impact point within 0.1 m.
- Weather tests say what they are: a test of the camera and detector. They say nothing about braking on a wet road or lidar in fog.
- None of the projects I read proves that a scene shows what its name says. A broken scene went unnoticed here for many batches, so that comes first.

## The road

While building the pedestrian scenes I found that the straight road used by the earlier straight scenes climbs, from 2.5% at the start to 6% further on. (Corrected after the runs: I first wrote that this held for every earlier straight scene. The hard braking lead is the exception. It needs less road, so it had landed on a different, level one.) UN R152 paragraph 6.1.1.4 wants between level and 1%, and a climb helps the car brake. All new scenes use a level stretch of Town04 (road 45, 120 m long) or its level bends. Copies of the earlier scenes on the level stretch measure how much the climb changed the old numbers. The moving lead scene needs more room than that and is left out.

## Rules

**Every new scene must pass a control run before any result from it counts.** In a control run the car ignores the brake command.

- A threat scene must end in a collision with the intended object. For the crossing pedestrian, the walker must be within 0.1 m of the car's centre line at impact and walk at 5 ± 0.2 km/h.
- A scene without a threat must finish with no collision, and its designed clearances must be met within 0.1 m.
- On curves the ego must stay within 0.3 m of the lane centre, braking or not.
- The road under a new scene must slope by no more than 1%.
- Weather scenes must produce a visibly different camera image, which I check by looking at it.

**Pass marks for the controller.**

| Scene | Pass mark |
|---|---|
| Crossing pedestrian at 20 and 30 km/h | no impact in any run |
| Crossing pedestrian at 40 and 60 km/h | no impact above 25 and 45 km/h |
| Standing pedestrian beside the path, gap between parked cars | never brakes |
| Parked car in the lane on a curve at 40 km/h | no impact |
| Parked car in the lane on a curve at 50 km/h | no impact above 25 km/h |
| Parked car in the next lane on a curve | never brakes |
| Cut-in that perfect measurements can avoid | at least 90% avoided |
| Faster car merging ahead | never brakes |
| Weather variants | the same mark as the clear noon scene |

The first round uses 10 seeds per scene. It is meant to find what fails, and 10 runs give wide intervals. The controller is not changed in this round.

## What the weather check caught

Added before any weather result existed. Looking at the frames showed that the "low sun" scene had no sun in it. I had set the sun's azimuth a quarter turn from the car's heading, which puts it off to the side. Half a turn puts it straight ahead, and that is what runs now. All weather frames were taken with the exact settings the scenario node applies:

![The five weather settings](media/weather_scenes.jpg)

The weather runs, including the clear scenes they are compared with, use CARLA's Epic quality, because Low quality draws no fog. The clear frame is already hazy, which is Town04's own default.

## What I expect to fail

Written down so that a surprise is visible. The straight corridor sees a crossing pedestrian only once they are within 1.5 m of the centre line, about a second before impact, so I expect the pedestrian scenes to fail at 30 km/h and above. On curves I expect late braking for the car in the lane and false braking for the car in the next lane. The simulated car also brakes at 4.4 m/s2, below the 5.0 m/s2 demand R152 asks for, so the 60 km/h marks may be out of reach for any controller.

## How it came out

Added after the runs. The full tables are in [coverage_report.md](coverage_report.md), [flat_report.md](flat_report.md) and [weather_report.md](weather_report.md), and the [README](../README.md#wider-tests) explains the causes. No run was invalid.

| Scene | Pass mark met |
|---|---|
| Crossing pedestrian, 20 km/h | yes |
| Crossing pedestrian, 30, 40 and 60 km/h | no |
| Standing pedestrian, between parked cars | yes |
| Parked car in the lane on a curve, 40 and 50 km/h | no |
| Parked car in the next lane on a curve | no |
| Cut-in at 4 s to collision | yes |
| Cut-in at 3 s to collision | no |
| Faster car merging ahead | yes |
| Parked car at 50 km/h in rain and low sun | yes |
| Parked car at 50 km/h in fog and at night | no |
| Pedestrian at 30 km/h in any weather | no, and not in clear weather either |
| Empty road in any weather | yes |

The pedestrian and curve predictions held. The close cut-in was a surprise. Its mark came from a model that assumed a 0.15 s delay and braking measured on the hill, and both were optimistic. The 60 km/h pedestrian mark was missed by 0.0 to 2.8 km/h.

The level road copies kept their marks, although one braking lead run touched the lead at 2 km/h. That run exposed a brake release while the car was still rolling.

Two places where the checks were looser than the rules. Cars on curves were placed within 0.3 m of their intended spot, not 0.1 m, which is small against a lane offset of 3.5 m. The weather control runs repeat the clear geometry exactly, so they say nothing about the images, which is why those were checked by eye.
