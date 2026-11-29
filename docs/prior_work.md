# What others did, and what this project does

I searched the web and GitHub in November 2026 before changing anything, for three problems: the simulator stopping cars almost instantly at low speed, an AEB that brakes too early, and reacting faster to a lead car that brakes hard.

## 1. The instant stop at low speed

Other people have hit this.

- CARLA issue [#3906](https://github.com/carla-simulator/carla/issues/3906) (2021, closed) describes a sudden velocity drop at the end of a stop, and the reporter saw that the speed where it happens moves with the simulation time step. A maintainer replied that the physics is calibrated for 0.05 s steps.
- Issue [#8112](https://github.com/carla-simulator/carla/issues/8112) (opened 2024, still open) reports deceleration spiking to 25 m/s2 near the end of a stop.
- The workarounds mentioned in those threads are to stop braking below 1 m/s, to replace the vehicle blueprint, or to use an external vehicle model with CARLA's physics turned off. One person reported that changing blueprint and physics parameters did not help. I did not see the physics sub-step suggested there.
- [fuxinnan/carla-aeb-aes](https://github.com/fuxinnan/carla-aeb-aes), an AEB evaluation project on CARLA 0.9.16, takes the last route. It moves cars with its own motion model, including brake delay and a rate limit, and uses CARLA for the map and picture.
- A related dynamics issue, [#3256](https://github.com/carla-simulator/carla/issues/3256), was closed in November 2026 because CARLA 0.9 is being retired.

The cause is in [PhysX 4.1](https://github.com/NVIDIAGameWorks/PhysX/blob/4.1/physx/source/physxvehicle/src/PxVehicleUpdate.cpp), the physics engine under CARLA 0.9. When one integration step would push the spin of a braked wheel through zero, the wheel is locked, and a comment in the source says locked wheels stay locked until the brake is released. CARLA's wheel telemetry confirms it, with a longitudinal slip of -0.98 appearing around 20 km/h.

The fix here is to give the physics a smaller sub-step, 16 per 50 ms tick instead of 5.

| Physics sub-step | Full pedal, 45 to 25 km/h | Full pedal, 18 to 2 km/h | Stop distance from 50 km/h | Wheel slip |
|---|---|---|---|---|
| 10 ms (CARLA default) | 4.3 m/s2 | 27.3 m/s2 | 19.0 m | locks |
| 5 ms | 4.4 m/s2 | 4.4 m/s2 | 22.5 m | no lock |
| 3.1 ms (used here) | 4.4 m/s2 | 4.4 m/s2 | 22.6 m | no lock |
| 1 ms and 0.5 ms | 4.4 m/s2 | 4.4 m/s2 | 22.6 m | no lock |

Nothing about the vehicle changes and CARLA's own dynamics stay in the loop. `scripts/brake_probe.py` reproduces the first and third rows.

## 2. Braking too early

- [UN Regulation 152](https://www.marklines.com/statics/unece/pdf_202006/R152e.pdf) (2020 text), paragraph 5.1.6, asks a system to "avoid autonomous braking in situations where the driver would not recognise an impending collision". Annex 3, Appendix 2 checks this with scenes that must produce no warning and no emergency braking, such as driving between two parked cars 4.5 m apart. The same regulation asks for an emergency braking demand of at least 5.0 m/s2, which is more than the 4.4 m/s2 this simulated car delivers.
- The fuxinnan project counts false braking only on scenes marked as negatives.

Both judge scenes where there is no threat. This project had those already (one of them turned out to be broken, see the README), and a second failure was different: braking far too early for a real but distant threat, which still counted as a pass. So the regression now also limits how early braking may start. Each limit is 0.5 s of closing beyond the earliest point at which the controller would brake with perfect measurements (`scripts/ideal_brake.py`). Applied to earlier batches, it flags the early braking I had found by hand and passes the three good batches of 300 runs.

## 3. Reacting faster to a braking lead

- openpilot's [radar tracker](https://github.com/commaai/openpilot/blob/master/openpilot/selfdrive/controls/radard.py) runs one Kalman filter over lead speed and acceleration, and trusts the acceleration to persist for less time once the lead is clearly speeding up or slowing down. Its radar measures speed directly. This project only has range.
- [Autoware's AEB](https://github.com/autowarefoundation/autoware_universe/blob/main/control/autoware_autonomous_emergency_braking/README.md) does not estimate how hard the lead is braking. It takes a median of recent speed measurements and assumes the obstacle could brake hard when it works out a safe distance.
- Interacting multiple model (IMM) filters run several motion models side by side and weight each by how well it explains the measurements. [IMM-MOT](https://github.com/Ap01lo/IMM-MOT) is an example for lidar tracking.
- Change detection methods such as CUSUM are a standard way to decide that a signal has started behaving differently.

My idea of using two window lengths is a hand-made version of a multiple model estimator. So before it goes near the simulator it will be compared offline against an IMM filter and a CUSUM switch, on recordings from the new baseline.

These rules were written down before looking at any of that data:

1. no braking earlier than the new limits, including with 10 percent of frames dropped;
2. no braking in any recording without a threat;
3. a median first brake on the 2 m/s2 lead no later than the current controller;
4. among those that meet the first three, the earliest command on the 6 m/s2 lead.

Offline replay cannot show how a run would have continued after a different decision, so the winner still has to pass the full regression.

### Outcome

Only the current 1.0 s tracker passed all of the first three rules on 300 recordings from seeds 0 to 29, so nothing changed in the controller and seeds 30 to 59 were not needed to check a winner. The best two window version failed rule 1 only with frames dropped and would have commanded about 50 ms earlier on the hard braking lead. The IMM filter with its calmest settings commanded about 350 ms earlier there, but braked early in a few replays with dropped frames and was later than the current tracker on the gentle braking lead. Its settings and the change detector's used a range noise of 0.3 cm measured on steady following, which leaves out occasional large jumps, so these results judge those settings and not the methods. The README has the table, and `scripts/tracker_screen.py` reproduces it.
