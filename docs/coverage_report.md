| Scenario | Runs | Pass | Pass rate | 95% interval | Min gap, mean (range) | First brake, mean | Worst impact |
|---|---|---|---|---|---|---|---|
| CURVE_stop_40 | 10 | 6 | 60% | 31% to 83% | 0.5 m (-0.0 to 2.2) | 15.8 m | 14 km/h |
| CURVE_stop_50 | 10 | 0 | 0% | 0% to 28% | -0.0 m (-0.0 to 0.0) | 13.4 m | 37 km/h |
| CUTIN_far | 10 | 10 | 100% | 72% to 100% | 3.1 m (2.0 to 3.7) | 14.8 m | none |
| CUTIN_near | 10 | 0 | 0% | 0% to 28% | -0.0 m (-0.0 to -0.0) | 7.6 m | 37 km/h |
| FP_between_cars | 10 | 10 | 100% | 72% to 100% | none | no brake | none |
| FP_curve_left | 10 | 0 | 0% | 0% to 28% | none | 30.7 m | none |
| FP_curve_right | 10 | 0 | 0% | 0% to 28% | none | 27.6 m | none |
| FP_cutin_faster | 10 | 10 | 100% | 72% to 100% | none | no brake | none |
| FP_ped_side | 10 | 10 | 100% | 72% to 100% | none | no brake | none |
| PED_cross_20 | 10 | 10 | 100% | 72% to 100% | 0.7 m (0.2 to 1.2) | 4.3 m | none |
| PED_cross_30 | 10 | 0 | 0% | 0% to 28% | -0.1 m (-0.1 to -0.0) | 6.9 m | 15 km/h |
| PED_cross_40 | 10 | 0 | 0% | 0% to 28% | -0.2 m (-0.2 to -0.0) | 8.9 m | 27 km/h |
| PED_cross_60 | 10 | 0 | 0% | 0% to 28% | -0.2 m (-0.2 to -0.0) | 13.3 m | 48 km/h |

Expectations not met:
- CURVE_stop_40: worst impact 14.5 km/h above the 0 km/h limit
- CURVE_stop_50: worst impact 37.4 km/h above the 25 km/h limit
- CUTIN_near: pass rate 0% below 90% ({'COLLISION': 10})
- FP_curve_left: pass rate 0% below 100% ({'FALSE_BRAKE': 10})
- FP_curve_right: pass rate 0% below 100% ({'FALSE_BRAKE': 10})
- PED_cross_30: worst impact 15.1 km/h above the 0 km/h limit
- PED_cross_40: worst impact 26.6 km/h above the 25 km/h limit
- PED_cross_60: worst impact 47.8 km/h above the 45 km/h limit
