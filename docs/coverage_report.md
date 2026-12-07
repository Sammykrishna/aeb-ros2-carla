| Scenario | Runs | Pass | Pass rate | 95% interval | Min gap, mean (range) | First brake, mean | Worst impact |
|---|---|---|---|---|---|---|---|
| CURVE_stop_40 | 10 | 5 | 50% | 24% to 76% | 0.4 m (-0.0 to 1.4) | 15.6 m | 14 km/h |
| CURVE_stop_50 | 10 | 0 | 0% | 0% to 28% | -0.0 m (-0.0 to 0.0) | 13.2 m | 37 km/h |
| CUTIN_far | 10 | 10 | 100% | 72% to 100% | 3.3 m (2.7 to 4.3) | 15.0 m | none |
| CUTIN_near | 10 | 0 | 0% | 0% to 28% | -0.0 m (-0.0 to 0.0) | 7.3 m | 37 km/h |
| FP_between_cars | 10 | 10 | 100% | 72% to 100% | none | no brake | none |
| FP_curve_left | 10 | 0 | 0% | 0% to 28% | none | 29.9 m | none |
| FP_curve_right | 10 | 0 | 0% | 0% to 28% | none | 28.0 m | none |
| FP_cutin_faster | 10 | 10 | 100% | 72% to 100% | none | no brake | none |
| FP_ped_side | 10 | 10 | 100% | 72% to 100% | none | no brake | none |
| PED_cross_20 | 10 | 10 | 100% | 72% to 100% | 0.7 m (0.3 to 1.2) | 4.3 m | none |
| PED_cross_30 | 10 | 0 | 0% | 0% to 28% | -0.1 m (-0.1 to -0.0) | 6.8 m | 15 km/h |
| PED_cross_40 | 10 | 0 | 0% | 0% to 28% | -0.2 m (-0.2 to -0.1) | 8.4 m | 29 km/h |
| PED_cross_60 | 10 | 0 | 0% | 0% to 28% | -0.2 m (-0.2 to -0.1) | 11.6 m | 51 km/h |

Expectations not met:
- CURVE_stop_40: worst impact 14.2 km/h above the 0 km/h limit
- CURVE_stop_50: worst impact 37.4 km/h above the 25 km/h limit
- CUTIN_near: pass rate 0% below 90% ({'COLLISION': 10})
- FP_curve_left: pass rate 0% below 100% ({'FALSE_BRAKE': 10})
- FP_curve_right: pass rate 0% below 100% ({'FALSE_BRAKE': 10})
- PED_cross_30: worst impact 14.8 km/h above the 0 km/h limit
- PED_cross_40: worst impact 28.5 km/h above the 25 km/h limit
- PED_cross_60: worst impact 51.2 km/h above the 45 km/h limit
