| Scenario | Runs | Pass | Pass rate | 95% interval | Min gap, mean (range) | First brake, mean | Worst impact |
|---|---|---|---|---|---|---|---|
| CURVE_stop_40 | 20 | 20 | 100% | 84% to 100% | 3.2 m (3.2 to 3.3) | 26.2 m | none |
| CURVE_stop_50 | 20 | 20 | 100% | 84% to 100% | 3.2 m (3.2 to 3.4) | 38.1 m | none |
| CUTIN_far | 10 | 10 | 100% | 72% to 100% | 3.3 m (2.7 to 4.3) | 15.0 m | none |
| CUTIN_near | 10 | 0 | 0% | 0% to 28% | -0.0 m (-0.0 to 0.0) | 7.3 m | 37 km/h |
| FP_between_cars | 10 | 10 | 100% | 72% to 100% | none | no brake | none |
| FP_curve_left | 20 | 20 | 100% | 84% to 100% | none | no brake | none |
| FP_curve_right | 20 | 20 | 100% | 84% to 100% | none | no brake | none |
| FP_cutin_faster | 10 | 10 | 100% | 72% to 100% | none | no brake | none |
| FP_ped_side | 10 | 10 | 100% | 72% to 100% | none | no brake | none |
| PED_cross_20 | 10 | 10 | 100% | 72% to 100% | 0.7 m (0.3 to 1.2) | 4.3 m | none |
| PED_cross_30 | 10 | 0 | 0% | 0% to 28% | -0.1 m (-0.1 to -0.0) | 6.8 m | 15 km/h |
| PED_cross_40 | 10 | 0 | 0% | 0% to 28% | -0.2 m (-0.2 to -0.1) | 8.4 m | 29 km/h |
| PED_cross_60 | 10 | 0 | 0% | 0% to 28% | -0.2 m (-0.2 to -0.1) | 11.6 m | 51 km/h |

Expectations not met:
- CUTIN_near: pass rate 0% below 90% ({'COLLISION': 10})
- PED_cross_30: worst impact 14.8 km/h above the 0 km/h limit
- PED_cross_40: worst impact 28.5 km/h above the 25 km/h limit
- PED_cross_60: worst impact 51.2 km/h above the 45 km/h limit
