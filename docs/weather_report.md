| Scenario | Runs | Pass | Pass rate | 95% interval | Min gap, mean (range) | First brake, mean | Worst impact |
|---|---|---|---|---|---|---|---|
| CCRs_50_flat | 10 | 10 | 100% | 72% to 100% | 3.1 m (3.1 to 3.2) | 36.1 m | none |
| CCRs_50_flat_fog | 10 | 0 | 0% | 0% to 28% | -0.0 m (-0.0 to -0.0) | 20.1 m | 29 km/h |
| CCRs_50_flat_low_sun | 10 | 10 | 100% | 72% to 100% | 2.8 m (1.8 to 3.5) | 30.4 m | none |
| CCRs_50_flat_night | 10 | 8 | 80% | 49% to 94% | 2.2 m (-0.0 to 4.0) | 27.2 m | 11 km/h |
| CCRs_50_flat_rain | 10 | 10 | 100% | 72% to 100% | 3.4 m (2.2 to 4.6) | 32.7 m | none |
| FP_none_flat | 10 | 10 | 100% | 72% to 100% | none | no brake | none |
| FP_none_flat_fog | 10 | 10 | 100% | 72% to 100% | none | no brake | none |
| FP_none_flat_low_sun | 10 | 10 | 100% | 72% to 100% | none | no brake | none |
| FP_none_flat_night | 10 | 10 | 100% | 72% to 100% | none | no brake | none |
| FP_none_flat_rain | 10 | 10 | 100% | 72% to 100% | none | no brake | none |
| PED_cross_30 | 10 | 0 | 0% | 0% to 28% | -0.1 m (-0.2 to -0.0) | 6.7 m | 17 km/h |
| PED_cross_30_fog | 10 | 0 | 0% | 0% to 28% | -0.1 m (-0.2 to -0.0) | 6.7 m | 16 km/h |
| PED_cross_30_low_sun | 10 | 0 | 0% | 0% to 28% | -0.1 m (-0.2 to -0.0) | 6.6 m | 16 km/h |
| PED_cross_30_night | 10 | 0 | 0% | 0% to 28% | -0.1 m (-0.1 to -0.0) | 6.7 m | 15 km/h |
| PED_cross_30_rain | 10 | 0 | 0% | 0% to 28% | -0.1 m (-0.1 to -0.0) | 6.7 m | 18 km/h |

Expectations not met:
- CCRs_50_flat_fog: pass rate 0% below 90% ({'COLLISION': 10})
- CCRs_50_flat_night: pass rate 80% below 90% ({'COLLISION': 2, 'PASS': 8})
- PED_cross_30: worst impact 17.1 km/h above the 0 km/h limit
- PED_cross_30_fog: worst impact 15.9 km/h above the 0 km/h limit
- PED_cross_30_low_sun: worst impact 15.9 km/h above the 0 km/h limit
- PED_cross_30_night: worst impact 14.8 km/h above the 0 km/h limit
- PED_cross_30_rain: worst impact 18.1 km/h above the 0 km/h limit
