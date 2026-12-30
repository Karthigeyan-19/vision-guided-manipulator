# Vision-guided pick-and-place: evaluation summary

Results computed from the supplied trial-level CSVs. No missing values imputed.

| Metric | Seed 42 / v1 | Seed 43 / v2 |
|---|---:|---:|
| Attempted trials | 10 | 23 |
| Verified successes | 9 | 22 |
| Verified success rate | 90.00% | 95.65% |
| Localization, samples | 9 | 23 |
| Localization, mean | 1.473 mm | 1.517 mm |
| Localization, sample SD | 0.270 mm | 0.223 mm |
| Localization, maximum | 1.836 mm | 1.860 mm |
| Localization, RMSE | 1.495 mm | 1.533 mm |
| Placement, samples | 9 | 22 |
| Placement, mean | 0.869 mm | 0.818 mm |
| Placement, sample SD | 0.326 mm | 0.306 mm |
| Placement, maximum | 1.358 mm | 1.327 mm |
| Placement, RMSE | 0.921 mm | 0.871 mm |
| Measured lift, samples | 9 | 23 |
| Measured lift, mean | 125.031 mm | 125.063 mm |
| Measured lift, sample SD | 0.195 mm | 0.103 mm |
| Measured lift, maximum | 125.170 mm | 125.121 mm |
| Execution time, samples | 9 | 23 |
| Execution time, mean | 25.536 s | 25.574 s |
| Execution time, sample SD | 1.173 s | 3.212 s |
| Execution time, maximum | 27.530 s | 39.503 s |

## Recorded unsuccessful trials

- **Seed 42 / v1, trial 10:** Cube reset failed: Service call timed out. 
- **Seed 43 / v2, trial 23:** EVALUATION_ERROR. Command '['gz', 'model', '-m', 'pick_cube', '--pose']' timed out after 5 seconds

## Interpretation
- Trial 10 (v1) did not run because cube reset timed out.
- Trial 23 (v2) localized and lifted the cube; controller exit code 0, but final pose query timed out. Final placement remains unverified.
- All results are for one green cube, fixed geometry and placing target, simulated physics, and overhead RGB-D HSV segmentation.
- Logged estimates and initial coordinates are rounded; use the recorded start rather than claiming independent metrology.
- Peak lift is a sampled measurement. Timing is wall-clock duration and includes programmed pauses and startup.
- The configurations differ; the difference in success rates is descriptive, not a controlled causal comparison.
- Seed 43 v2 has 21 first-attempt resets and two second-attempt resets; one verified by pose without an acknowledgement.
- These samples support a portfolio demonstration, not a general guarantee of physical manipulation performance.
