# Vision-guided manipulator: evaluation assets

Two original evaluation CSVs are preserved byte-for-byte in `data/`
(renamed for clarity). Seed 42 uses the earlier evaluator; seed 43 uses the
revised reset verification and isolated simulation session.

## Regenerate figures
Requires Python 3, NumPy, pandas and Matplotlib. On Ubuntu 24.04:
```bash
sudo apt install python3-numpy python3-pandas python3-matplotlib
python3 analyze_evaluations.py
```
No ROS node, Gazebo, camera or active simulation is required.

The default paths refer to the CSVs shipped with this directory. For paths
outside the directory, use the `--baseline`, `--improved` and `--output` flags.
The figure labels refer to these two runs, and the placement target is fixed at
(0.50, 0.15, 0.27) metres. Adapt them if using another test protocol.

## Interpretation
- End-to-end success includes every attempted trial, including service failures.
- Trial 10 in seed 42 failed at reset; its controller was not attempted.
- Trial 23 in seed 43 returned controller exit code 0, and the observed lift
  was 125.09 mm, but final pose acquisition timed out; placement is unverified.
- Missing measurements remain missing, not zero or assumed successes.
- Localization errors are relative to the logged initial position; both
  coordinates and estimates are rounded in the CSV. Z is constant in these data.
- Placement errors use the fixed destination and final Gazebo measurements.
- Peak lift is sampled, and wall-clock execution time includes startup and pauses.
- These are simulated results for a single known-color cube and fixed setup.
  The changes in outcomes across runs are not a controlled causal result.

## Figure files
01 outcomes; 02 localization error; 03 placement error; 04 execution time;
05 workspace and final placement; 06 signed coordinate errors; 07 error
distributions; 08 camera coordinate agreement; 09 lift.

Use the raw CSVs and the generated summary when writing the final report.
