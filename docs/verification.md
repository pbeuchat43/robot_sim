# Verifying changes in robot_sim

Run these commands from the simulator repository root. Choose the check that exercises the change.

| Change | Check | What it covers |
| --- | --- | --- |
| Deployment or component pins | `./setup/verify_sources.py` | Compares the five sibling checkouts, including uncommitted changes, with the deployment commit and its component manifest. |
| Policy defaults | `.local/export-tools/venv/bin/python -m unittest discover -s autonomy -p test_policy_parameters.py` | Exercises profile loading, overrides and their effects on policy and launcher behavior. Use Python with NumPy and SciPy. |
| Capture-to-command timing | `python3 -m unittest discover -s autonomy -p test_command_timing.py` | Exercises the command timing rules with synthetic inputs. |
| ROS image and depth conversion | `./setup/with-detector.sh python -m unittest discover -s perception -p test_adapter.py` | Exercises capture conversion using the workstation detector environment. |
| Vehicle geometry | `.local/cad/venv/bin/python -m unittest discover -s models` | Checks the authored vehicle models in the workstation OpenUSD environment. |

For a closed-loop change, run `./autonomy/run.py` after [workstation setup](../README.md#workstation-setup) and the [cone engine and odometry setup](../README.md#drive-the-cone-course-autonomously). The launcher prints its run directory under `.local/runs/`. Inspect `setup.json` for the resolved settings and source identities, `frames.jsonl` for individual decisions, and `verification.json` for the verdict and measured clearances. Exercise the affected course or mode as well when the default bend does not cover it. [Launcher baseline](../README.md#autonomous-launcher-baseline) · [Policy tutorial](cone-policy-tutorial.md)

The evaluator uses the surveyed course and simulated vehicle pose to score decisions made from sensor data. Report simulated capture cadence separately from elapsed workstation time. A passing drive establishes the result for that simulated configuration. Physical driving accuracy requires measurements on the car. [Drive evaluation](../autonomy/evaluate.py)

## Replay the policy before changing implementations

From a fresh checkout, install the sibling package with `python -m pip install ../cone_policy` in the CPU test environment, or run `./setup/install_policy.sh` on the configured Isaac workstation. The replays run with Python 3.12, NumPy and SciPy. The fixtures contain the inputs and the decisions recorded by the original implementation. The command replays drive the installed package through `PolicySession.step()` using the parameter snapshot shipped with each drive and cover operation with optional pickup recovery and previous-path continuation disabled.

```bash
python -m unittest discover -s autonomy -p 'test_*replay*.py'
python -m unittest discover -s autonomy -p test_command_output.py
```

| Boundary | Inputs supplied by the test | What must agree |
| --- | --- | --- |
| Screened motion and observed cones → issued commands | Chassis-frame cone points, screened motion (or explicit odometry-off mode), capture period, detector age, estimated pan angle and camera field of view | Captures, states, reasons, ordered gates or boundary IDs, and pan search phases match exactly. Path coordinates, remembered width, and speed (m/s), steering (rad) and normalized pan commands match within an absolute `1e-8`. [Command replay](../autonomy/test_policy_command_replay.py) |
| Native VIO → screened motion | Native increments and tracker metadata, exposure stamps, gyro samples in the motion screen's frame, fresh cone observations, previous issued commands and recorded reanchor events | The selected motion source, validity, rejection reason and stop state match for each capture. Accepted chassis increments match within an absolute `1e-8` in metres and radians. [Motion replay](../autonomy/test_motion_screen_replay.py) |

The 225-capture default D455 bend includes both two-sided and one-sided planning. A separate 26-capture recording uses preview pan and odometry off. It exercises detector loss, a hold at the left pan limit and a return to driving on the first supported path. The original recording is preserved. The [Off expectations](../autonomy/fixtures/policy_command/search_current_exposure.json.gz) were independently reproduced by evaluating each recording input with the tested current-exposure, straight-entry planner. The corrected policy resumes preview and drive on capture 25. A hand-authored same-course restart checks that a newly started policy forgets the previously measured 1.60 m track width and uses its 0.60 m fallback offset. A separate deadline test expires a detection during pan scoring. [Restart test](../autonomy/test_policy_replay_transitions.py) · [Deadline tests](../autonomy/test_command_output.py)

The motion fixtures preserve consecutive prefixes of 165 and 448 captures. Both reach the first native gravity estimate and exercise the rejection of the following increment. One increment was backward and the other forward. The longer run also covers an injected eight-capture loss of native VIO, a latched stop and a later reanchor. In this replay the supervisor's reanchor decision and the previously issued commands come from the recording.

These tests start downstream of image processing. Comparing two odometry backends requires feeding both the same stereo pairs, IMU samples, timestamps and calibration. The fixture exporters select fields from original Isaac logs and copy expected decisions directly. Each fixture records its source run and a digest. [Command fixture exporter](../autonomy/fixtures/policy_command/export.py) · [Motion fixture exporter](../autonomy/fixtures/motion_screen/export.py)

The shared package runs its own CPU suite with `python -m unittest discover -s tests` from the installed package's checkout. A visual-odometry backend can exercise the same screened session with explicit first-gravity acquisition IDs, unknown telemetry or a new tracking epoch. The Isaac recordings above remain independent oracles for the original desktop binding. [Portable policy API and gravity contract](../../cone_policy/README.md) · [Policy session tests](../../cone_policy/tests/test_session.py)


## Classroom policy checks

The footprint diagnostic and gate-path refactor were compared with the `cdde92a` policy baseline. Replaying 2,805 archived captures across seven drives produced identical pre-existing planner fields, pan records and issued commands. Sixty generated closed-loop courses (ten each for chicanes, single rows, alternating rows, forks, hairpins and displaced cones) reproduced all 20,472 issued commands. These comparisons exercise policy behavior with the same inputs or generated sensor noise. Freshly rendered comparison runs exercise the detector and native VIO as well. [Classroom handover runs and trajectories](classroom-handover.md)

The package suite exercises corrected-batch retry at each position in an eight-sample IMU batch, malformed calibration at startup and epoch change, nonfinite-gyro stopping, and classified footprint vetoes. A separate replay of 43,009 archived IMU samples from 13 drives produced identical pan-corrected values to the baseline implementation. [IMU input tests](../../cone_policy/tests/test_imu_contract.py) · [Footprint tests](../../cone_policy/tests/test_footprint_diagnostics.py)

On the stock bend, the detector matched all 225 captures and all launch checks passed. On the regular S-course, a forced VIO loss stopped the car before a scripted pickup moved it 1.50 m along the course. With supervised recovery enabled, pursuit-preview issued zero wheel drive during handling, resumed 0.50 s after set-down and advanced 7.00 m. The high hold had an independently usable row for only 9 frames (0.30 s), short of the scorer’s 0.50 s visibility requirement. The test with a fixed, forward-facing camera and search disabled passed all checks. The row was visible for 39 high-hold frames, drive remained zero during handling, and the car resumed after 0.47 s and drove 7.03 m. Both restart times are simulated actuator times. [Bare bend](../.local/runs/autonomy-20261201T162000Z-oa3m6yp7/verification.json) · [Pursuit-preview pickup](../.local/runs/autonomy-20261201T162039Z-py_p45gm/verification.json) · [Fixed-camera pickup control](../.local/runs/autonomy-20261201T162215Z-l_jycexc/verification.json)

The isolated native stereo VO test passed. The native VIO IMU-perturbation test missed its forward-motion threshold on its first run (18.0 mm measured, 20 mm required). All four repeats passed, alternating the published and candidate wheels. That test feeds synthetic stereo and IMU directly to cuVSLAM. Its run-to-run variation remains relevant when interpreting the native estimator tests. [Native VIO test](../autonomy/test_inertial_odometry.py)

## D455 closed-loop odometry backend checks

These December 1, 2026 runs used the normal autonomous launcher on the D455 bend, with a 30 Hz simulation clock, the limited plant and pursuit-preview pan. Each run rendered its own stereo images in response to its issued commands. The counts in the motion column cover consecutive chassis increments. Position error compares the final integrated pose against the simulated vehicle. The exact-input replay study feeds both estimators the same images and inertial samples. [Replay evidence](odometry-replay-results.json)

| Mode and backend | Captures | Matched detections | Valid motion intervals | Final planar error (mm) | Final world x (m) | Course checks |
|---|---:|---:|---:|---:|---:|---|
| Desktop reference VIO | 225 | 225 | 224/224 | 4.30 | 6.019 | Pass |
| Isaac ROS VIO | 225 | 225 | 224/224 | 10.94 | 6.019 | Pass |
| Isaac ROS VO | 225 | 225 | 223/224 | 11.35 | 6.002 | Pass |
| Off | 225 | 225 | — | — | 4.317 | Progress gate missed |
| Off, extended | 350 | 350 | — | — | 6.398 | Pass |

Both 225-capture VIO drives published 1,693 IMU measurements. Each delivered 224 native increments and held the first command for initialization. Neither reported native gravity during this short bend. The odometry-off drives launched the detector alone alongside Isaac and the controller. Off mode passed the capture, command and safety checks at 225 captures. It reached the 5 m progress gate in the extended run.

The local run directories under `.local/runs` use the prefix `autonomy-20261201T` and these suffixes in table order, `031112Z-igl1yht2`, `031952Z-v3xq4w2o`, `031601Z-rmdofnym`, `031641Z-jeqz1kfk`, `031741Z-tt0ctz7y`. Each contains the resolved settings, policy snapshot, source hashes and scored `verification.json`. The ROS VIO build manifest SHA256 is `c155ecaa560876a9a4c65ef8fed71626b9e8a01b7adf370516b3df0a2fd253b8`. Isaac Sim reported `6.2.0-rc.14+release.52805.02189a84.gl`.

With the coordinated component pins, a bare launch and an explicit ROS launch from the installed default prefix each passed all 14 checks over 225 captures. Both supplied 224 consecutive chassis increments. Final planar error was 5.73 mm on desktop and 9.80 mm on ROS. The installed ROS manifest SHA256 was `e8cdcbf1d4238c67757f940435aae13532933a4ff02a54e0a1794b9bb4d0cd56`. [Desktop verification](../.local/runs/autonomy-20261201T032644Z-4oxvg6aw/verification.json) · [ROS verification](../.local/runs/autonomy-20261201T033344Z-e6terg5q/verification.json)

Reproduce these runs after installing the D455 simulator, controller interfaces, desktop binding and instrumented workstation ROS prefix. Add `--candidate-odometry` when qualifying a different revision of the odometry component.

```bash
./autonomy/run.py
./autonomy/run.py --odometry-backend isaac-ros
./autonomy/run.py --odometry vo --odometry-backend isaac-ros
./autonomy/run.py --odometry off
./autonomy/run.py --odometry off --frames 350
```
