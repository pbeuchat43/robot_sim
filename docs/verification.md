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

The 225-capture default D455 bend includes both two-sided and one-sided planning. A separate 26-capture recording uses preview pan and odometry off. It exercises detector loss, a hold at the left pan limit and a return to driving on the first supported path. A hand-authored same-course restart checks that a newly started policy forgets the previously measured 1.60 m track width and uses its 0.60 m fallback offset. A separate deadline test expires a detection during pan scoring. [Restart test](../autonomy/test_policy_replay_transitions.py) · [Deadline tests](../autonomy/test_command_output.py)

The motion fixtures preserve consecutive prefixes of 165 and 448 captures. Both reach the first native gravity estimate and exercise the rejection of the following increment. One increment was backward and the other forward. The longer run also covers an injected eight-capture loss of native VIO, a latched stop and a later reanchor. In this replay the supervisor's reanchor decision and the previously issued commands come from the recording.

These tests start downstream of image processing. Comparing two odometry backends requires feeding both the same stereo pairs, IMU samples, timestamps and calibration. The fixture exporters select fields from original Isaac logs and copy expected decisions directly. Each fixture records its source run and a digest. [Command fixture exporter](../autonomy/fixtures/policy_command/export.py) · [Motion fixture exporter](../autonomy/fixtures/motion_screen/export.py)

The shared package runs its own CPU suite with `python -m unittest discover -s tests` from the installed package's checkout. A visual-odometry backend can exercise the same screened session with explicit first-gravity acquisition IDs, unknown telemetry or a new tracking epoch. The Isaac recordings above remain independent oracles for the original desktop binding. [Portable policy API and gravity contract](../../cone_policy/README.md) · [Policy session tests](../../cone_policy/tests/test_session.py)
