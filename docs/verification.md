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
