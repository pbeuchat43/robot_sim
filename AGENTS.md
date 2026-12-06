# Repository guidance

Follow the [Lucid Conduct naming conventions](../robot_runtime/docs/naming-conventions.md) when introducing or reviewing names.

Use the [code structure and control flow guide](../robot_runtime/docs/code-structure-and-control-flow.md) ([GitHub copy](https://github.com/pbeuchat43/robot_runtime/blob/dev/docs/code-structure-and-control-flow.md)) when organizing implementation code.
Use the [interface ownership and behavioral contracts guide](../robot_runtime/docs/interface-ownership-and-behavioral-contracts.md) ([GitHub copy](https://github.com/pbeuchat43/robot_runtime/blob/dev/docs/interface-ownership-and-behavioral-contracts.md)) when defining or changing a public interface.
Follow the [tests and verification guide](../robot_runtime/docs/tests-and-verification.md) ([GitHub copy](https://github.com/pbeuchat43/robot_runtime/blob/dev/docs/tests-and-verification.md)) when choosing checks, maintaining tests, or retaining verification evidence.
Follow the [ROS 2 node repository guide](../robot_runtime/docs/ros-node-repositories.md) ([GitHub copy](https://github.com/pbeuchat43/robot_runtime/blob/dev/docs/ros-node-repositories.md)) when adding or changing a ROS node, launch file, or ROS parameter file.

`robot_sim` owns the Isaac Sim models, sensor adapters, driving experiments and verification tools for the campus Slash. The portable policy lives in the sibling `cone_policy` repository. Install it with `./setup/install_policy.sh` after changing its code or profile. Start with the [launcher baseline](README.md#autonomous-launcher-baseline), the [policy tutorial](docs/cone-policy-tutorial.md) or the [manual driving guide](manual/README.md), according to the change.

## Development and releases

Follow the shared [repository setup and release guide](../robot_runtime/docs/repository-setup-and-releases.md) ([GitHub copy](https://github.com/pbeuchat43/robot_runtime/blob/dev/docs/repository-setup-and-releases.md)) for branching, integration and releases.

## Policy and integration

- Keep policy inputs available on the car. Preserve capture identity, acquisition time, calibration and coordinate frames when matching detections, stereo images and IMU data. Use issued commands when estimating pan angle. Keep surveyed cones and simulator vehicle pose on the simulation and scoring side of this boundary.
- Keep fixed policy settings in the grouped [parameter profile](../cone_policy/src/cone_policy/policy_parameters.toml). When a default changes, update the launcher baseline and identify the profile actually used in comparisons. Preserve the original settings and outcomes of archived studies.
- The [deployment pin](deployment.commit) selects the sibling `robot_deployment` manifest. Coordinate changes to shared camera, detector, odometry or runtime contracts and their source pins with the owning repositories. The [collection architecture](../robot_runtime/docs/research-platform-architecture.md) describes their responsibilities.
- Use the [verification guide](docs/verification.md) to select checks for the change. Report the source revisions, resolved settings and evidence relevant to a result. Distinguish simulation time, workstation wall time and measurements from the physical car.
- Keep machine-local installations, weights, engines and raw runs under the ignored `.local/`. Preserve unrelated runs. Exclude credentials, private imagery and private device data from committed evidence. Project-owned material uses the MIT license, copyright Paul N. Beuchat. Preserve the provenance of reused assets. [License](LICENSE) · [Third-party notices](NOTICE.md)

Use camera model names when committing bench evidence. Keep physical unit serials, USB device paths, raw factory dumps and identifying label artwork in local records.
