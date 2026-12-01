# Repository guidance

Follow the [Lucid Conduct naming conventions](../robot_runtime/docs/naming-conventions.md) when introducing or reviewing names.

`robot_sim` owns the Isaac Sim models, sensor adapters, driving experiments and verification tools for the campus Slash. The cone policy currently lives in this checkout. Start with the [launcher baseline](README.md#autonomous-launcher-baseline), the [policy tutorial](docs/cone-policy-tutorial.md) or the [manual driving guide](manual/README.md), according to the change.

## Development and releases

- Use `dev` as the default checkout and the base for feature and maintenance branches. Make intermediate commits as useful. After the user confirms the work is finished, squash each completed feature into `dev` with a message that describes its outcome.
- Verify the integrated contents and any published heads before removing the completed branches and their temporary worktrees or clones. Preserve unrelated work. The squash on `dev` is the lasting record of the feature.
- Reserve `main` for separately agreed, verified release milestones. Merge the verified `dev` revision into `main` with its history intact, tag the release on `main`, then synchronize `dev` with that tagged commit before continuing development.

## Policy and integration

- Keep policy inputs available on the car. Preserve capture identity, acquisition time, calibration and coordinate frames when matching detections, stereo images and IMU data. Use issued commands when estimating pan angle. Keep surveyed cones and simulator vehicle pose on the simulation and scoring side of this boundary.
- Keep fixed policy settings in the grouped [parameter profile](autonomy/policy_parameters.toml). When a default changes, update the launcher baseline and identify the profile actually used in comparisons. Preserve the original settings and outcomes of archived studies.
- The [deployment pin](deployment.commit) selects the sibling `robot_deployment` manifest. Coordinate changes to shared camera, detector, odometry or runtime contracts and their source pins with the owning repositories. The [collection architecture](../robot_runtime/docs/research-platform-architecture.md) describes their responsibilities.
- Use the [verification guide](docs/verification.md) to select checks for the change. Report the source revisions, resolved settings and evidence relevant to a result. Distinguish simulation time, workstation wall time and measurements from the physical car.
- Keep machine-local installations, weights, engines and raw runs under the ignored `.local/`. Preserve unrelated runs. Exclude credentials, private imagery and private device data from committed evidence. Project-owned material uses the MIT license, copyright Paul N. Beuchat. Preserve the provenance of reused assets. [License](LICENSE) · [Third-party notices](NOTICE.md)

Use camera model names when committing bench evidence. Keep physical unit serials, USB device paths, raw factory dumps and identifying label artwork in local records.
