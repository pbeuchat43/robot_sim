# Physical cameras for the Slash

These four Isaac Sim assets use the calibration captured from each physical bench unit in November 2026. They share the measured mount pose. Selecting a camera swaps the housing, the RGB and rectified stereo projections, the optical frames and the IMU calibration.

| Model ID and standalone USD | Detector RGB and aligned optical Z | Left and right mono for VO/VIO | Accelerometer / gyro |
|---|---:|---:|---:|
| [`d455`](d455/sensor.usda) | 1280 × 720 | 640 × 480 | 100 / 200 Hz |
| [`oak-d-pro-ff`](oak-d-pro-ff/sensor.usda) | 1280 × 720 | 640 × 400 | 200 / 200 Hz |
| [`oak-d-pro-ff-97`](oak-d-pro-ff-97/sensor.usda) | 1280 × 720 | 640 × 400 | 200 / 200 Hz |
| [`zed-2i`](zed-2i/sensor.usda) | 1280 × 720 (left eye) | 1280 × 720 | 400 / 400 Hz |

Open [the Slash](../slash_campus.usda), select `/Robot/front_camera_mount` and set the `cameraModel` variant. Under the mount, the detector camera is `front_camera_optical/Camera`, the stereo eyes are `front_camera_left_optical/Camera` and `front_camera_right_optical/Camera`, and the inertial frame is `front_camera_imu`. The autonomous VIO launcher generates and publishes samples in that frame. All on-car lever arms are relative to the stereo midpoint. The nominal `generic` variant remains available for the historical runs.

Run the selected scenario from the repository root.

```bash
./perception/run.sh campus --camera-model d455 --fps 4
./perception/run.sh cones --camera-model oak-d-pro-ff-97 --fps 4
./autonomy/run.py --course bend --odometry vio --camera-model zed-2i
.local/isaac-sim-6.2.0/python.sh perception/verify_camera_models.py --output .local/runs/camera-check
```

The camera check changes variants on one car, renders three surveyed targets in every RGB and stereo view and writes the images, a housing comparison and `projection.json`. In Isaac Sim 6.2 on the RTX 4090, the largest error over 36 target projections was 0.493 px in RGB, 0.606 px in depth and 0.013 mm in median optical Z. The acceptance limits are 2 px and 4 mm. These errors measure consistency with the simulated geometry.

Each variant also drove the same 6.17 m bend at a requested 0.5 m/s and 12 Hz. Each run matched 150/150 cone detector results to their exact camera frames, accepted 149/149 VIO motion estimates and cleared every cone. Host capture rate ranged from 11.83 to 11.90 Hz. The short drives ended before cuVSLAM exported a native gravity estimate.

| Variant | RMS distance from centerline | VIO endpoint position error | IMU samples registered |
|---|---:|---:|---:|
| D455 | 47.8 mm | 1.09 mm | 2,683 |
| OAK-D Pro FF | 50.4 mm | 5.49 mm | 2,683 |
| OAK-D Pro FF-97 | 49.9 mm | 7.57 mm | 2,683 |
| ZED 2i | 47.3 mm | 7.33 mm | 5,366 |

The same four profiles have also been compared at a requested 30 Hz on the cone courses. [Host timing, adaptive laps and technical circuit results](../../docs/camera-course-comparison.md)

## Bench records

The public records use the simulator model names as aliases for the four physical cameras. Fields called `serial`, `serial_number` or `mxid` contain these aliases. The camera intrinsics, stereo transforms and IMU calibration retain their measured values.

| Physical camera | Simulator alias | Calibrated stereo baseline | Calibration for the tested stream | Raw run under `.local/runs/` |
|---|---|---:|---|---|
| RealSense D455 | d455 | 95.051 mm | [Projector-off motion profile](d455/tested-profile.json) · [bench summary](d455/characterization.json) | `d455-usb3-20261125T231126Z` |
| OAK-D Pro fixed focus, A00565 | oak-d-pro-ff | 75.166 mm | [Adjusted exposure profile](oak-d-pro-ff/tested-profile.json) · [bench summary](oak-d-pro-ff/characterization.json) | `oak-ff-20261125T234916Z` |
| OAK-D Pro fixed focus, FF-97 | oak-d-pro-ff-97 | 75.117 mm | [Auto-exposure profile](oak-d-pro-ff-97/tested-profile.json) · [bench summary](oak-d-pro-ff-97/characterization.json) | `oak-ff97-20261126T003835Z` |
| Stereolabs ZED 2i | zed-2i | 119.894 mm | [Native HD720 stereo and IMU geometry](zed-2i/native-stationary-40s/geometry.json) · [timing](zed-2i/native-stationary-40s/timing-audit.json) · [bench summary](zed-2i/characterization.json) | `zed2i-20261126T033411Z` |

## Using the bench data

- **D455.** The tested profile includes 640 × 480 rectified infrared and depth, separate 1280 × 720 RGB calibration, depth scale, exposure timing convention and optical/IMU transforms. The RGB focal length varied slightly between acquisitions. Use the intrinsics and transforms from the same run. The [inventory](d455/inventory.json) covers the advertised modes and firmware.
- **OAK-D Pro.** Both units delivered 640 × 400 stereo and 1280 × 720 color with color-aligned depth. The A00565 has an IMX378 and BMI270. Its adjusted test used 10 ms/ISO 100 on the stereo eyes. The FF-97 has an OV9782 and BNO086. Its test used native stereo auto-exposure and the left camera as frame-sync master. These are bench configurations. The public SDK inventory describes the stereo rectification. On the FF-97, an independent fit changed estimated metric depth appreciably. Preserve the unit calibration and treat absolute scale as provisional pending an independent reference. [FF-97 landmark analysis](oak-d-pro-ff-97/guided-motion-bn2iRtRk/tracking-hardware/landmark-assessment.json)
- **ZED 2i.** The native SDK geometry supplies raw and rectified 1280 × 720 intrinsics, the IMU-to-left-camera transform and nominal IMU noise parameters. Use the run-specific geometry for native depth. The timing audit includes the delivered rates on the SDK clock. [Same-frame depth-mode comparison](zed-2i/svo-depth-comparison/detector-comparison.json)

Each `tested-profile.json` retains selected fields from the named acquisition packet and its SHA-256. The public JSON records retain the simulation inputs and selected bench results. The original EEPROM dumps and device-specific factory file stay with the local bench records. Paths embedded in the original summaries refer to that run. Full-rate sensor streams, images, SVO and replay outputs are under `.local/runs/` on the workstation. Read the transform direction, matrix storage order, units, timestamp convention and raw/rectified designation in the corresponding file before using it in USD or ROS.

## Housing and mount

| Housing | Manufacturer reference |
|---|---|
| D455 | 124 mm wide, 29 mm high and 26 mm deep. Figure 10-12 shows the optical and mechanical datums. [RealSense drawing](https://www.realsenseai.com/wp-content/uploads/2026/03/RealSense-D400-Series-Datasheet-Mar-2026.pdf) · [CAD downloads](https://dev.realsenseai.com/docs/stereo-depth-camera-d400/#cad-files) |
| Both USB OAK-D Pro units | The standard enclosure is 97 × 29.5 × 22.9 mm. The manufacturer specifies aluminum and a Gorilla Glass front. Both units use this housing with their individual sensor frames. [Enclosure STEP](https://github.com/luxonis/oak-hardware/tree/master/DM9098_OAK-D-Pro/Mechanical) · [Dimensions, variants and photos](https://checkout.luxonis.com/products/oak-d-pro) |
| ZED 2i | The manufacturer supplies a 175.3 × 30.3 × 43.1 mm housing drawing and STEP. The 3D catalog supplies a generic exterior solid. The separate detailed assembly from the specifications page labels its lenses as the narrow 4.6 mm version. This unit's 2K calibration (1067.98 px × 2 µm ≈ 2.14 mm) indicates the wide 2.1 mm lens. The owner's photograph confirms the 2i - P factory polarizer. The public model uses the recorded optics. [Stereolabs specifications, drawing and STEP](https://docs.stereolabs.com/docs/products/cameras/zed/specifications) · [Appearance reference](https://www.stereolabs.com/store/products/zed-2i) |

The manufacturer files are cached on the workstation under `.local/camera-cad/`. The [CAD inventory](housing-cad.json) records source URLs, hashes and geometry checks. The RealSense archive supplies a SolidWorks part, with a separate verified STL mesh from its ROS package. Use `DM9098Pro_enclosure.stp` for the OAKs and the single-solid `ZED 2i.step` from the [Stereolabs 3D catalog](https://www.stereolabs.com/3dmodels) for the ZED exterior.

The [converted housings](housings/README.md) include materials, optical-datum assumptions, source references and rebuild instructions. The two OAKs share the outer case and retain their own calibration.

The photographed OAK-D Pro mounts forward of a vertical pan shaft between the two mast cheeks. The stationary ServoBlock supports an 8 mm round shaft. A Sonic Hub clamps around the shaft and carries the horizontal foot of the L-bracket. Its upright leg holds the 6 mm MDF plate. Two black spacers tilt the camera toward the ground. The shaft, hub, bracket, plate, spacers and camera turn together. [Fitted vehicle USD](../slash_campus_oak.usda) · [Rendered close-up](../../docs/slash-campus-camera-mount.png)

| goBILDA part | Geometry used for the mount |
|---|---|
| ServoBlock 3202-0001-2503 | Standard-size servo, 25-tooth spline, 8 mm shaft and an upper bearing on a 32 mm square mounting pattern. [Manufacturer drawing](https://www.gobilda.com/content/spec_sheets/3202-0001-2503_spec-sheet.pdf) |
| Sonic Hub 1309-0016-0008 | Split aluminium clamp, 8 mm bore and 16 mm mounting pattern. [Manufacturer drawing](https://www.gobilda.com/content/spec_sheets/1309-0016-0008_spec_sheet.pdf) |
| Steel L-bracket 1141-0001-0001 | Two perpendicular round-ended legs in 2.5 mm steel, with a 14 mm center bore and surrounding mounting holes. [Manufacturer drawing](https://www.gobilda.com/content/spec_sheets/1141-0001-0001_spec_sheet.pdf) |

At neutral, the owner places the stereo midpoint 80 mm ahead of the rear axle and 340 mm above ground, looking forward and 20° down. The model assumes zero lateral offset and roll. The photos put the shaft axis approximately 55 mm behind the midpoint, or 25 mm ahead of the rear axle. At +60° of pan the midpoint moves about 48 mm left and 28 mm aft of its neutral position.

The MDF plate is modeled as 88 × 32 × 6 mm. Its thickness comes from the owner. The outline, spacer shapes and pan radius are estimates from the photos. The two end mounts align with the 75 mm spacing of the rear bosses in the Luxonis enclosure CAD. A direct horizontal measurement from shaft center to stereo midpoint at neutral would refine the pan radius. The fitted USD selects the A00565 calibration for display. Both OAK variants use the same enclosure and mounting geometry. The other cameras use illustrative adapters. The deeper ZED housing uses a rear-facing L-bracket to clear its fins.

## Sensor behavior and regeneration

The detector receives a rectified color pinhole image and ideal, registered optical Z from RTX geometry. Stereo odometry receives synchronized grayscale views. Occlusion holes, projector patterns, vendor depth filtering, camera-specific auto-exposure, polarization-dependent glare and physical range noise require additional modeling. D455 RGB is an ideal undistorted output at its recorded color intrinsics. The OAK stereo grids use the saved camera parameters and OpenCV rectification. The ZED left grayscale and color views share a projection.

The IMU model uses factory orientation and translation, gravity, specific force and angular velocity from the simulated motion. The D455 updates acceleration at 100 Hz and holds it between updates on its 200 Hz combined IMU stream. The ZED profile uses the SDK noise densities and random walk. The D455 and both OAKs use the simulator's provisional noise parameters. All four use provisional initial bias. Long-term drift and the actual adapter-specific mount corrections remain unmeasured.

The checked-in [rig parameters](rigs.json) and assets can be loaded directly. To regenerate them from the saved bench records, use Python with NumPy and OpenCV for the first command, and OpenUSD for the second. Source CAD is only needed to rebuild the housing meshes.

```bash
.local/export-tools/venv/bin/python models/build_camera_profiles.py
.local/cad/venv/bin/python models/build_slash_campus.py
.local/cad/venv/bin/python -m unittest discover -s models
```
