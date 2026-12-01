# Notices and provenance

Project-owned code and documentation are copyright 2026 Paul N. Beuchat and use the [MIT license](LICENSE). The following records identify third-party material used in the simulator.

- **Camera housings.** The converted D455, OAK-D Pro and ZED 2i housing meshes use manufacturer geometry from RealSense, Luxonis and Stereolabs, respectively. The fitted Slash STEP assembly also incorporates Luxonis enclosure geometry. The housing inventory records the upstream files and SHA-256 digests. Preserve those attributions with derived assets. [Housing conversions](models/cameras/housings/README.md) · [CAD inventory](models/cameras/housing-cad.json)
- **Detector models.** The workstation builds its engine from the detector model selected by the deployment manifest. The detector repository maintains model provenance and licensing notices for the cone and COCO profiles. [Deployment revision](deployment.commit) · [Detector notices](../rgbd_object_detector/NOTICE.md)
- **Simulation and visual odometry.** The workstation setup obtains NVIDIA Isaac Sim and cuVSLAM as separate dependencies. Their distributions carry their own terms. [Isaac Sim installer](setup/install_isaac.sh) · [Odometry installer](autonomy/install_odometry.sh)

The public camera profiles use model names in place of hardware identifiers. The stored intrinsics, extrinsics and IMU parameters retain their calibrated values. Original factory dumps and identifying label artwork are held locally. [Camera profiles](models/cameras/README.md)
