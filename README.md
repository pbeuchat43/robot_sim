# Campus robot simulation

This repository runs the campus robot's existing Jazzy perception stack against Isaac Sim on an x86-64 NVIDIA workstation. The first scenario is a procedural stop sign seen by a single rectified RGB-D camera.

## Workstation setup

Place this checkout beside `robot_deployment`, `robot_runtime`, `rgbd_camera`, `rgbd_object_detector`, and `visual_odometry`. [deployment.commit](deployment.commit) selects the deployment revision. Its committed `sources.json` supplies the component revisions and model identity. Run these commands from this checkout.

```bash
./setup/verify_sources.py
./setup/install_isaac.sh
./setup/check_isaac.sh
./setup/install_detector.sh
./setup/export_model.sh
./setup/build_engine.sh
```

The setup targets Ubuntu 24.04 x86-64 with Python 3.12, Git, wget, unzip, and an RTX 4090 with a working NVIDIA driver. Downloads, build outputs, model weights and engines live in the ignored `.local/` directory. Run the GPU steps in a host session with access to the GPU. The initial stock scene load needs access to NVIDIA's asset service. Kit also maintains its own user caches. Set `ISAAC_SIM_ROOT` to select an existing 6.2 installation for the checks and perception run.

The workstation uses a local RoboStack Jazzy environment, a source build of the selected ROS interfaces and detector, CUDA 13.2 and TensorRT 10.16.1.11 for x86-64. The engine builder verifies the ONNX hash and records the GPU, architecture, runtime versions and engine hash in `.local/models/coco.engine.json`. The upstream detector repository provides the COCO descriptor, exporter and model licensing notices. [NVIDIA 6.2 download](https://docs.isaacsim.omniverse.nvidia.com/6.2.0/installation/download.html) · [Compatibility Checker and Test Kit](https://docs.isaacsim.omniverse.nvidia.com/6.2.0/installation/install_workstation.html) · [Detector model profiles](../rgbd_object_detector/docs/model-profiles.md) · [Model notices](../rgbd_object_detector/NOTICE.md)

## Run the perception test

```bash
./perception/run.sh
```

The launcher prints a new directory under `.local/runs/` containing process logs, the overall verdict and frame-level evidence. It starts the existing detector, the Jazzy camera adapter and headless Isaac Sim. The ROS processes use local discovery and per-run topics. Isaac and ROS use separate Python environments and exchange each completed capture over a private Unix socket.

The renderer holds the sign at 2.0 m and 2.5 m for four captures each, at up to 4 Hz wall time. Kit renders RGB and distance to the image plane from one render product. The adapter publishes these as one `rgbd_camera_interfaces/Frame` with packed BGR8, little-endian 16-bit millimetres, zero for invalid depth, and matching rectified intrinsics. Both processes share the same Linux boot. A monotonic sample immediately before rendering starts the capture's age, and one fixed epoch offset maps the acquisition time to the ROS headers. A new renderer session creates a new capture generation. The detector runs with `use_sim_time=false` and its default 500 ms age limit.

Success requires verified COCO `stop sign` detections on consecutive source frames across a change in distance. For each accepted result the verifier matches the complete capture reference, depth identity, calibration, acquisition header and model/engine identities. It independently computes median depth in the detector's central ROI from that capture, checks that the sign face covers a majority of the ROI, and compares the reported optical Z to the original float depth and known plane within **0.01 m**. The evidence covers a synthetic surface on one host. Each report includes the frame metadata, source pixel hashes, detector scores, ages, measured depths, and a lossless source RGB image for each distance.

## Observed on the workstation, 25 November 2026

Isaac Sim 6.2.0 passed the Compatibility Checker and the headless Test Kit app on driver 595.99.02. The stock Simple Room composed 60 meshes and ran for ten Kit updates. Kit reported IOMMU enabled and the CPU governor set to powersave. The unattended launch uses the Isaac base application's startup-dialog setting and logs both warnings.

Two separate perception runs passed the consecutive-frame check with new capture generations. The first crossed from 2.0 to 2.5 m on frames 12–13. In the repeat run the adapter published 21 frames and received 11 detector results before reaching the acceptance condition. Sampling is best effort.

| Repeat run frame | Known face Z | Rendered median Z | Detector Z | COCO score | Age at completion |
| ---: | ---: | ---: | ---: | ---: | ---: |
| 20 | 2.000 m | 2.000 m | 2.000 m | 0.958 | 24.9 ms |
| 21 | 2.500 m | 2.500 m | 2.500 m | 0.967 | 34.5 ms |

Both runs used the locally built FP16 engine with FP32 fallback, SHA-256 `25237e981052135c185afb2b681f6ea3670ccbba298ef165f005efdfa04e2385`. A rebuild can produce a different engine hash. Each run checks its actual engine against the runtime manifest.
