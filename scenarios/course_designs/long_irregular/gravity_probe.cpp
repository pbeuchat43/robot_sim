// Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
// Offline diagnostic for the public cuVSLAM 17.0.1 IMU state, absent from its Python API.
#include <cmath>
#include <cstdint>
#include "cuvslam2.h"
#include <pybind11/numpy.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

namespace py = pybind11;
using namespace cuvslam;

class GravityProbe {
    Rig rig;
    std::unique_ptr<Odometry> odometry;
public:
    GravityProbe(py::dict calibration, py::dict imu, Array<4> rotation, bool fused, bool landmarks) {
        for (const auto eye : {"left", "right"}) {
            const auto c = calibration[eye].cast<py::dict>();
            Camera camera{};
            camera.size = {c["width"].cast<int>(), c["height"].cast<int>()};
            camera.focal = {c["fx"].cast<float>(), c["fy"].cast<float>()};
            camera.principal = {c["cx"].cast<float>(), c["cy"].cast<float>()};
            camera.border_bottom = static_cast<int>(std::nearbyint(camera.size[1] * 140. / 480.));
            if (!rig.cameras.empty())
                camera.rig_from_camera.translation[0] = calibration["baseline_m"].cast<float>();
            rig.cameras.push_back(camera);
        }
        if (fused) {
            const auto transform = imu["left_from_imu"].cast<std::array<Array<4>, 4>>();
            rig.imus.push_back({{rotation, {transform[0][3],transform[1][3],transform[2][3]}},
                imu["gyro_noise_density"].cast<float>(), imu["gyro_random_walk"].cast<float>(),
                imu["accel_noise_density"].cast<float>(), imu["accel_random_walk"].cast<float>(),
                imu["rate_hz"].cast<float>()});
        }
        Odometry::Config config{};
        config.odometry_mode = Odometry::OdometryMode::Multisensor;
        config.async_sba = false;
        config.use_motion_model = true;
        config.rectified_stereo_camera = true;
        config.enable_observations_export = true;
        config.enable_landmarks_export = landmarks;
        odometry = std::make_unique<Odometry>(rig, config);
    }

    py::dict step(int64_t timestamp, py::array_t<uint8_t, py::array::c_style> pair, py::list samples) {
        if (!rig.imus.empty()) {
            for (const auto entry : samples) {
                auto s = py::cast<py::dict>(entry);
                odometry->RegisterImuMeasurement(0, {s["timestamp_ns"].cast<int64_t>(),
                    s["specific_force_m_per_s2"].cast<Array<3>>(), s["angular_velocity_rad_per_s"].cast<Array<3>>()});
            }
        }
        Odometry::ImageSet images;
        for (uint32_t i = 0; i < rig.cameras.size(); ++i) {
            auto size = rig.cameras[i].size;
            if (pair.ndim()!=3 || pair.shape(0)!=2 || pair.shape(2)!=size[0] || pair.shape(1)!=size[1])
                throw std::invalid_argument("Invalid stereo input shape");
            Image im{};
            im.pixels = pair.data(i,0,0);
            im.width = im.pitch = size[0];
            im.height = size[1];
            im.encoding = Image::Encoding::MONO;
            im.data_type = Image::DataType::UINT8;
            im.timestamp_ns = timestamp;
            im.camera_index = i;
            images.push_back(im);
        }
        const auto estimate = odometry->Track(images);
        py::dict result;
        if (!estimate.world_from_rig) return result;
        const auto &pose = estimate.world_from_rig->pose;
        Odometry::State state;
        odometry->GetState(state);
        if (state.timestamp_ns != timestamp || estimate.timestamp_ns != timestamp)
            throw std::runtime_error("State/pose timestamp mismatch");
        result["pose"] = py::make_tuple(pose.rotation, pose.translation);
        result["delta"] = py::make_tuple(state.delta.rotation, state.delta.translation);
        result["keyframe"] = state.keyframe;
        result["gravity"] = state.gravity;
        if (!state.landmarks.empty()) {
            py::dict points;
            for (const auto &point : state.landmarks) points[py::int_(point.id)] = point.coords;
            result["landmarks"] = points;
        }
        if (!rig.imus.empty()) {
            const auto imu = odometry->GetImuState();
            if (imu) {
                result["velocity"] = imu->velocity;
                result["gyro_bias"] = imu->gyro_bias;
                result["accel_bias"] = imu->acc_bias;
            }
        }
        return result;
    }
};

PYBIND11_MODULE(gravity_probe, m) {
    py::class_<GravityProbe>(m, "Probe")
        .def(py::init<py::dict,py::dict,Array<4>,bool,bool>(), py::arg("calibration"), py::arg("imu"),
             py::arg("rotation"), py::arg("fused"), py::arg("landmarks")=false)
        .def("step", &GravityProbe::step);
}
