"""Publish the camera mount and capture-time kinematic poses on the run's TF topics."""
from math import atan2, cos, hypot, pi, radians, sin
from pathlib import Path

from geometry_msgs.msg import Quaternion, TransformStamped
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster
import yaml


def load_camera_mount(scenario="route", camera_model="generic"):
    if scenario == "campus":
        # Owner measurements of the stereo midpoint, independently specified in
        # vehicle coordinates for comparison with the camera prim's USD transform.
        mount = dict(parent_frame="base_link", child_frame="front_camera_mount", optical_frame="front_camera_optical",
                    translation_m=[-.080, 0., .340], rotation_rpy_rad=[0., radians(20), 0.],
                    optical_rotation_rpy_rad=[-pi/2, 0., -pi/2])
        if camera_model != "generic":
            from route_fixture import load_profile

            # The measured housing mount and the RGB optical center are distinct frames.
            pose = load_profile(camera_model).rgb.mount_from_optical
            mount["optical_translation_m"] = [row[3] for row in pose[:3]]
            mount["optical_rotation_rpy_rad"] = [
                atan2(pose[2][1], pose[2][2]),
                atan2(-pose[2][0], hypot(pose[2][1], pose[2][2])),
                atan2(pose[1][0], pose[0][0]),
            ]
        return mount
    if scenario != "route":
        raise ValueError(f"No camera mount for scenario {scenario!r}")
    # run.sh verifies this checkout against deployment.commit before launch.
    model = Path(__file__).resolve().parents[2] / "robot_deployment/robot_models/example-car.yaml"
    return yaml.safe_load(model.read_text())["mounts"]["front_camera"]


def transform(parent, child, xyz, rpy, stamp):
    roll, pitch, yaw = rpy
    sr, sp, sy = (sin(angle / 2) for angle in (roll, pitch, yaw))
    cr, cp, cy = (cos(angle / 2) for angle in (roll, pitch, yaw))
    msg = TransformStamped()
    msg.header.frame_id, msg.child_frame_id, msg.header.stamp = parent, child, stamp
    tr = msg.transform.translation
    tr.x, tr.y, tr.z = map(float, xyz)
    msg.transform.rotation = Quaternion(
        x=sr*cp*cy - cr*sp*sy, y=cr*sp*cy + sr*cp*sy,
        z=cr*cp*sy - sr*sp*cy, w=cr*cp*cy + sr*sp*sy,
    )
    return msg


class RouteTF:
    def __init__(self, node, mount=None):
        self.mount = load_camera_mount() if mount is None else mount
        self.dynamic = TransformBroadcaster(node)
        self.static = StaticTransformBroadcaster(node)
        self.sent_mount = False

    def publish(self, stamp, base_xyz_m, base_yaw_rad):
        m = self.mount
        if not self.sent_mount:
            self.static.sendTransform([
                transform(m["parent_frame"], m["child_frame"], m["translation_m"], m["rotation_rpy_rad"], stamp),
                transform(m["child_frame"], m["optical_frame"], m.get("optical_translation_m", (0, 0, 0)), m["optical_rotation_rpy_rad"], stamp),
            ])
            self.sent_mount = True
        self.dynamic.sendTransform(transform("world", m["parent_frame"], base_xyz_m, (0, 0, base_yaw_rad), stamp))
