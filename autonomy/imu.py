# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Camera-housing IMU sampled on a native simulation clock shared with stereo.

Gyro is in rad/s and acceleration is specific force in m/s². Noise densities are
per sqrt(Hz), initial bias standard deviations have sensor output units and bias
random-walk coefficients have output units per sqrt(s). Measurements are interval
averages time-stamped at the end. The first stereo capture has 1 s at rest.
"""
from bisect import bisect_left
import json
import math
from pathlib import Path
import random

from plant import WHEELBASE_M, effective_curvature

DEFAULT_PROFILE = Path(__file__).with_name("imu_profile.json")
NS = 1_000_000_000
INITIAL_IMAGE_NS = 2*NS
LEFT_FROM_HOUSING = ((0,-1,0),(0,0,-1),(1,0,0))  # optical right/down/forward <- housing FLU


def dot(a,b):
    return sum(x*y for x,y in zip(a,b))


def rotate(matrix, vector):
    return tuple(dot(axis,vector) for axis in matrix)


def compose(a,b):
    return tuple(tuple(dot(row,col) for col in zip(*b)) for row in a)


def rot_rpy(roll,pitch,yaw):
    x,y,z = map(math.cos,(roll,pitch,yaw))
    u,v,w = map(math.sin,(roll,pitch,yaw))
    return ((z*y,z*v*u-w*x,z*v*x+w*u),(w*y,w*v*u+z*x,w*v*x-z*u),(-v,y*u,y*x))


def profile(path=None, camera_model="generic"):
    config = json.loads(DEFAULT_PROFILE.read_text())
    values = json.loads(Path(path).read_text()) if path else {}
    if camera_model != "generic":
        from camera_setup import load_profile

        physics = load_profile(camera_model).imu
        for key in config:
            if key in physics and physics[key] is not None:
                config[key] = physics[key]
        # Physical mount corrections are handled after factory calibration.
        config["accel_rate_hz"] = values.get("rate_hz", physics["accel_rate_hz"])
    extra = values.keys() - config.keys()
    if extra:
        raise ValueError(f"Unknown IMU profile fields {sorted(extra)}")
    config.update(values)
    rate = config["rate_hz"]
    if type(rate) is not int or not 1 <= rate <= 2000 or type(config["seed"]) is not int:
        raise ValueError("IMU rate_hz must be an integer in 1..2000; seed must be an integer")
    for key,value in config.items():
        if key in ("mount_offset_m", "mount_rpy_deg"):
            if len(value) != 3 or not all(math.isfinite(x) for x in value):
                raise ValueError(f"Invalid IMU vector {key}")
        elif not math.isfinite(value) or (key != "seed" and value < 0):
            raise ValueError(f"Invalid IMU parameter {key}")
    if config["gravity_m_s2"] == 0:
        raise ValueError("IMU gravity magnitude must be positive")
    if "accel_rate_hz" in config and (type(config["accel_rate_hz"]) is not int
            or not 0 < config["accel_rate_hz"] <= rate or rate % config["accel_rate_hz"]):
        raise ValueError("Combined IMU needs an accelerometer rate dividing the gyro rate")
    return config


def image_stamp(sequence,fps):
    return INITIAL_IMAGE_NS + round((sequence-1)*NS/fps)


class CameraIMU:
    def __init__(self, config, base_from_left_R, base_from_left_t, baseline_m, initial_yaw=0., calibrated_left_from_imu=None):
        self.config = config
        housing_from_imu = rot_rpy(*map(math.radians,config["mount_rpy_deg"]))
        left_from_imu = compose(LEFT_FROM_HOUSING,housing_from_imu)
        offset = rotate(LEFT_FROM_HOUSING,config["mount_offset_m"])
        left_t = (offset[0]+baseline_m/2,offset[1],offset[2])
        if calibrated_left_from_imu is not None:
            left_from_imu = [row[:3] for row in calibrated_left_from_imu[:3]]
            left_t = [row[3] for row in calibrated_left_from_imu[:3]]
        t = rotate(base_from_left_R,left_t)
        base_t = tuple(a+b for a,b in zip(base_from_left_t,t))
        self.rear_lever = (base_t[0]+WHEELBASE_M/2,base_t[1],base_t[2])
        base_from_imu = compose(base_from_left_R,left_from_imu)
        self.imu_from_base = tuple(zip(*base_from_imu))
        self.calibration = dict(config, frame_id="front_camera_imu",
                                base_from_imu=[[*row,pos] for row,pos in zip(base_from_imu,base_t)]+[[0,0,0,1]],
                                left_from_imu=[[*row,pos] for row,pos in zip(left_from_imu,left_t)]+[[0,0,0,1]])
        self.rng = random.Random(config["seed"])
        self.gyro_bias = [self.rng.gauss(0,config["gyro_bias_std"]) for _ in range(3)]
        self.accel_bias = [self.rng.gauss(0,config["accel_bias_std"]) for _ in range(3)]
        self.number = 1
        self.previous_stamp = INITIAL_IMAGE_NS - NS
        self.previous_yaw = initial_yaw
        self.previous_velocity = (0.,0.)
        self.accel_stride = config["rate_hz"] // config.get("accel_rate_hz",config["rate_hz"])
        self.accel_velocity = (0.,0.)
        self.accel_yaw = initial_yaw
        self.accel_stamp = self.previous_stamp
        if self.accel_stride > 1:
            self.accel_value = self.corrupt(rotate(self.imu_from_base,(0.,0.,config["gravity_m_s2"])),
                                            self.accel_bias,"accel",1/config["accel_rate_hz"])

    def timestamp(self):
        return INITIAL_IMAGE_NS - NS + round(self.number*NS/self.config["rate_hz"])

    def corrupt(self, values, bias, sensor, dt):
        # Discretize continuous white noise and Brownian bias on the native samples.
        sigma = self.config[sensor+"_noise_density"]/math.sqrt(dt)
        walk = self.config[sensor+"_random_walk"]*math.sqrt(dt)
        for i in range(3):
            bias[i] += self.rng.gauss(0,walk)
        return [v+b+self.rng.gauss(0,sigma) for v,b in zip(values,bias)]

    def measure(self, stamp, yaw, speed, yaw_rate):
        dt = (stamp-self.previous_stamp)/NS
        rx,ry,_ = self.rear_lever
        # v_sensor = v_rear + omega x lever. Differentiating its WORLD velocity
        # includes both yaw acceleration and centripetal lever-arm effects.
        vx,vy = speed-yaw_rate*ry, yaw_rate*rx
        c,s = math.cos(yaw), math.sin(yaw)
        velocity = (c*vx-s*vy,s*vx+c*vy)
        ax,ay = ((u-v)/dt for u,v in zip(velocity,self.previous_velocity))
        mid = (self.previous_yaw+yaw)/2
        c,s = math.cos(mid),math.sin(mid)
        specific = rotate(self.imu_from_base,(c*ax+s*ay,-s*ax+c*ay,self.config["gravity_m_s2"]))
        angular = rotate(self.imu_from_base,(0,0,(yaw-self.previous_yaw)/dt))
        gyro = self.corrupt(angular,self.gyro_bias,"gyro",dt)
        if self.accel_stride == 1:
            accel = self.corrupt(specific,self.accel_bias,"accel",dt)
        else:
            if self.number % self.accel_stride == 0:
                elapsed = (stamp-self.accel_stamp)/NS
                ax,ay = ((v-u)/elapsed for v,u in zip(velocity,self.accel_velocity))
                c,s = math.cos((self.accel_yaw+yaw)/2),math.sin((self.accel_yaw+yaw)/2)
                specific = rotate(self.imu_from_base,(c*ax+s*ay,-s*ax+c*ay,self.config["gravity_m_s2"]))
                self.accel_value = self.corrupt(specific,self.accel_bias,"accel",elapsed)
                self.accel_stamp,self.accel_velocity,self.accel_yaw = stamp,velocity,yaw
            accel = self.accel_value
        self.previous_stamp,self.previous_yaw,self.previous_velocity = stamp,yaw,velocity
        self.number += 1
        sample = dict(timestamp_ns=stamp, angular_velocity_rad_s=gyro, specific_force_m_s2=accel)
        if self.accel_stride > 1:
            sample["accel_timestamp_ns"] = self.accel_stamp
        return sample

    def stationary_preroll(self):
        samples = []
        while (stamp := self.timestamp()) <= INITIAL_IMAGE_NS:
            samples.append(self.measure(stamp,self.previous_yaw,0.,0.))
        return samples

    def sample_motion(self, trace, start_ns, end_ns, mode):
        """Sample the actual substep endpoints without advancing or changing the plant."""
        samples = []
        times = [point[0] for point in trace]
        while (stamp := self.timestamp()) <= end_ns:
            t = times[-1] * (stamp-start_ns)/(end_ns-start_ns)
            i = max(1,min(bisect_left(times,t),len(times)-1))
            a,yaw0,v0,steer0 = trace[i-1]
            b,yaw1,v1,steer1 = trace[i]
            f = (t-a)/(b-a)
            speed = v0+f*(v1-v0)
            steering = steer0+f*(steer1-steer0)
            yaw = yaw0+f*(yaw1-yaw0)
            samples.append(self.measure(stamp,yaw,speed,speed*effective_curvature(speed,steering,mode)))
        return samples
