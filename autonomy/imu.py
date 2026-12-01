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
from pan_servo import PAN_PIVOT_M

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


def rotation_increment(first, second):
    """Body-frame rotation vector between successive native samples."""
    q = compose(tuple(zip(*first)), second)
    sine_axis = ((q[2][1]-q[1][2])/2, (q[0][2]-q[2][0])/2, (q[1][0]-q[0][1])/2)
    sine = math.sqrt(dot(sine_axis, sine_axis))
    angle = math.atan2(sine, (q[0][0]+q[1][1]+q[2][2]-1)/2)
    scale = angle/sine if sine else 1.
    return tuple(scale*x for x in sine_axis)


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
    if config["gravity_m_per_s2"] == 0:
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
        self.pan_lever = tuple(a-b for a,b in zip(base_t,PAN_PIVOT_M))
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
        self.rigid_history = None
        self.previous_pan = self.accel_pan = 0.
        if self.accel_stride > 1:
            self.accel_value = self.corrupt(rotate(self.imu_from_base,(0.,0.,config["gravity_m_per_s2"])),
                                            self.accel_bias,"accel",1/config["accel_rate_hz"])

    def timestamp(self):
        return INITIAL_IMAGE_NS - NS + round(self.number*NS/self.config["rate_hz"])

    def reset_planar_motion(self, yaw):
        """Place the stationary sensor at a new heading without differentiating through a teleport."""
        self.previous_yaw = self.accel_yaw = yaw
        self.previous_velocity = self.accel_velocity = (0., 0.)
        self.previous_pan = self.accel_pan = 0.
        self.rigid_history = None
        if self.accel_stride > 1:
            self.accel_stamp = self.previous_stamp
            self.accel_value = self.corrupt(rotate(self.imu_from_base, (0., 0., self.config["gravity_m_per_s2"])),
                                            self.accel_bias, "accel", 1/self.config["accel_rate_hz"])

    def corrupt(self, values, bias, sensor, dt):
        # Discretize continuous white noise and Brownian bias on the native samples.
        sigma = self.config[sensor+"_noise_density"]/math.sqrt(dt)
        walk = self.config[sensor+"_random_walk"]*math.sqrt(dt)
        for i in range(3):
            bias[i] += self.rng.gauss(0,walk)
        return [v+b+self.rng.gauss(0,sigma) for v,b in zip(values,bias)]

    def measure(self, stamp, yaw, speed, yaw_rate, *, rear_lateral_m_per_s=0.):
        dt = (stamp-self.previous_stamp)/NS
        rx,ry,_ = self.rear_lever
        # v_sensor = v_rear + omega x lever. Differentiating its WORLD velocity
        # includes both yaw acceleration and centripetal lever-arm effects.
        vx,vy = speed-yaw_rate*ry, rear_lateral_m_per_s+yaw_rate*rx
        c,s = math.cos(yaw), math.sin(yaw)
        velocity = (c*vx-s*vy,s*vx+c*vy)
        if self.rigid_history is not None:
            # Carry a partial native accelerometer interval across set-down. Resume
            # the normal planar path as soon as both previous samples are planar.
            sample = self.measure_rigid(stamp, (0.,0.,yaw), (*velocity,0.))
            if self.accel_stride == 1 or self.accel_stamp == stamp:
                self.rigid_history = None
            return sample
        ax,ay = ((u-v)/dt for u,v in zip(velocity,self.previous_velocity))
        mid = (self.previous_yaw+yaw)/2
        c,s = math.cos(mid),math.sin(mid)
        specific = rotate(self.imu_from_base,(c*ax+s*ay,-s*ax+c*ay,self.config["gravity_m_per_s2"]))
        angular = rotate(self.imu_from_base,(0,0,(yaw-self.previous_yaw)/dt))
        gyro = self.corrupt(angular,self.gyro_bias,"gyro",dt)
        if self.accel_stride == 1:
            accel = self.corrupt(specific,self.accel_bias,"accel",dt)
        else:
            if self.number % self.accel_stride == 0:
                elapsed = (stamp-self.accel_stamp)/NS
                ax,ay = ((v-u)/elapsed for v,u in zip(velocity,self.accel_velocity))
                c,s = math.cos((self.accel_yaw+yaw)/2),math.sin((self.accel_yaw+yaw)/2)
                specific = rotate(self.imu_from_base,(c*ax+s*ay,-s*ax+c*ay,self.config["gravity_m_per_s2"]))
                self.accel_value = self.corrupt(specific,self.accel_bias,"accel",elapsed)
                self.accel_stamp,self.accel_velocity,self.accel_yaw = stamp,velocity,yaw
            accel = self.accel_value
        self.previous_stamp,self.previous_yaw,self.previous_velocity = stamp,yaw,velocity
        self.number += 1
        sample = dict(timestamp_ns=stamp, angular_velocity_rad_per_s=gyro, specific_force_m_per_s2=accel)
        if self.accel_stride > 1:
            sample["accel_timestamp_ns"] = self.accel_stamp
        return sample

    def stationary_preroll(self):
        samples = []
        while (stamp := self.timestamp()) <= INITIAL_IMAGE_NS:
            samples.append(self.measure(stamp,self.previous_yaw,0.,0.))
        return samples

    def measure_rigid(self, stamp, rpy, velocity, pan_angle=0.):
        """Include sensor lever motion, 3-axis angular rate, gravity, noise and biases."""
        if self.rigid_history is None:
            self.rigid_history = ((0.,0.,self.previous_yaw), (*self.previous_velocity,0.),
                                  (0.,0.,self.accel_yaw), (*self.accel_velocity,0.))
        old_rpy, old_velocity, accel_rpy, accel_velocity = self.rigid_history
        dt = (stamp-self.previous_stamp)/NS
        old_rotation, rotation = rot_rpy(*old_rpy), rot_rpy(*rpy)
        if self.previous_pan or pan_angle:
            old_rotation = compose(old_rotation, rot_rpy(0,0,self.previous_pan))
            rotation = compose(rotation, rot_rpy(0,0,pan_angle))
        angular_step = rotation_increment(old_rotation,rotation)
        angular = rotate(self.imu_from_base, tuple(x/dt for x in angular_step))
        gyro = self.corrupt(angular,self.gyro_bias,"gyro",dt)
        if self.accel_stride == 1 or self.number % self.accel_stride == 0:
            elapsed = dt if self.accel_stride == 1 else (stamp-self.accel_stamp)/NS
            if self.accel_stride == 1:
                accel_rpy, accel_velocity = old_rpy, old_velocity
            ax,ay,az = ((v-u)/elapsed for v,u in zip(velocity,accel_velocity))
            mid = tuple((a+b)*.5 for a,b in zip(accel_rpy,rpy))
            mid_rotation = rot_rpy(*mid)
            mid_pan = .5*(pan_angle+(self.previous_pan if self.accel_stride == 1 else self.accel_pan))
            if mid_pan:
                mid_rotation = compose(mid_rotation, rot_rpy(0,0,mid_pan))
            base_force = rotate(tuple(zip(*mid_rotation)), (ax,ay,az+self.config["gravity_m_per_s2"]))
            self.accel_value = self.corrupt(rotate(self.imu_from_base,base_force),self.accel_bias,"accel",elapsed)
            self.accel_stamp, self.accel_velocity, self.accel_yaw = stamp, velocity[:2], rpy[2]
            accel_rpy, accel_velocity = rpy, velocity
            self.accel_pan = pan_angle
        self.rigid_history = rpy, velocity, accel_rpy, accel_velocity
        self.previous_pan = pan_angle
        self.previous_stamp, self.previous_yaw, self.previous_velocity = stamp, rpy[2], velocity[:2]
        self.number += 1
        sample = dict(timestamp_ns=stamp, angular_velocity_rad_per_s=gyro, specific_force_m_per_s2=self.accel_value)
        if self.accel_stride > 1:
            sample["accel_timestamp_ns"] = self.accel_stamp
        return sample

    def panned_origin(self, angle, angular_speed):
        """Position and relative velocity of the rotating IMU center in the chassis."""
        c, s = math.cos(angle), math.sin(angle)
        x, y, z = self.pan_lever
        x, y = c*x-s*y, s*x+c*y
        px, py, pz = PAN_PIVOT_M
        return (px+x,py+y,pz+z), (-angular_speed*y,angular_speed*x,0.)

    def sample_prescribed(self, pose_at, origin_ns, end_ns, *, pan=None):
        """Sample the world trajectory imposed by the handler on the same native IMU clock."""
        lever = tuple(row[3] for row in self.calibration["base_from_imu"][:3])
        def sensor_position(t, lever):
            p = pose_at(t)
            arm = rotate(rot_rpy(p.roll,p.pitch,p.yaw),lever)
            return p.x+arm[0], p.y+arm[1], p.z+arm[2]
        samples = []
        h = .0001  # centred velocity of the continuously moving IMU origin
        while (stamp := self.timestamp()) <= end_ns:
            t = (stamp-origin_ns)/NS
            p = pose_at(t)
            pan_angle, relative = 0., (0.,0.,0.)
            if pan is not None:
                pan_angle = pan.angle_at(stamp)
                lever, relative = self.panned_origin(pan_angle,pan.rate_at(stamp))
            # Differentiate the chassis-carried point holding the present pan fixed,
            # then add the independent shaft velocity in the world frame.
            rpy = (p.roll,p.pitch,p.yaw)
            velocity = tuple((b-a)/(2*h)+v for a,b,v in zip(
                sensor_position(t-h,lever),sensor_position(t+h,lever),rotate(rot_rpy(*rpy),relative)))
            samples.append(self.measure_rigid(stamp,rpy,velocity,pan_angle))
        return samples

    def sample_motion(self, trace, start_ns, end_ns, mode, *, pan=None):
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
            yaw_rate = speed*effective_curvature(speed,steering,mode)
            if pan is None:
                samples.append(self.measure(stamp,yaw,speed,yaw_rate))
            else:
                angle = pan.angle_at(stamp)
                (x,y,_), relative = self.panned_origin(angle,pan.rate_at(stamp))
                # Bicycle velocity is at the rear axle. Add both chassis and
                # shaft angular velocities crossed with their respective arms.
                chassis_velocity = (speed-y*yaw_rate+relative[0],
                                    (x+WHEELBASE_M/2)*yaw_rate+relative[1],0.)
                rpy = (0.,0.,yaw)
                velocity = rotate(rot_rpy(*rpy),chassis_velocity)
                samples.append(self.measure_rigid(stamp,rpy,velocity,angle))
        return samples
