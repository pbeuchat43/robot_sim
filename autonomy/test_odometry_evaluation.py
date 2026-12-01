# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
import math
import unittest

from evaluate import check_odometry_inputs
from imu import DEFAULT_PROFILE, CameraIMU, profile
from test_verify_policy import driving_row
from verify_policy import validate_decision


def inertial_rows():
    rows = []
    total = 0
    for sequence, stamps in enumerate(([1_500_000_000,2_000_000_000],[2_500_000_000]),1):
        samples = [dict(timestamp_ns=t,angular_velocity_rad_per_s=[0,0,.2],
                        specific_force_m_per_s2=[0,0,9.8]) for t in stamps]
        total += len(samples)
        valid = sequence>1
        motion = dict(backend="nvidia_cuvslam_stereo_inertial",native_mode="Multisensor",
                      valid=valid,reason="tracked" if valid else "initializing",delta=[0,0,0],
                      observations_left=15,observations_right=0 if valid else 12,gravity_rig_m_per_s2=None,
                      timestamp_ns=stamps[-1],image_timestamp_ns=stamps[-1],
                      imu=dict(registered_count=len(samples),registered_total=total,
                               first_timestamp_ns=stamps[0],last_timestamp_ns=stamps[-1]))
        row = dict(sequence=sequence,odometry_mode="vio",vo=motion,policy=dict(ego_compensation=True),
                   stereo_timestamp_ns=stamps[-1],imu_samples=samples)
        if sequence==1:
            row["imu_calibration"] = calibrated_profile({"rate_hz":2})
        rows.append(row)
    return rows


def calibrated_profile(overrides):
    config = dict(profile(DEFAULT_PROFILE),**overrides)
    c,s=math.cos(math.radians(20)),math.sin(math.radians(20))
    base_from_left = ((0,-s,c),(-1,0,0),(0,-c,-s))
    return CameraIMU(config,base_from_left,(-.08,.0325,.34),.065).calibration


def off_row():
    row = driving_row()
    row.update(sequence=1,odometry_mode="off",
               vo=dict(backend="disabled",valid=False,delta=None,reason="odometry_disabled"))
    row["policy"].update(ego_compensation=False,vo_speed_m_per_s=None,speed_reference_m_per_s=0.)
    for cone_estimate in row["policy"]["cone_estimates"]:
        cone_estimate.update(observation_count=1,unseen_s=0.)
    return row


class OdometryEvaluation(unittest.TestCase):
    def test_native_sensor_receipts(self):
        ok, evidence = check_odometry_inputs(inertial_rows(),"vio",2,imu_profile={"rate_hz":2})
        self.assertTrue(ok,evidence)
        self.assertEqual(evidence["imu_registered_samples"],3)
        self.assertEqual(evidence["supported_visual_deltas"],1)
        self.assertEqual(evidence["native_gravity_frames"],0)

    def test_ros_uses_capture_identity_and_does_not_claim_imu_registration(self):
        rows = inertial_rows()
        for i,row in enumerate(rows,1):
            capture = dict(sequence=i, generation="camera", source_id="source", calibration_id="cal",
                           clock_domain="domain", exposure_midpoint_ns=row["stereo_timestamp_ns"]+100,
                           imu_published_samples=i+1)
            row.update(generation="camera", acquisition_ns=10+i, stereo_capture=capture)
            row["vo"].update(backend="isaac_ros_visual_slam", mode="vio", capture_sequence=i, source_id="source",
                             camera_generation="camera", clock_domain="domain", calibration_id="cal",
                             configuration_id="cfg", association_epoch=1, estimator_generation="est",
                             tracking_epoch=1, estimate_sequence=i, gravity_state="unavailable",
                             first_gravity_sequence=None, acquisition_ns=10+i,
                             exposure_midpoint_ns=capture["exposure_midpoint_ns"])
        config = dict(imu_profile={"rate_hz":2},backend="isaac-ros",ros_configuration_id="cfg")
        passed, evidence = check_odometry_inputs(rows,"vio",2,**config)
        self.assertTrue(passed,evidence)
        self.assertEqual(evidence["imu_published_samples"],3)
        self.assertNotIn("imu_registered_samples",evidence)
        rows[-1]["vo"]["association_epoch"] += 1
        self.assertFalse(check_odometry_inputs(rows,"vio",2,**config)[0])

    def test_vio_rejects_sensor_and_backend_substitutions(self):
        for field in ("backend","native_mode","receipt","missing","duplicate","visual","anchor","clock","nan"):
            with self.subTest(field=field):
                a,b = inertial_rows()
                if field=="backend":
                    b["vo"]["backend"]="nvidia_cuvslam_stereo"
                elif field=="native_mode":
                    b["vo"]["native_mode"]="Inertial"
                elif field=="receipt":
                    b["vo"]["imu"]["registered_total"]=2
                elif field=="missing":
                    a["imu_samples"].pop()
                elif field=="duplicate":
                    a["imu_samples"][1]["timestamp_ns"]=a["imu_samples"][0]["timestamp_ns"]
                elif field=="visual":
                    b["vo"]["observations_left"]=0
                elif field=="anchor":
                    a["vo"]["observations_right"]=2
                elif field=="clock":
                    b["vo"]["image_timestamp_ns"]-=1
                elif field=="nan":
                    b["imu_samples"][0]["angular_velocity_rad_per_s"][0]=float("nan")
                ok, evidence = check_odometry_inputs([a,b],"vio",2,imu_profile={"rate_hz":2})
                self.assertFalse(ok,evidence)

    def test_rejects_bad_calibration_and_profile_even_when_batches_match(self):
        for fault in ("profile","missing","noise","frame","nonrigid","reflection","offset","rotation","shape"):
            with self.subTest(fault=fault):
                rows = inertial_rows()
                cal = rows[0]["imu_calibration"]
                expected = {"rate_hz":2}
                if fault=="profile":
                    expected["seed"]=143
                elif fault=="missing":
                    del cal["accel_noise_density"]
                elif fault=="noise":
                    cal["gyro_random_walk"]=expected["gyro_random_walk"]=-.01
                elif fault=="frame":
                    cal["frame_id"]="base_link"
                elif fault=="nonrigid":
                    cal["base_from_imu"][0][0]+=.1
                elif fault=="reflection":
                    cal["left_from_imu"][0][1]=1
                elif fault=="offset":
                    cal["left_from_imu"][0][3]=-.0325
                elif fault=="rotation":
                    cal["base_from_imu"]=[[1,0,0,-.08],[0,1,0,0],[0,0,1,.34],[0,0,0,1]]
                else:
                    cal["left_from_imu"]=[[0,0,0,1000]]*4
                ok,evidence = check_odometry_inputs(rows,"vio",2,imu_profile=expected)
                self.assertFalse(ok,evidence)

    def test_partial_mount_override_and_fully_archived_profile(self):
        rows = inertial_rows()
        overrides = dict(rate_hz=2,mount_rpy_deg=[13,-79,45],mount_offset_m=[.008,-.025,.01])
        rows[0]["imu_calibration"] = calibrated_profile(overrides)
        for expected in (overrides,dict(profile(DEFAULT_PROFILE),**overrides)):
            ok,evidence = check_odometry_inputs(rows,"vio",2,imu_profile=expected)
            self.assertTrue(ok,evidence)

    def test_off_uses_no_estimates_or_imu_and_leaves_unseen_landmarks_fixed(self):
        a,b = off_row(),off_row()
        b["sequence"] = 2
        for cone_estimate in b["policy"]["cone_estimates"]:
            cone_estimate["unseen_s"] = .08
        ok,evidence = check_odometry_inputs([a,b],"off",12)
        self.assertTrue(ok,evidence)
        self.assertEqual(evidence["unchanged_unobserved_cone_estimate_updates"],4)
        b["policy"]["cone_estimates"][0]["xy"][0] += .01
        self.assertFalse(check_odometry_inputs([a,b],"off",12)[0])
        for extra in (dict(imu_samples=[{}]),dict(vo=dict(a["vo"],delta=[0,0,0]))):
            self.assertFalse(check_odometry_inputs([dict(a,**extra)],"off",12)[0])

    def test_off_adaptive_uses_only_preceding_issued_speed_and_retains_interlock(self):
        row = off_row()
        p = row["policy"]
        dt, previous = 1/12,.4
        lookahead, cap = .75+.38*previous,previous+1.5*dt
        p.update(adaptive=True,cruise_speed_m_per_s=3.,control_dt_s=dt,speed_m_per_s=cap,
                 speed_reference_m_per_s=previous,target=[lookahead-.16,0.],lookahead_m=lookahead,
                 path_length_m=1.46,preview_curvature_per_m=0.,pursuit_curvature_per_m=0.,
                 curve_speed_limit_m_per_s=math.sqrt(1000),horizon_speed_limit_m_per_s=math.sqrt(3.2*.91),
                 accel_speed_limit_m_per_s=cap)
        row["command"]["speed_m_per_s"]=cap
        self.assertTrue(validate_decision(row,3.,True,dt,"off",previous))
        self.assertFalse(validate_decision(row,3.,True,dt,"off",0.))
        row["input_fresh"]=False
        self.assertFalse(validate_decision(row,3.,True,dt,"off",previous))
        row["command"]["speed_m_per_s"]=0.
        self.assertTrue(validate_decision(row,3.,True,dt,"off",previous))


if __name__=="__main__":
    unittest.main()
