# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
import math
import unittest

from motion_filter import MotionFilter, base_delta, gyro_turn, mutual_cones, rotate


class Drive:
    def __init__(self, **options):
        self.filter=MotionFilter(1/30,dict(base_from_imu=[[1,0,0],[0,1,0],[0,0,1]],rate_hz=200),**options)
        self.stamp=1_000_000_000
        self.points=[[-.2,-.6],[.6,-.7],[1.5,-.6],[.1,.6],[1.,.5],[2.,.5]]
        self.command=dict(speed_m_per_s=1.,steering_rad=0.)
        self.first=self.filter.update(dict(valid=False,delta=None),self.stamp,self.command,[],self.points)

    def step(self, speed=1.,yaw=0.,raw=None,dt=1/30,observed=True,gravity=None, native_fields=None):
        end=self.stamp+round(1e9*dt)
        d=base_delta(speed*dt,yaw)
        points=[rotate(p[0]-d[0],p[1]-d[1],-yaw) for p in self.points]
        samples=[dict(timestamp_ns=t,angular_velocity_rad_per_s=[0.,0.,yaw/dt])
                 for t in range(self.stamp+5_000_000,end+1,5_000_000)]
        self.samples=samples
        self.native=dict(valid=True,delta=d if raw is None else raw)
        self.native['gravity_rig_m_per_s2']=gravity
        if native_fields:
            self.native.update(native_fields)
        result=self.filter.update(self.native,end,self.command,samples,points if observed else [])
        self.stamp,self.points=end,points
        return result


class MotionTests(unittest.TestCase):
    def test_first_gravity_masks_only_the_following_capture_even_if_marker_drops(self):
        drive=Drive(mode='screened')
        for _ in range(12):drive.step()
        self.assertEqual(drive.step(gravity=[0.,9.8,0.])['source'],'native')
        mask=drive.step()
        self.assertEqual((mask['source'],mask['rejection_rule']),('cone_gyro','gravity_g_plus_1'))
        self.assertEqual(mask['first_gravity_sequence']+1,mask['capture_sequence'])
        self.assertEqual(drive.step(gravity=[0.,9.8,0.])['reason'],'confirming_native')
        self.assertEqual(drive.step(gravity=[0.,9.8,0.])['source'],'native')

    def test_tracking_loss_preserves_due_mask_and_explicit_restart_begins_a_new_gravity_epoch(self):
        from audit_motion import audit_screened_motion
        from copy import deepcopy
        for reset in (dict(reason='tracking_lost',valid=False), dict(native_tracker_restarted=True)):
            with self.subTest(reset=reset):
                drive=Drive(mode='screened')
                def record(used,raw,samples):
                    used.update(fresh_cones=True,screening_start_ns=drive.stamp+1,max_frame_age_ns=100)
                    return dict(motion_used=used,vo=raw,stereo_timestamp_ns=drive.stamp,acquisition_ns=drive.stamp,
                                command=dict(drive.command),detector_matched=True,observations=drive.points,imu_samples=samples)
                drive.first['prior_command']=[0.,0.]
                rows=[record(drive.first,dict(valid=False,delta=None),[])]
                rows[0]['imu_calibration']=dict(base_from_imu=[[1,0,0],[0,1,0],[0,0,1]])
                gravity=[0.,9.8,0.]
                for args in ([{}]*12 + [dict(gravity=gravity),dict(native_fields=reset),{}, {},
                                       dict(gravity=gravity),dict(gravity=gravity),{}, {},
                                       dict(gravity=gravity),dict(gravity=gravity)]):
                    used=drive.step(**args)
                    rows.append(record(used,drive.native,drive.samples))
                masks=[i for i,r in enumerate(rows,1) if r['motion_used']['rejection_rule']=='gravity_g_plus_1']
                boundary = rows[14]['motion_used']
                if reset.get('native_tracker_restarted'):
                    self.assertEqual(masks, [19])
                    self.assertTrue(boundary['epoch_changed'])
                    self.assertEqual((boundary['source'], boundary['reason']), ('stop', 'odometry_epoch_changed'))
                else:
                    self.assertEqual(masks, [15,19])
                    self.assertEqual(boundary['source'], 'cone_gyro')
                self.assertIsNone(rows[14]['motion_used']['first_gravity_sequence'])
                self.assertEqual(rows[18]['motion_used']['first_gravity_sequence'],18)
                audit_screened_motion(rows,30,version=2)
                altered=deepcopy(rows)
                altered[18]['motion_used']['rejection_rule']=None
                with self.assertRaises(ValueError):
                    audit_screened_motion(altered,30,version=2)
                if 'reason' in reset:
                    for change in ('field_missing','still_has_gravity','valid_tracking'):
                        altered=deepcopy(rows)
                        lost=altered[14]['vo']
                        if change=='field_missing':
                            del lost['gravity_rig_m_per_s2']
                        elif change=='still_has_gravity':
                            lost['gravity_rig_m_per_s2']=gravity
                        else:
                            lost['valid']=True
                        with self.subTest(change=change), self.assertRaises(ValueError):
                            audit_screened_motion(altered,30,version=2)

    def test_optional_direction_guard_requires_both_forward_witnesses_and_available_bridge(self):
        drive=Drive(mode='screened')
        for _ in range(12):drive.step()
        small=[-.006,0.,0.]
        self.assertEqual(drive.step(raw=small,observed=False)['source'],'native')
        self.assertEqual(drive.step(raw=small)['source'],'native')
        self.assertEqual(drive.step(speed=0.,raw=small)['source'],'native')
        rejected=drive.step(raw=small)
        self.assertEqual((rejected['source'],rejected['rejection_rule']),('cone_gyro','forward_direction_conflict'))
        self.assertEqual(drive.step()['reason'],'confirming_native')
        self.assertEqual(drive.step()['source'],'native')

    def test_gravity_before_anchor_and_unsupported_mandatory_recovery(self):
        early=Drive(mode='screened')
        gravity=dict(valid=False,delta=None,gravity_rig_m_per_s2=[0.,9.8,0.])
        early.filter=MotionFilter(1/30,dict(base_from_imu=[[1,0,0],[0,1,0],[0,0,1]],rate_hz=200),mode='screened')
        early.filter.update(gravity,early.stamp,early.command,[],early.points)
        self.assertEqual(early.step()['reason'],'awaiting_anchor')
        self.assertEqual(early.step()['source'],'native')
        established=Drive(mode='screened')
        established.step(gravity=[0.,9.8,0.])
        missing=established.step(observed=False)
        self.assertEqual(missing['rejection_rule'],'gravity_g_plus_1')
        self.assertTrue(missing['latched'])
        self.assertEqual(established.step()['reason'],'manual_restart_required')

    def test_invalid_motion_bridged_once_then_confirmed(self):
        drive=Drive()
        for _ in range(12):self.assertEqual(drive.step()['source'],'native')
        first=drive.step(raw=[-.15,.04,0.])
        self.assertEqual(first['source'],'cone_gyro')
        self.assertGreaterEqual(len(first['cone_pairs']),3)
        self.assertAlmostEqual(first['delta'][0],1/30)
        self.assertEqual(drive.step()['reason'],'confirming_native')
        self.assertEqual(drive.step()['source'],'native')

    def test_repeated_faults_latch_until_manual_restart(self):
        drive=Drive();drive.step()
        for _ in range(4):
            self.assertEqual(drive.step(raw=[-.18,.02,0.])['source'],'cone_gyro')
        self.assertEqual(drive.step(raw=[-.18,.02,0.])['reason'],'recovery_budget_exhausted')
        self.assertEqual(drive.step()['reason'],'manual_restart_required')
        self.assertEqual(Drive().step()['source'],'native')

    def test_ambiguous_or_stale_observations_cannot_bridge(self):
        drive=Drive();drive.step()
        self.assertTrue(drive.step(raw=[-.16,0.,0.],observed=False)['latched'])
        twin=[[1.,0.],[1.025,0.],[2.,0.],[2.025,0.],[3.,0.],[3.025,0.]]
        self.assertEqual(mutual_cones(twin,twin,[0.,0.,0.])[0],[])

    def test_legitimate_braking_and_turn_with_variable_clock(self):
        drive=Drive()
        for dt in (.031,.035,.032,.037)*3:
            drive.command['steering_rad']=.24
            yaw=math.tan(.24)/.32*dt
            self.assertEqual(drive.step(yaw=yaw,dt=dt)['source'],'native')
        drive.command.update(speed_m_per_s=0.,steering_rad=0.)
        for speed in (.9,.8,.7,.6,.5,.4,.3,.2,.1,0.):
            self.assertEqual(drive.step(speed=speed)['source'],'native')
        self.assertEqual(drive.step(dt=.16)['reason'],'discontinuous_sensor_clock')

    def test_gyro_jitter_duplicate_and_missing_samples(self):
        samples=[dict(timestamp_ns=t,angular_velocity_rad_per_s=[0.,0.,2.]) for t in
                 (4_800_000,10_100_000,14_900_000,20_250_000,25_080_000,29_940_000)]
        self.assertAlmostEqual(gyro_turn(samples,[0.,0.,1.],0,33_456_700,12_500_000),.0669134)
        self.assertIsNone(gyro_turn(samples+samples[-1:],[0.,0.,1.],0,33_456_700,12_500_000))
        self.assertIsNone(gyro_turn(samples[:2],[0.,0.,1.],0,33_456_700,12_500_000))
        drive=Drive();drive.step()
        result=drive.filter.update(dict(valid=True,delta=[0.,0.,0.]),drive.stamp,drive.command,[],[])
        self.assertEqual(result['reason'],'discontinuous_sensor_clock')

    def test_independent_combined_audit_verifies_rejection_clock_and_direction(self):
        from audit_motion import audit_screened_motion
        from copy import deepcopy
        drive=Drive(mode='screened')
        def capture(u,raw,samples):
            u.update(fresh_cones=True,screening_start_ns=drive.stamp+1,max_frame_age_ns=100)
            return dict(motion_used=u,vo=raw,stereo_timestamp_ns=drive.stamp,acquisition_ns=drive.stamp,
                        command=dict(drive.command),detector_matched=True,observations=drive.points,imu_samples=samples)
        drive.first['prior_command']=[0.,0.]
        rows=[capture(drive.first,dict(valid=False,delta=None),[])]
        rows[0]['imu_calibration']=dict(base_from_imu=[[1,0,0],[0,1,0],[0,0,1]])
        for step in range(20):
            used=drive.step(raw=[-.006,0.,0.] if step==15 else None,gravity=[0.,9.8,0.] if step==10 else None)
            rows.append(capture(used,drive.native,drive.samples))
        self.assertEqual(audit_screened_motion(rows,30,version=2),dict(native=16,cone_gyro=4,stop=1))
        for index,key,value in [(12,'rejection_rule',None),(11,'first_gravity_sequence',None),
                                (16,'cone_pairs',[]),(17,'native_confirmations',2)]:
            altered=deepcopy(rows)
            altered[index]['motion_used'][key]=value
            with self.subTest(key=key), self.assertRaises(ValueError):
                audit_screened_motion(altered,30,version=2)

    def test_independent_audit_of_acquisition_scoped_gravity(self):
        from audit_motion import audit_screened_motion
        from copy import deepcopy

        points = [[.5, -.6], [1.5, -.6], [.5, .6], [1.5, .6]]
        command = dict(speed_m_per_s=0., steering_rad=0.)
        calibration = dict(base_from_imu=[[1,0,0],[0,1,0],[0,0,1]], rate_hz=200)
        screen = MotionFilter(1/30, calibration, mode='screened')
        rows = []
        # The marker for 102 reaches the consumer at 103. A gap after 106 misses
        # the g+1 exposure. The camera generation then changes and resets numbering.
        for i, (seq, epoch, marker) in enumerate([
                (100, 1, None), (101, 1, None), (103, 1, 102), (104, 1, None),
                (105, 2, None), (106, 2, 106), (108, 2, 106), (0, 3, None), (1, 3, None)]):
            stamp = 1_000_000_000 + i*33_333_333
            samples = [dict(timestamp_ns=stamp-33_333_333+offset, angular_velocity_rad_per_s=[0.]*3)
                       for offset in range(5_000_000, 33_333_334, 5_000_000)]
            native = dict(valid=True, delta=[0.]*3, capture_sequence=seq, camera_generation=epoch,
                          clock_domain='device', gravity_state='unknown', first_gravity_sequence=marker)
            if seq == 0:
                del native['clock_domain']
            if seq == 1:
                native['clock_domain'] = 'host'
            used = screen.update(native, stamp, command, samples, points, sequence=seq)
            used.update(fresh_cones=True, screening_start_ns=stamp+1, max_frame_age_ns=100)
            rows.append(dict(sequence=seq, motion_used=used, vo=native, stereo_timestamp_ns=stamp,
                             acquisition_ns=stamp, command=command, detector_matched=True,
                             observations=points, imu_samples=samples))
        rows[0]['imu_calibration']=calibration
        self.assertEqual([r['sequence'] for r in rows if r['motion_used']['rejection_rule']], [103])
        self.assertTrue(rows[-1]['motion_used']['epoch_changed'])
        audit_screened_motion(rows, 30, version=2)
        for i, field, key, value in ((2, 'vo', 'capture_sequence', 102),
                                     (2, 'vo', 'first_gravity_sequence', 104),
                                     (4, 'motion_used', 'epoch_changed', False),
                                     (6, 'motion_used', 'rejection_rule', 'gravity_g_plus_1'),
                                     (6, 'vo', 'first_gravity_sequence', 107)):
            with self.subTest(sequence=rows[i]['sequence'], key=key), self.assertRaises(ValueError):
                changed = deepcopy(rows)
                changed[i][field][key] = value
                audit_screened_motion(changed, 30, version=2)

    def test_independent_audit_rejects_changed_motion_and_reused_cones(self):
        from audit_motion import audit_screened_motion
        from copy import deepcopy
        drive=Drive()
        def capture(u,raw,samples):
            u.update(fresh_cones=True,screening_start_ns=drive.stamp+1,max_frame_age_ns=100)
            return dict(motion_used=u,vo=raw,stereo_timestamp_ns=drive.stamp,acquisition_ns=drive.stamp,
                        command=dict(drive.command),detector_matched=True,observations=drive.points,imu_samples=samples)
        drive.first['prior_command']=[0.,0.]
        rows=[capture(drive.first,dict(valid=False,delta=None),[])]
        rows[0]['imu_calibration']=dict(base_from_imu=[[1,0,0],[0,1,0],[0,0,1]])
        for error in (None,[-.15,0.,0.],None,None):
            u=drive.step(raw=error)
            rows.append(capture(u,drive.native,drive.samples))
        self.assertEqual(audit_screened_motion(rows,30),dict(native=2,cone_gyro=2,stop=1))
        for field,value in [('delta',[.2,0.,0.]),('cone_pairs',[(0,0),(1,0),(2,2)]),('prior_command',[0.,0.])]:
            with self.subTest(field=field):
                altered=deepcopy(rows)
                altered[2]['motion_used'][field]=value
                with self.assertRaises(ValueError):
                    audit_screened_motion(altered,30)
