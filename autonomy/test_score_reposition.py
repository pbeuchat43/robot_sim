# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import numpy as np

from plant import Actuators
from score_reposition import command_outcome, first_drive_progress, forward_row_visible, held_pose, matched_visible_cones, placement_objective, score_reposition, sustained_progress
from variable_s import start_pose


def row(sequence, stamp, speed, events=()):
    return dict(sequence=sequence, command_schedule=dict(capture_sim_ns=stamp),
                command=dict(speed_m_per_s=speed), applied_commands=[
                    dict(source_sequence=seq, apply_sim_ns=t, speed_m_per_s=v) for seq,t,v in events])


class TestRepositionScoring(unittest.TestCase):
    def test_delayed_request_before_hold_is_still_active_at_start(self):
        rows=[row(1,0,.8),row(2,100,0.,[(1,50,.8)]),row(3,200,0.,[(2,150,0.)]),
              row(4,300,.4),row(5,400,.4,[(4,350,.4)])]
        result=command_outcome(rows,120,300,300)
        self.assertEqual(result['issued_during_handling'],[])
        self.assertEqual(result['applied_during_handling'],[1])
        self.assertEqual(result['first_forward_after_release_ns'],350)

    def test_instant_switch_to_neutral_at_start_is_allowed(self):
        rows=[row(1,0,.8),row(2,100,0.,[(1,0,.8)]),row(3,200,0.,[(2,100,0.)]),
              row(4,300,.4),row(5,400,.4,[(4,300,.4)])]
        result=command_outcome(rows,100,300,300)
        self.assertEqual(result['applied_during_handling'],[])
        self.assertEqual(result['issued_during_handling'],[])
        self.assertTrue(result['within_one_second'])

    def test_request_during_hold_and_before_clear_view(self):
        rows=[row(1,0,0.),row(2,100,-.2,[(1,0,0.)]),row(3,200,.2,[(2,100,-.2)]),
              row(4,300,.2,[(3,200,.2)])]
        result=command_outcome(rows,100,200,300)
        self.assertEqual(result['issued_during_handling'],[2])
        self.assertEqual(result['applied_during_handling'],[2])
        self.assertFalse(result['within_one_second'])

    def test_no_positive_receipt_cannot_pass(self):
        rows=[row(1,0,0.),row(2,100,0.,[(1,0,0.)])]
        self.assertIsNone(command_outcome(rows,0,100,100)['first_forward_after_release_ns'])

    def test_credit_only_continuous_forward_progress_since_release(self):
        stations=[1.,2.,3.,8.,8.,9.,10.,10.1,10.2,11.3,12.6]
        speeds=[1.,1.,0.,0.,1.,1.,0.,0.,1.,1.]
        self.assertAlmostEqual(sustained_progress(stations,speeds,3),2.4)

    def test_a_timely_twitch_cannot_claim_the_distance_of_a_later_restart(self):
        stations = [0.,0.,.01,.02,.02,1.1,2.4,3.6]
        speeds = [0.,.25,0.,0.,1.,1.,1.]
        self.assertAlmostEqual(first_drive_progress(stations,speeds,1),.01)
        self.assertGreater(sustained_progress(stations,speeds,1),3.)

    def test_one_merged_box_counts_as_one_cone_and_stale_boxes_never_count(self):
        # Test with the optical frame aligned to world and three cones in front.
        rig=dict(rgb=dict(width=320,height=240,fx=150.,fy=150.,cx=160.,cy=120.),
                 base_from_rgb=np.eye(4).tolist())
        truth=dict(xyz_m=[0,0,0],rpy_rad=[0,0,0])
        points=np.array([[0,0,2.],[.1,0,2.],[.5,0,2.]])
        boxes=[[164,120,25,12],[197.5,120,15,12]]
        self.assertEqual(len(matched_visible_cones(rig,truth,points,boxes)),2)
        self.assertEqual(matched_visible_cones(rig,truth,points,[]),[])

    def test_survey_cone_at_pan_bearing_projects_onto_the_center_pixel(self):
        from odometry import base_from_left_camera
        from pan_servo import PAN_PIVOT_M

        pivot = np.array(PAN_PIVOT_M)
        angle = .78
        forward = np.array([np.cos(angle),np.sin(angle),0.])
        rig = dict(rgb=dict(width=320,height=180,fx=300.,fy=300.,cx=160.,cy=90.),
                   base_from_rgb=base_from_left_camera(pivot+[.03,-.02,0.],0.,.04))
        cones = np.array([pivot+2.03*forward])
        truth = dict(xyz_m=[0.,0.,0.],rpy_rad=[0.,0.,0.])
        boxes = [[160.,90.,8.,8.]]
        self.assertEqual(matched_visible_cones(rig,truth,cones,boxes),[])
        self.assertEqual(matched_visible_cones(rig,truth,cones,boxes,pan_rad=angle),[0])

    def test_row_uses_visible_base_geometry_despite_curve_station_offsets(self):
        cones = [dict(xy=[x,.7],row='left outer',station_m=100+x) for x in (1.,2.,3.)]
        self.assertTrue(forward_row_visible(cones,[0,1,2],[0,0,0]))
        self.assertFalse(forward_row_visible(cones,[0,1,2],[0,0,np.pi]))
        cones[2]['xy'][0]=4.4
        self.assertFalse(forward_row_visible(cones,[0,1,2],[0,0,0]))

    def test_short_left_row_cannot_award_a_wait_pass_in_a_two_sided_corridor(self):
        cones=[dict(xy=[1,.7],row='left outer'),dict(xy=[1,-.7],row='right exit outer')]
        self.assertEqual(placement_objective(cones,[0],[0,0,0]),'withhold_at_unsupported_placement')
        self.assertEqual(placement_objective(cones,[0,1],[0,0,0]),'unscored_two_row_placement')
        cones=[dict(xy=[x,.7],row='left outer') for x in (2.,3.,4.)]
        self.assertFalse(forward_row_visible(cones,[0,1,2],[0,0,0]))

    def test_low_pause_must_be_stationary_level_and_above_the_floor(self):
        trial=[dict(phase='before',xyz_m=[0,0,0],rpy_rad=[0,0,0])]
        trial.extend(dict(phase='low_hold',xyz_m=[0,0,.02],rpy_rad=[0,0,0]) for _ in range(20))
        self.assertTrue(held_pose(trial,'low_hold',20,.01,.04))
        trial[-1]['xyz_m'][2]=0.
        self.assertFalse(held_pose(trial,'low_hold',20,.01,.04))

    def test_a_completed_experiment_with_no_resume_writes_finite_native_json(self):
        # A deliberately unsuccessful stationary trial traverses the entire scoring path.
        course = 'variable-s-regular'
        source, dest = [start_pose(course,s,0,0) for s in (40.,42.)]
        cfg=dict(course=course,frames=12,fps=10,plant='limited',handling_event='slide',odometry='vio',
                 speed_m_per_s=1.,adaptive=False,camera_model='d455',
                 handling_station_m=40.,handling_target_m=42.,auto_recover=False,cone_layout='missing')
        frames, truth, previous = [],[],[]
        for i in range(12):
            seq, stamp, phase = i+1,i*100000000,('before' if i<4 else 'slide' if i<7 else 'released')
            x,y,a = source if i<7 else dest
            sched=dict(source_sequence=seq,capture_sim_ns=stamp,apply_sim_ns=stamp,speed_m_per_s=0.,steering_rad=0.)
            r=dict(sequence=seq,truth_xy_yaw=[x,y,a],simulation_time_s=i/10,applied_commands=previous,
                   command_schedule=sched,command=dict(sequence=seq,speed_m_per_s=0.,steering_rad=0.),
                   active_command_sequence=i,pending_command_count=0,input_fresh=True,
                   plant=Actuators().telemetry('limited'),policy=dict(reason='test'),detection_boxes_xywh=[])
            if i==0:
                r['camera_calibration']=dict(rgb=dict(fx=200.,fy=200.,cx=160.,cy=120.,width=320,height=240),
                                             base_from_rgb=np.eye(4).tolist())
            frames.append(r)
            previous=[sched]
            truth.append(dict(sequence=seq,phase=phase,sim_time_s=i/10,xyz_m=[x,y,0],rpy_rad=[0,0,a],
                              start_time_s=.4 if i>=4 else None,release_time_s=.7 if i>=4 else None))
        with TemporaryDirectory() as folder:
            d=Path(folder)
            (d/'setup.json').write_text(json.dumps(dict(settings=cfg)))
            for name,records in [('frames',frames),('handling-truth',truth)]:
                (d/(name+'.jsonl')).write_text(''.join(json.dumps(r)+'\n' for r in records))
            report=json.loads(json.dumps(score_reposition(d),allow_nan=False))
        self.assertFalse(report['passed'])
        self.assertTrue(report['checks']['placed_at_ground_target'])
        self.assertIsNone(report['commands']['placement_to_forward_s'])


if __name__=='__main__':
    unittest.main()
