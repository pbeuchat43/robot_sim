# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Replay a motion frontend on recorded split inputs. Poses and commands remain the recorded ones."""
import argparse
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
import hashlib
import json
import math
from pathlib import Path
import sys

import numpy as np
import closed_loop as course
from recorded_schema import decode_record
from split_score import Scene, world_points
from split_loop import load_policy, source_bytes
from plant import Pose
from _installed_policy import package_directory
from motion_filter import MotionFilter

HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[2]


class Endpoints:
    def __init__(self):
        self.errors=[]
        self.unmatched=0
        self.captures=0

    def observe(self, scene, decision, pose):
        gates=decision['gate_cone_ids'] if decision['state']=='driving' else []
        if not gates:
            return
        pts={t['cone_id']:t['xy'] for t in decision['cone_estimates']}
        world=world_points([pts[i] for gate in gates for i in gate],pose)
        ds,ix=scene.tree.query(world)
        _,margin=np.sort(np.column_stack([tree.query(world)[0] for tree in scene.row_trees]),axis=1)[:,:2].T
        margin-=ds
        s=scene.ref.stations(scene.cones[ix].reshape(-1,2,2).mean(axis=1))
        selected=(s>=22.2)&(s<=35.8)
        bad=((ds>.15)|(margin<.05)).reshape(-1,2).any(axis=1)&selected
        self.unmatched+=int(sum(bad))
        self.captures+=int(any(bad))
        self.errors.extend(ds.reshape(-1,2)[selected].ravel())

    def result(self):
        return dict(unmatched_gates=self.unmatched,captures_with_unmatched=self.captures,
                    selected_endpoints=len(self.errors),max_error_m=float(max(self.errors,default=0.)),
                    p95_error_m=float(np.percentile(self.errors,95)) if self.errors else None)


def run_case(job):
    key,record,policy_file=job
    folder=ROOT/record['run']
    setup=decode_record((folder/'setup.json').read_text())
    cfg=setup['settings']
    policy=load_policy(policy_file)(speed_m_per_s=cfg['speed_m_per_s'],adaptive=cfg['adaptive'],offset_mode=cfg['offset_mode'])
    scene=Scene(cfg['course'].split('-')[-1],record['result']['orientation'],.15,.05)
    raw,filtered=Endpoints(),Endpoints()
    states=Counter(); events=[]
    filter_=None
    last=dict(speed_m_per_s=0.,steering_rad=0.)
    previous_pose=None
    buckets={k:[] for k in ('all','turn','braking')}
    prior_speed=0.
    for line in (folder/'frames.jsonl').open():
        row=decode_record(line);dt=1/cfg['fps']
        filter_=filter_ or MotionFilter(dt,row['imu_calibration'])
        v=row['vo']
        samples=row.get('chassis_imu_samples',row['imu_samples'])
        used=filter_.update(v,row['stereo_timestamp_ns'],last,samples,row['observations'] if row['input_fresh'] else [])
        last=row['command']
        d=policy.step(used['delta'],row['observations'],dt)
        pose=Pose(*row['truth_xy_yaw'])
        raw.observe(scene,row['policy'],pose)
        filtered.observe(scene,d,pose)
        states[used['reason']]+=1
        if previous_pose and v['valid'] and used['valid']:
            dx=pose.x-previous_pose.x;dy=pose.y-previous_pose.y
            c=math.cos(previous_pose.yaw);s=math.sin(previous_pose.yaw)
            truth=(c*dx+s*dy,-s*dx+c*dy,math.remainder(pose.yaw-previous_pose.yaw,2*math.pi))
            sample=[math.dist(x[:2],truth[:2]) for x in (v['delta'],used['delta'])]+[abs(x[2]-truth[2]) for x in (v['delta'],used['delta'])]
            buckets['all'].append(sample)
            if abs(truth[2])/dt>.25:buckets['turn'].append(sample)
            if (row['plant']['speed_m_per_s']-prior_speed)/dt<-.5:buckets['braking'].append(sample)
            if used['source']!='native':
                events.append(dict(sequence=row['sequence'],reason=used['reason'],gyro_yaw=used['delta'][2],pairs=len(used['cone_pairs']),
                                   raw_error_m=sample[0],delivered_error_m=sample[1]))
        previous_pose=pose
        prior_speed=row['plant']['speed_m_per_s']
    def stats(vals):
        if not vals:return dict(frames=0)
        v=np.asarray(vals)
        return dict(frames=len(v),columns=['raw_translation_m','used_translation_m','raw_yaw_rad','used_yaw_rad'],
                    max=v.max(axis=0).tolist(),rms=np.sqrt(np.mean(v*v,axis=0)).tolist())
    before=raw.result()
    assert before['unmatched_gates']==record['result']['gate_or_path_violations'].get('unmatched_divided_gate',0)
    return key,dict(source_run=record['run'],before=before,after=filtered.result(),motion_reasons=dict(states),
                    bridge_events=events,maneuvers={k:stats(v) for k,v in buckets.items()})


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--policy-file',type=Path,default=HERE/'policy-before-unified.py.gz',help='exact policy source or gzip used on the recorded runs')
    p.add_argument('--jobs',type=int,default=4)
    p.add_argument('--output',type=Path,default=HERE/'split-motion-replay.json')
    args=p.parse_args()
    manifest=HERE/'split-stereo-imu-results.json'
    data=decode_record(manifest.read_text())
    policy_bytes=source_bytes(args.policy_file)
    digest=hashlib.sha256(policy_bytes).hexdigest()
    if digest!=data['final_policy_sha256']:
        p.error('use the recorded final policy '+data['final_policy_sha256'])
    jobs=[(group+'/'+name,entry,args.policy_file) for group in ('final_trials','diagnostic_serial_repeats') for name,entry in data[group].items()]
    with ProcessPoolExecutor(max_workers=args.jobs) as pool:
        results=dict(pool.map(run_case,jobs))
    report=dict(method='Replay of recorded raw inputs and previous issued commands on a fixed trajectory; no steering feedback into the recorded poses. Ground truth is read only by the endpoint and maneuver evaluators.',
                turn='absolute true yaw rate > 0.25 rad/s',braking='realized speed derivative < -0.5 m/s^2',
                source_manifest_sha256=course.digest(manifest),policy_sha256=digest,
                filter_sha256=course.digest(package_directory()/'motion_filter.py'),replay_sha256=course.digest(Path(__file__)),cases=results)
    args.output.write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
    for k,v in results.items():print(k,v['before']['unmatched_gates'],v['after']['unmatched_gates'],round(v['after']['max_error_m'],3))
if __name__=='__main__':main()
