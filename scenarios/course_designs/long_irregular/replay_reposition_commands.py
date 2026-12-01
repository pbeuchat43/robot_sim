"""Replay both handling supervisors on a captured drive up to the first different command."""
import argparse
import gzip
import hashlib
import json
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
sys.path.insert(0,str(ROOT/'autonomy'))
from recorded_schema import decode_record
from _installed_policy import package_directory
from motion_filter import MotionFilter
from policy import Policy
from reposition_recovery import RepositionRecovery
from score_reposition import file_hash, read_log


def replay(run, supervisor_type):
    cfg = decode_record((run/'setup.json').read_text())['settings']
    frames = read_log(run/'frames.jsonl')
    truth = read_log(run/'handling-truth.jsonl')
    release = next((i+1 for i,t in enumerate(truth) if t['phase']=='released'),None)
    dt = 1/cfg['fps']
    options = {k:cfg[k] for k in ('speed_m_per_s','adaptive','offset_mode')}
    supervisor = supervisor_type(dt,frames[0]['imu_calibration']['rate_hz'])
    motion_filter = MotionFilter(dt,frames[0]['imu_calibration'],mode='screened')
    policy = Policy(**options)
    previous = dict(speed_m_per_s=0.,steering_rad=0.)
    first_reset = first_command = None
    for i,row in enumerate(frames):
        recorded = row['recovery']
        raw, stamp = row['vo'],row['stereo_timestamp_ns']
        samples = row.get('chassis_imu_samples',row['imu_samples'])
        reset = supervisor.observe(stamp,raw,samples,recorded['floor'])
        if first_reset is None and reset != recorded['reset_state']:
            first_reset = dict(sequence=row['sequence'],recorded=recorded['reset_state'],replayed=reset)
        if reset:
            motion_filter.reanchor()
            policy = Policy(**options)
        points = row['observations'] if row['motion_used']['fresh_cones'] else []
        used = motion_filter.update(raw,stamp,previous,samples,points)
        decision = policy.step(used['delta'] if used['valid'] else None,points,dt)
        speed,steering,diagnostic = supervisor.command(decision,used,row['input_fresh'],len(row['observations']))
        if not row['input_fresh']:
            supervisor.expire_input()
        if not row['input_fresh'] or not used['valid']:
            speed = steering = 0.
        previous = dict(speed_m_per_s=speed,steering_rad=steering)
        if any(abs(v-row['command'][k])>1e-9 for k,v in previous.items()):
            # Ground truth enters only after the replay has chosen its first different command.
            position = truth[i]['xyz_m']
            velocity = None
            if 0<i<len(truth)-1:
                velocity = float(np.linalg.norm(np.subtract(truth[i+1]['xyz_m'],truth[i-1]['xyz_m']))/(2*dt))
            first_command = dict(sequence=row['sequence'],phase=truth[i]['phase'],xyz_m=position,
                seconds_before_release=(release-row['sequence'])*dt if release else None,
                true_hand_speed_m_per_s=velocity,actuator_delay_ms=cfg['command_delay_ms'],
                distance_remaining_to_placement_m=float(np.linalg.norm(np.subtract(position,truth[release-1]['xyz_m']))) if release else None,
                native_forward_delta_m=raw['delta'][0] if raw['valid'] else None,
                command_in_recording=row['command'],command_in_replay=previous,
                replay_policy_reason=decision['reason'],replayed_state=diagnostic['state'],recorded_state=recorded['state'])
            break
    return dict(total_captures=len(frames),
                matching_issued_command_prefix=first_command['sequence']-1 if first_command else len(frames),
                first_reset_difference=first_reset,first_issued_command_difference=first_command)


def compare(run):
    snapshot = HERE/'reposition-before-motion-window.py.gz'
    prior_source = gzip.decompress(snapshot.read_bytes())
    from archived_policy import load_archived_module
    prior = load_archived_module(snapshot, "cone_policy.archived_reposition_recovery")
    return dict(run=str(run.relative_to(ROOT)), old_supervisor_sha256=hashlib.sha256(prior_source).hexdigest(),
        new_supervisor_sha256=file_hash(package_directory()/'reposition_recovery.py'), replay_sha256=file_hash(Path(__file__)),
        scope='Each supervisor uses original VIO, floor fits, cones, IMU samples and freshness and its own motion filter, cone planner, local resets and command history. Stop at its first differing issued command. Renderer truth describes the event afterwards. No subsequent alternative path is inferred.',
        old=replay(run,prior.RepositionRecovery),new=replay(run,RepositionRecovery))


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run',type=Path)
    parser.add_argument('--output',required=True,type=Path)
    arguments = parser.parse_args()
    result = compare(arguments.run.resolve())
    arguments.output.write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
