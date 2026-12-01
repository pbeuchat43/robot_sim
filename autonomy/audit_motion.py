# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Independently audit the signed motion delivered to the controller after native VIO."""
import math
from statistics import median

from policy_parameters import PARAMS

MOTION = PARAMS.motion
MID = PARAMS.vehicle.wheelbase_m / 2


def near(a,b):
    return math.dist(a,b)<=1e-8


def check_matches(before, now, prior, used):
    pairs=used['cone_pairs']
    if len(pairs)<MOTION.min_cone_pairs or len({i for i,j in pairs})!=len(pairs) or len({j for i,j in pairs})!=len(pairs):
        raise ValueError("motion bridge lacks distinct observation pairs")
    c,s=math.cos(prior[2]),math.sin(prior[2])
    rot=[(c*x-s*y,s*x+c*y) for x,y in now]
    prediction=[(x+prior[0],y+prior[1]) for x,y in rot]
    offsets=[]
    for i,j in pairs:
        if not (type(i) is int and type(j) is int and 0<=i<len(before) and 0<=j<len(now)):
            raise ValueError("motion bridge observation index out of range")
        d=math.dist(before[i],prediction[j])
        if (d>MOTION.cone_match_radius_m or any(math.dist(before[i],p)-d<MOTION.cone_match_margin_m for k,p in enumerate(prediction) if k!=j)
                or any(math.dist(p,prediction[j])-d<MOTION.cone_match_margin_m for k,p in enumerate(before) if k!=i)):
            raise ValueError("motion bridge matched ambiguous cones")
        offsets.append((before[i][0]-rot[j][0],before[i][1]-rot[j][1]))
    if max(math.dist(before[i],before[j]) for i,_ in pairs for j,_ in pairs)<MOTION.min_cone_span_m:
        raise ValueError("motion bridge lacks spatially separated support")
    center=[median(v) for v in zip(*offsets)]
    residual=median(math.dist(p,center) for p in offsets)
    if not near(used['cone_delta'],[*center,prior[2]]) or abs(used['cone_residual_m']-residual)>1e-8:
        raise ValueError("motion bridge estimate differs from its observed cone displacements")
    return center


def expected_pairs(before, now, prior):
    """Independently find all eligible witnesses, so suppressing a valid veto is detectable."""
    if min(len(before),len(now))<MOTION.min_cone_pairs:
        return set()
    c,s=math.cos(prior[2]),math.sin(prior[2])
    moved=[(c*x-s*y+prior[0],s*x+c*y+prior[1]) for x,y in now]
    distances=[[math.dist(a,b) for b in moved] for a in before]
    def nearest(row):
        values=sorted(row)
        return row.index(values[0]) if (values[0]<=MOTION.cone_match_radius_m
                                        and values[1]-values[0]>=MOTION.cone_match_margin_m) else None
    reverse=[nearest(list(col)) for col in zip(*distances)]
    pairs=[(i,j) for i,row in enumerate(distances) if (j:=nearest(row)) is not None and reverse[j]==i]
    if len(pairs)<MOTION.min_cone_pairs:
        return set()
    offsets=[(before[i][0]-moved[j][0], before[i][1]-moved[j][1]) for i,j in pairs]
    center=tuple(map(median,zip(*offsets)))
    retained=[p for p,v in zip(pairs,offsets) if math.dist(v,center)<=MOTION.cone_offset_residual_m]
    if (len(retained)<MOTION.min_cone_pairs or
            max(math.dist(before[i],before[j]) for i,_ in retained for j,_ in retained)<MOTION.min_cone_span_m):
        return set()
    return set(retained)


def signed_rear_chord(dx,dy,angle):
    # Project the rear-axle chord onto the midpoint of its starting/ending headings.
    return ((dx+MID*(1-math.cos(angle)))*math.cos(angle/2)
            +(dy-MID*math.sin(angle))*math.sin(angle/2))


def audit_epoch(raw, known):
    """Compare reported identities. A missing field leaves its last known value intact."""
    reported = {key: raw[key] for key in (
        'source_id', 'camera_generation', 'clock_domain', 'estimator_generation',
        'association_epoch', 'tracking_epoch') if raw.get(key) is not None}
    for name, alias in (('source_id', 'capture_source_id'), ('camera_generation', 'generation')):
        if name not in reported and raw.get(alias) is not None:
            reported[name] = raw[alias]
    changed = any(known[key] != value for key, value in reported.items() if key in known)
    known.update(reported)
    return changed


def audit_gravity(raw, sequence, first, desktop):
    """Determine which acquisition's increment must be rejected using native evidence."""
    due = first is not None and sequence == first + 1
    vector = raw.get('gravity_rig_m_per_s2')
    if desktop and (raw.get('native_tracker_restarted') or (raw.get('reason') == 'tracking_lost' and
            not raw['valid'] and 'gravity_rig_m_per_s2' in raw and vector is None)):
        first = None
    if raw.get('gravity_state', 'unknown') not in ('available', 'unavailable', 'unknown'):
        raise ValueError('unrecognized native gravity state')
    marker = raw.get('first_gravity_sequence')
    if marker is not None:
        if type(marker) is not int or not 0 <= marker <= sequence or first not in (None, marker):
            raise ValueError('invalid or conflicting native gravity marker')
        first = marker
        due = due or sequence == marker + 1
    elif first is None and desktop and vector is not None:
        # The desktop binding recorded the vector on each capture.
        first = sequence
    return first, 'gravity_g_plus_1' if due else None


def audit_screened_motion(rows, fps, *, version=1):
    if version not in (1,2):
        raise ValueError('Unknown screened motion version')
    first_gravity=None
    epoch={}
    last_sequence=None
    desktop=True
    last_points=[]
    last_cmd=[0.,0.]
    speed=0.
    prior_time=None
    latched=False
    steps=stable=0
    duration=travel=0.
    counts=dict(native=0,cone_gyro=0,stop=0)
    axis=rows[0]['imu_calibration']['base_from_imu'][2][:3]
    anchored=False
    for index,row in enumerate(rows,1):
        u=row['motion_used'];raw=row['vo'];stamp=row['stereo_timestamp_ns']
        # Original synthetic desktop replays contain consecutive rows without sequence fields.
        sequence = row.get('sequence', index)
        if (type(sequence) is not int or sequence < 0 or
                (raw.get('capture_sequence') is not None and ('sequence' not in row or
                 type(raw['capture_sequence']) is not int or raw['capture_sequence'] != sequence))):
            raise ValueError('native acquisition sequence differs from the enclosing exposure')
        epoch_changed = audit_epoch(raw, epoch)
        if not epoch_changed and last_sequence is not None and sequence <= last_sequence:
            raise ValueError('out-of-order acquisition sequence in odometry epoch')
        last_sequence=sequence
        if u.get('epoch_changed', False) is not epoch_changed:
            raise ValueError('unverified odometry epoch transition')
        recovery = row.get('recovery',{})
        if recovery.get('reset_state'):
            if (index==1 or last_cmd[0]!=0. or recovery['state']!='reacquiring'
                    or not recovery['floor']['grounded'] or not recovery.get('ride_height_returned',True)
                    or not recovery['still'] or recovery['stable_s']<PARAMS.recovery.handling_quiet_s
                    or recovery['fault'] or not recovery['sensor_interval_ok']
                    or recovery['epoch']!=rows[index-2]['recovery']['epoch']+1
                    or rows[index-2]['recovery']['state']!='handling'):
                raise ValueError("unsupported motion reanchor")
            latched=False
        if epoch_changed:
            first_gravity=None
            desktop=True
        if recovery.get('reset_state') or epoch_changed:
            anchored=False
            speed=duration=travel=0.
            steps=stable=0
            prior_time=None
            last_points=[]
        expected_rule=None
        if version==2:
            if any(key in raw for key in ('capture_sequence','first_gravity_sequence','gravity_state','tracking_epoch')):
                desktop=False
            first_gravity,expected_rule=audit_gravity(raw,sequence,first_gravity,desktop)
            if u['capture_sequence']!=sequence or u['first_gravity_sequence']!=first_gravity:
                raise ValueError("gravity initialization or capture index changed")
        elif 'rejection_rule' in u:
            raise ValueError("combined-screen capture recorded as a legacy capture")
        now=row['observations'] if u['fresh_cones'] else []
        source=u['source'];reason=u['reason'];d=u['delta']
        if (stamp!=u['stamp_ns'] or source not in counts or type(u['valid']) is not bool or type(u['fresh_cones']) is not bool
                or u['valid']!=(d is not None) or u['valid']!=(source!='stop') or not near(u['prior_command'],last_cmd)):
            raise ValueError("invalid applied motion identity, source or previous command")
        screen_age_ns = u['screening_start_ns'] - row['acquisition_ns']
        if u['fresh_cones'] != bool(row['detector_matched'] and 0 <= screen_age_ns <= u['max_frame_age_ns']):
            raise ValueError("motion filter cone source was stale or mismatched")
        if d is not None and (len(d)!=3 or not all(map(math.isfinite,d))):
            raise ValueError("invalid delivered motion")
        if latched and (source!='stop' or not u['latched'] or reason!='manual_restart_required'):
            raise ValueError("motion resumed after manual-restart latch")
        if not prior_time:
            start_reason = ('manual_restart_required' if latched else
                            'odometry_epoch_changed' if epoch_changed else 'awaiting_anchor')
            if source!='stop' or reason!=start_reason:
                raise ValueError("first capture had no previous motion reference")
        elif not latched:
            dt=(stamp-prior_time)*1e-9
            t=prior_time
            rotation=0.
            for item in row.get('chassis_imu_samples',row['imu_samples']):
                omega=sum(a*v for a,v in zip(axis,item['angular_velocity_rad_per_s']))
                rotation+=(item['timestamp_ns']-t)*1e-9*omega
                t=item['timestamp_ns']
            rotation+=(stamp-t)*1e-9*omega
            distance=(speed+.5*max(-PARAMS.vehicle.brake_m_per_s2*dt,min(PARAMS.vehicle.accel_m_per_s2*dt,last_cmd[0]-speed)))*dt
            curvature=rotation/distance if distance else 0.
            if abs(rotation)>1e-9 and curvature:
                prior_xy=[math.sin(rotation)/curvature,(1-math.cos(rotation))/curvature]
            else:
                prior_xy=[distance*math.cos(rotation/2),distance*math.sin(rotation/2)]
            prior=[prior_xy[0]+MID*(math.cos(rotation)-1),prior_xy[1]+MID*math.sin(rotation),rotation]
            command_turn=distance*math.tan(last_cmd[1])/PARAMS.vehicle.wheelbase_m
            if u['prior_delta'] is None or not near(u['prior_delta'],prior) or abs(u['command_turn_rad']-command_turn)>1e-8:
                raise ValueError("motion prior is inconsistent with prior command and gyro integration")
            obs=check_matches(last_points,now,prior,u) if u['cone_pairs'] else None
            native=raw['delta'] if raw['valid'] else None
            yaw_tol = MOTION.native_yaw_base_rad + MOTION.native_yaw_rate_rad_per_s*dt + MOTION.native_yaw_turn_gain*abs(rotation)
            position_tol = (MOTION.native_position_base_m + MOTION.native_position_travel_gain*abs(distance)
                            + MOTION.native_position_time_gain_m_per_s2*dt**2)
            cone_tol = MOTION.corroboration_cone_base_m + MOTION.corroboration_cone_travel_gain*abs(distance)
            prior_tol = MOTION.corroboration_prior_base_m + MOTION.corroboration_prior_travel_gain*abs(distance)
            bridge_position_tol = MOTION.bridge_position_base_m + MOTION.bridge_position_travel_gain*abs(distance)
            bridge_yaw_tol = (MOTION.bridge_yaw_base_rad + MOTION.bridge_yaw_rate_rad_per_s*dt
                              + MOTION.bridge_yaw_turn_gain*abs(command_turn))
            yaw_ok=native and abs(native[2]-rotation)<=yaw_tol
            consistent=bool(yaw_ok and (math.dist(native[:2],prior[:2])<=position_tol
                                   or (obs is not None and math.dist(native[:2],obs)<=cone_tol
                                       and math.dist(native[:2],prior[:2])<=prior_tol)))
            if version==2:
                reverse_candidate=(native and signed_rear_chord(*native)<0. and signed_rear_chord(*prior)>MOTION.forward_direction_min_m)
                if expected_rule or reverse_candidate:
                    observed_pairs={tuple(pair) for pair in u['cone_pairs']}
                    if observed_pairs!=expected_pairs(last_points,now,prior):
                        raise ValueError("missing or extra witnesses for motion rejection")
                if expected_rule=='gravity_g_plus_1':
                    consistent=False
                elif (reverse_candidate and anchored and consistent and (steps==0 or stable+1>=MOTION.native_confirmations)
                      and obs is not None and signed_rear_chord(*obs,rotation)>MOTION.forward_direction_min_m
                      and math.dist(obs,prior[:2])<=bridge_position_tol
                      and abs(rotation-command_turn)<=bridge_yaw_tol):
                    correction=math.dist(obs,prior[:2])
                    weight=min(1.,MOTION.bridge_correction_limit_m/max(correction,1e-12))
                    proposed=[x+weight*(y-x) for x,y in zip(prior,obs)]
                    if (steps+1<=MOTION.max_bridge_steps and duration+dt<=MOTION.max_bridge_s
                            and travel+math.hypot(*proposed)<=MOTION.max_bridge_travel_m):
                        expected_rule='forward_direction_conflict'
                        consistent=False
            stable=min(MOTION.native_confirmations,stable+1) if consistent else 0
            if consistent:anchored=True
            if source=='native':
                if not consistent or d!=native or (steps and stable!=MOTION.native_confirmations):
                    raise ValueError("native motion failed the evidence or reacquisition gate")
                steps=0
                travel=duration=0.
            elif source=='cone_gyro':
                if (not anchored or obs is None or math.dist(obs,prior[:2])>bridge_position_tol
                        or abs(rotation-command_turn)>bridge_yaw_tol
                        or (consistent and (steps==0 or stable>=MOTION.native_confirmations))):
                    raise ValueError("unsupported motion bridge")
                correction=math.dist(obs,prior[:2])
                weight=min(1.,MOTION.bridge_correction_limit_m/max(correction,1e-12))
                corrected=[(1-weight)*a+weight*b for a,b in zip(prior[:2],obs)]+[rotation]
                if not near(d,corrected):
                    raise ValueError("applied motion differs from bounded cone and gyro bridge")
                steps+=1;duration+=dt;travel+=math.hypot(*d[:2])
                if (steps>MOTION.max_bridge_steps or duration>MOTION.max_bridge_s or travel>MOTION.max_bridge_travel_m
                        or u['bridge_steps']!=steps or abs(u['bridge_s']-duration)>1e-9
                        or abs(u['bridge_m']-travel)>1e-9):
                    raise ValueError("motion bridge exceeded its time, distance or frame limit")
            elif anchored and not u['latched']:
                raise ValueError("unexplained stop after the native motion anchor")
            if u['valid']:
                x=d[0]-MID*(math.cos(d[2])-1)
                y=d[1]-MID*math.sin(d[2])
                measured=(x*math.cos(d[2]/2)+y*math.sin(d[2]/2))/dt
                limit = MOTION.speed_update_accel_limit_m_per_s2*dt
                speed=max(0.,speed+MOTION.speed_update_weight*max(-limit,min(limit,measured-speed)))
        if version==2:
            if u['rejection_rule']!=expected_rule:
                raise ValueError("unverified native rejection rule")
            if source!='stop' and u['native_confirmations']!=stable:
                raise ValueError("unverified native reacquisition count")
            if source=='cone_gyro' and reason!=('confirming_native' if consistent else 'native_inconsistent'):
                raise ValueError("unverified bridge reason")
        latched=u['latched']
        counts[source]+=1
        prior_time=stamp
        last_points=now
        last_cmd=[row['command']['speed_m_per_s'],row['command']['steering_rad']]
    return counts
