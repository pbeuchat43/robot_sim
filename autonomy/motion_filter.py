# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Screen native base-frame camera increments against independent causal motion evidence."""
import math
from statistics import median

from policy_parameters import PARAMS

MOTION = PARAMS.motion
WHEELBASE_M = PARAMS.vehicle.wheelbase_m
HALF_WHEELBASE_M = WHEELBASE_M / 2
MAX_BRIDGE_S = MOTION.max_bridge_s
MAX_BRIDGE_STEPS = MOTION.max_bridge_steps
MAX_BRIDGE_TRAVEL_M = MOTION.max_bridge_travel_m
CONFIRMATIONS = MOTION.native_confirmations
FILTER_VERSIONS = {'raw':0, 'screened-legacy':1, 'screened':2}


def rotate(x, y, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return c*x-s*y, s*x+c*y


def base_delta(distance, yaw):
    """Rear arc to the axle midpoint, all expressed in the preceding base frame."""
    chord = distance * (math.sin(yaw/2)/(yaw/2) if abs(yaw)>1e-9 else 1.)
    x,y = rotate(chord,0.,yaw/2)
    return [x+HALF_WHEELBASE_M*(math.cos(yaw)-1),y+HALF_WHEELBASE_M*math.sin(yaw),yaw]


def rear_signed_speed(d, dt):
    x=d[0]-HALF_WHEELBASE_M*(math.cos(d[2])-1.)
    y=d[1]-HALF_WHEELBASE_M*math.sin(d[2])
    return (x*math.cos(d[2]/2)+y*math.sin(d[2]/2))/dt


def gyro_turn(samples, axis, start, end, max_gap_ns):
    """Integrate body-Z gyro over exactly these two exposures, including the tail."""
    time=start
    angle=0.
    rate=None
    for sample in samples:
        stamp=sample['timestamp_ns']
        if not time<stamp<=end or stamp-time>max_gap_ns:
            return None
        rate=sum(a*v for a,v in zip(axis,sample['angular_velocity_rad_s']))
        if not math.isfinite(rate):
            return None
        angle+=rate*(stamp-time)*1e-9
        time=stamp
    if rate is None or end-time>max_gap_ns:
        return None
    return angle+rate*(end-time)*1e-9


def mutual_cones(previous, current, prior):
    """Get separated, unambiguous, mutual matches around a gyro-constrained local prior."""
    if min(len(previous),len(current)) < MOTION.min_cone_pairs:
        return [], None, None
    rotated=[rotate(*p,prior[2]) for p in current]
    located=[(p[0]+prior[0],p[1]+prior[1]) for p in rotated]
    distances=[[math.dist(a,b) for b in located] for a in previous]
    def winner(values):
        first,second=sorted(range(len(values)),key=values.__getitem__)[:2]
        return first if (values[first] <= MOTION.cone_match_radius_m
                         and values[second]-values[first] >= MOTION.cone_match_margin_m) else None
    columns=[winner(values) for values in zip(*distances)]
    pairs=[(i,j) for i,values in enumerate(distances) if (j:=winner(values)) is not None and columns[j]==i]
    if len(pairs) < MOTION.min_cone_pairs:
        return [], None, None
    offsets=[(previous[i][0]-rotated[j][0],previous[i][1]-rotated[j][1]) for i,j in pairs]
    center=tuple(median(v) for v in zip(*offsets))
    pairs=[p for p,d in zip(pairs,offsets) if math.dist(d,center) <= MOTION.cone_offset_residual_m]
    if (len(pairs) < MOTION.min_cone_pairs
            or max(math.dist(previous[i],previous[j]) for i,_ in pairs for j,_ in pairs) < MOTION.min_cone_span_m):
        return [], None, None
    offsets=[(previous[i][0]-rotated[j][0],previous[i][1]-rotated[j][1]) for i,j in pairs]
    delta=[*(median(v) for v in zip(*offsets)),prior[2]]
    return pairs,delta,median(math.dist(d,delta[:2]) for d in offsets)


class MotionFilter:
    """One instance per drive. A hard stop remains latched until operator restart."""
    def __init__(self, dt, calibration, *, mode='screened-legacy'):
        # Published fixed-input replays use the original two-argument constructor.
        if mode not in ('screened-legacy','screened'):
            raise ValueError(f"Unknown motion screen {mode}")
        self.mode = mode
        self.capture_index = 0
        self.gravity_first_capture = None
        self.mask_next_gravity_interval = False
        if not 0 < dt <= MOTION.max_capture_interval_s:
            raise ValueError(f"Expected a finite positive capture period up to {MOTION.max_capture_interval_s:g} s")
        self.dt=dt
        self.axis=calibration['base_from_imu'][2][:3]
        self.max_gyro_gap_ns=MOTION.max_imu_gap_periods*1e9/calibration['rate_hz']
        self.reanchor()

    def reanchor(self):
        """Start a fresh local drive baseline while preserving the live tracker's gravity epoch."""
        self.stamp=None
        self.points=[]
        self.speed=0.
        self.anchored=False
        self.latched=False
        self.bridge_steps=self.confirmations=0
        self.bridge_s=self.bridge_m=0.

    def update(self, raw, stamp, command, samples, points):
        prev,self.points=self.points,points
        old,self.stamp=self.stamp,stamp
        result=dict(valid=False,delta=None,source="stop",reason="awaiting_anchor",
                    prior_command=[command['speed_m_s'],command['steering_rad']],stamp_ns=stamp,
                    prior_delta=None,cone_pairs=[],cone_delta=None,cone_residual_m=None)
        combined = self.mode == 'screened'
        self.capture_index += 1
        # Consume the preceding exposure's handoff even if this exposure resets tracking.
        mandatory = self.mask_next_gravity_interval
        if combined:
            self.mask_next_gravity_interval = False
            gravity = raw.get('gravity_rig_m_s2')
            lost_gravity = ('gravity_rig_m_s2' in raw and gravity is None
                            and not raw['valid'] and raw.get('reason') == 'tracking_lost')
            if lost_gravity or raw.get('native_tracker_restarted'):
                self.gravity_first_capture = None
            if gravity is not None and self.gravity_first_capture is None:
                self.gravity_first_capture = self.capture_index
                self.mask_next_gravity_interval = True
            result.update(capture_index=self.capture_index, gravity_first_capture=self.gravity_first_capture,
                          rejection_rule='gravity_g_plus_1' if mandatory else None)
        def finish(source,reason,delta=None):
            result.update(valid=delta is not None,source=source,reason=reason,delta=delta,latched=self.latched,
                          bridge_steps=self.bridge_steps,bridge_s=self.bridge_s,bridge_m=self.bridge_m,
                          native_confirmations=self.confirmations)
            return result
        if self.latched:
            return finish('stop','manual_restart_required')
        if (type(stamp) is not int or stamp<=0 or (old is not None and
                not MOTION.capture_period_min_ratio*self.dt <= (stamp-old)*1e-9
                <= min(MOTION.max_capture_interval_s, MOTION.capture_period_max_ratio*self.dt))):
            self.latched=True
            return finish('stop','discontinuous_sensor_clock')
        if old is None:
            return finish('stop','awaiting_anchor')
        dt=(stamp-old)*1e-9
        yaw=gyro_turn(samples,self.axis,old,stamp,self.max_gyro_gap_ns)
        if yaw is None:
            self.latched=True
            return finish('stop','invalid_gyro_interval')
        target,steer=result['prior_command']
        dv=max(-PARAMS.vehicle.brake_m_s2*dt,min(PARAMS.vehicle.accel_m_s2*dt,target-self.speed))
        distance=(self.speed+.5*dv)*dt
        prior=base_delta(distance,yaw)
        result.update(prior_delta=prior,command_turn_rad=distance*math.tan(steer)/WHEELBASE_M)
        d=raw['delta'] if raw['valid'] else None
        finite=d is not None and len(d)==3 and all(map(math.isfinite,d))
        displacement_tol=(MOTION.native_position_base_m + MOTION.native_position_travel_gain*abs(distance)
                          + MOTION.native_position_time_gain_m_s2*dt*dt)
        yaw_tol=MOTION.native_yaw_base_rad + MOTION.native_yaw_rate_rad_s*dt + MOTION.native_yaw_turn_gain*abs(yaw)
        credible=bool(finite and math.dist(d[:2],prior[:2])<=displacement_tol and abs(d[2]-yaw)<=yaw_tol)
        # A command is a target, not measured motion. Abrupt but real motions can be
        # retained when independent raw depth matches and the gyro corroborate them.
        reverse_probe = (combined and not mandatory and finite and rear_signed_speed(d,1.) < 0.
                         and rear_signed_speed(prior,1.) > MOTION.forward_direction_min_m)
        if not credible or self.bridge_steps or mandatory or reverse_probe:
            pairs,observed,residual=mutual_cones(prev,points,prior)
            result.update(cone_pairs=pairs,cone_delta=observed,cone_residual_m=residual)
            cone_tol = MOTION.corroboration_cone_base_m + MOTION.corroboration_cone_travel_gain*abs(distance)
            prior_tol = MOTION.corroboration_prior_base_m + MOTION.corroboration_prior_travel_gain*abs(distance)
            if (not credible and finite and observed is not None and abs(d[2]-yaw)<=yaw_tol
                    and math.dist(d[:2],observed[:2]) <= cone_tol and math.dist(d[:2],prior[:2]) <= prior_tol):
                credible=True
        observed=result['cone_delta']
        bridge_position_tol = MOTION.bridge_position_base_m + MOTION.bridge_position_travel_gain*abs(distance)
        bridge_yaw_tol = (MOTION.bridge_yaw_base_rad + MOTION.bridge_yaw_rate_rad_s*dt
                          + MOTION.bridge_yaw_turn_gain*abs(result['command_turn_rad']))
        supported=(observed is not None and math.dist(prior[:2],observed[:2]) <= bridge_position_tol
                   and abs(yaw-result['command_turn_rad']) <= bridge_yaw_tol)
        delivered=None
        if supported:
            scale=min(1.,MOTION.bridge_correction_limit_m/max(1e-12,math.dist(prior[:2],observed[:2])))
            delivered=[prior[i]+scale*(observed[i]-prior[i]) for i in (0,1)]+[yaw]
        ordinary_native=credible and (self.bridge_steps==0 or self.confirmations+1>=CONFIRMATIONS)
        if mandatory:
            credible=False
        elif (reverse_probe and ordinary_native and self.anchored and supported
              and rear_signed_speed(observed,1.) > MOTION.forward_direction_min_m
              and self.bridge_steps+1<=MAX_BRIDGE_STEPS and self.bridge_s+dt<=MAX_BRIDGE_S
              and self.bridge_m+math.hypot(*delivered[:2])<=MAX_BRIDGE_TRAVEL_M):
            # Optional rejection may never force an otherwise supported native update to stop.
            credible=False
            result['rejection_rule']='forward_direction_conflict'
        if not self.anchored and not credible:
            return finish('stop','awaiting_anchor')
        if credible:
            self.anchored=True
            self.confirmations+=1
        else:
            self.confirmations=0
        if credible and (self.bridge_steps==0 or self.confirmations>=CONFIRMATIONS):
            self.bridge_steps=0
            self.bridge_s=self.bridge_m=0.
            speed=rear_signed_speed(d,dt)
            self._update_speed(speed, dt)
            self.confirmations=min(self.confirmations,CONFIRMATIONS)
            return finish('native','consistent_native',list(d))
        if not supported:
            self.latched=True
            return finish('stop','insufficient_recovery_support')
        self.bridge_steps+=1
        self.bridge_s+=dt
        self.bridge_m+=math.hypot(*delivered[:2])
        if (self.bridge_steps>MAX_BRIDGE_STEPS or self.bridge_s>MAX_BRIDGE_S or self.bridge_m>MAX_BRIDGE_TRAVEL_M):
            self.latched=True
            return finish('stop','recovery_budget_exhausted')
        self._update_speed(rear_signed_speed(delivered,dt), dt)
        return finish('cone_gyro','confirming_native' if credible else 'native_inconsistent',delivered)

    def _update_speed(self, speed, dt):
        limit = MOTION.speed_update_accel_limit_m_s2*dt
        correction = max(-limit, min(limit, speed-self.speed))
        self.speed = max(0., self.speed + MOTION.speed_update_weight*correction)
