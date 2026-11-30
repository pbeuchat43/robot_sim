# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Continuously bound body-to-flange clearance and steering along cubic rear-axle routes."""
import math
import numpy as np
from scipy.interpolate import CubicSpline
from scipy.spatial import cKDTree

FLANGE = .0425
LENGTH, WIDTH, WHEELBASE = .56, .29, .32
MID_FROM_REAR = WHEELBASE / 2
RADIUS_FROM_REAR = math.hypot(LENGTH/2 + MID_FROM_REAR, WIDTH/2)
MAX_STEER = .45
CHECK_STEP = .008
ROUND_ALLOWANCE = 1e-7


def footprint_distance(rear, unit, centers):
    """Signed distance from cone flange to the oriented body (negative = overlap)."""
    delta = centers - rear
    x = np.einsum("...i,...i->...", delta, unit) - MID_FROM_REAR
    y = -delta[...,0] * unit[...,1] + delta[...,1] * unit[...,0]
    qx, qy = np.abs(x) - LENGTH/2, np.abs(y) - WIDTH/2
    outside = np.hypot(np.maximum(qx,0.), np.maximum(qy,0.))
    return outside + np.minimum(np.maximum(qx,qy),0.) - FLANGE


def cone_distances(rear, unit, tree):
    """Select exact nearest body-to-flange distance, including nonnearest center candidates."""
    rear, unit = np.atleast_2d(rear, unit)
    k = min(8, len(tree.data))
    center_dist, neighbors = tree.query(rear, k=k)
    if k == 1:
        center_dist, neighbors = center_dist[:,None], neighbors[:,None]
    gaps = footprint_distance(rear[:,None,:],unit[:,None,:],tree.data[neighbors])
    i = np.argmin(gaps,axis=1)
    idx = np.arange(len(rear))
    best = gaps[idx,i].copy()
    which = neighbors[idx,i].copy()
    if k < len(tree.data):
        # Any unexamined cone center must be at least the kth center distance
        # away. The body lies in a disk of known radius around the rear axle.
        uncertain = np.where(center_dist[:,-1] - RADIUS_FROM_REAR - FLANGE < best + ROUND_ALLOWANCE)[0]
        if len(uncertain):
            radii = RADIUS_FROM_REAR + FLANGE + np.maximum(best[uncertain],0.) + ROUND_ALLOWANCE
            for pose_index,ids in zip(uncertain,tree.query_ball_point(rear[uncertain],r=radii)):
                if not ids:
                    continue
                d = footprint_distance(rear[pose_index],unit[pose_index],tree.data[ids])
                j = np.argmin(d)
                if d[j] < best[pose_index]:
                    best[pose_index],which[pose_index] = d[j], ids[j]
    return best,which


def curve_geometry(points):
    points = np.asarray(points, dtype=float)
    if points.ndim != 2 or points.shape[1] != 2 or not np.isfinite(points).all():
        raise ValueError("Path needs finite XY samples")
    duplicates = np.linalg.norm(np.diff(points,axis=0),axis=1) <= 1e-8
    points = points[np.r_[True, ~duplicates]]
    if len(points) < 4:
        raise ValueError("Path requires at least four distinct consecutive samples")
    closed = bool(np.linalg.norm(points[-1]-points[0]) < 1e-7)
    if closed:
        points[-1] = points[0]
    steps = np.linalg.norm(np.diff(points,axis=0),axis=1)
    s = np.r_[0.,np.cumsum(steps)]
    curve = CubicSpline(s, points, bc_type="periodic" if closed else "not-a-knot")
    # Keep every original knot so each check interval is part of exactly one cubic.
    counts = np.maximum(1,np.ceil(steps/CHECK_STEP).astype(int))
    seg = np.repeat(np.arange(len(steps)),counts)
    offsets = np.arange(len(seg)) - np.repeat(np.cumsum(counts)-counts, counts)
    sample_s = np.r_[s[seg] + steps[seg] * offsets / counts[seg], s[-1]]
    h = np.diff(sample_s)
    rear, velocity, accel = (curve(sample_s,d) for d in (0,1,2))
    speed = np.linalg.norm(velocity,axis=1)
    a_norm = np.linalg.norm(accel,axis=1)
    # Acceleration is affine per cubic. Its norm is bounded by the worse endpoint.
    # Every interior point lies at most h/2 from one checked endpoint.
    a_max = np.maximum(a_norm[1:],a_norm[:-1])
    v_floor = np.minimum(speed[1:],speed[:-1]) - a_max*h/2
    v_ceiling = np.maximum(speed[1:],speed[:-1]) + a_max*h/2
    if np.min(v_floor) <= 0.:
        raise ValueError(f"Rear curve has no regular forward tangent at station {sample_s[np.argmin(v_floor)]:.4f} m")
    unit = velocity/speed[:,None]
    signed_curv = (velocity[:,0]*accel[:,1] - velocity[:,1]*accel[:,0]) / speed**3
    kbound = a_max / v_floor**2
    # For every body point, linear motion is at most rear travel + sweep about the rear.
    sweep = (v_ceiling + RADIUS_FROM_REAR*a_max/v_floor)*h/2 + ROUND_ALLOWANCE
    # Per-interval Gauss quadrature of the speed of the parametric cubic.
    mid = .5*(sample_s[1:]+sample_s[:-1])
    g = h*np.sqrt(3./5)/2
    speeds = [np.linalg.norm(curve(t,1),axis=1) for t in (mid-g,mid,mid+g)]
    length = np.sum(h*(5*speeds[0]+8*speeds[1]+5*speeds[2])/18)
    kidx = np.argmax(np.abs(signed_curv))
    stats = dict(length_m=float(length),closed=closed,number_route_points=len(points),
                 number_checked_poses=len(rear),max_input_step_m=float(np.max(steps)),
                 max_check_step_m=float(np.max(h)),peak_abs_curvature_per_m=float(abs(signed_curv[kidx])),
                 peak_abs_steering_rad=float(np.arctan(WHEELBASE*abs(signed_curv[kidx]))),
                 peak_abs_steering_deg=float(np.degrees(np.arctan(WHEELBASE*abs(signed_curv[kidx])))),
                 peak_steering_station_m=float(sample_s[kidx]),
                 upper_bound_abs_steering_rad=float(np.arctan(WHEELBASE*max(kbound))+ROUND_ALLOWANCE),
                 upper_bound_abs_steering_deg=float(np.degrees(np.arctan(WHEELBASE*max(kbound))+ROUND_ALLOWANCE)),
                 max_between_sample_margin_allowance_m=float(max(sweep)))
    return rear, unit, sample_s, sweep, stats


def check_path(points,trees,cones):
    rear, unit, station, sweep, stats = curve_geometry(points)
    for label, tree in trees.items():
        gaps,indices = cone_distances(rear, unit, tree)
        i = int(np.argmin(gaps))
        cone = int(indices[i])
        interval_bounds = np.minimum(gaps[1:],gaps[:-1]) - sweep
        stats[label] = dict(min_sampled_body_to_flange_m=float(gaps[i]),
                            min_swept_body_to_flange_lower_bound_m=float(min(interval_bounds)),
                            worst_cone_index_zero_based=cone,worst_cone_row=cones[cone].get("row"),
                            worst_cone_xy=tree.data[cone].tolist(),worst_station_m=float(station[i]),
                            worst_rear_xy=rear[i].tolist())
    stats["passes"] = bool(stats["upper_bound_abs_steering_rad"] <= MAX_STEER and
                           stats["actual"]["min_swept_body_to_flange_lower_bound_m"]>0)
    return stats


def check_respawn(car,trees,cones):
    center = np.array(car[:2],dtype=float)
    yaw = float(car[2])
    unit = np.array([math.cos(yaw),math.sin(yaw)])
    rear = center-MID_FROM_REAR*unit
    result = dict(body_center_xy=center.tolist(),rear_xy=rear.tolist(),yaw_rad=yaw)
    for label,tree in trees.items():
        gap,index = cone_distances(rear,unit,tree)
        i = int(index[0])
        result[label] = dict(signed_body_to_flange_m=float(gap[0]),nearest_cone_index_zero_based=i,
                             nearest_cone_xy=tree.data[i].tolist(),nearest_cone_row=cones[i].get("row"))
    result["passes"] = result["actual"]["signed_body_to_flange_m"]>0
    return result


