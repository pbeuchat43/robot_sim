# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Score each requested hairpin from spawn through its first exit and plot the matched Isaac drives."""
import argparse
from collections import Counter
import hashlib
import json
import math
from pathlib import Path
import tomllib

from recorded_schema import current_profile_bytes, decode_record

import numpy as np

from policy_parameters import PARAMS, recorded_parameter_file
from split_sensor import fixture_clearances, motion_samples
from variable_s import ROOT, course_archive, course_scene
from stress_series.shuttle import ShuttleClearance, ShuttleProgress
import closed_loop as geometry


LOOKAHEADS = (.5, .6, .7, .8, .9, 1.)
LAYOUTS = {'original': 'missing', 'marked': 'smooth-outer'}
ENDS = ('east', 'west')
LABELS = {'returned': 'Clear return', 'clearance': 'Lost margin', 'wrong_arm': 'Wrong return',
          'stopped': 'Stopped', 'searching': 'Searching', 'window': 'Time limit'}
COLORS = {'returned': '#cce8dd', 'clearance': '#f5d3cc', 'wrong_arm': '#f5d3cc',
          'stopped': '#dae4ef', 'searching': '#f8ecd3', 'window': '#f8ecd3'}


def read(path):
    return decode_record(path.read_text())


def lookahead_matches(decision, pursuit, adaptive):
    """Check the configured wheel-radius request independently of its accepted endpoint."""
    if decision['adaptive'] is not adaptive:
        return False
    expected = pursuit['lookahead_m']
    speed = decision.get('speed_reference_m_per_s')
    if adaptive and speed is not None:
        expected = min(pursuit['adaptive_max_lookahead_m'], max(pursuit['adaptive_min_lookahead_m'],
                       pursuit['adaptive_min_lookahead_m'] + pursuit['adaptive_lookahead_time_s']*speed))
    return math.isclose(decision.get('preferred_lookahead_m',decision['lookahead_m']), expected, abs_tol=1e-8)


def matched_conditions(setup, profile):
    settings = setup['settings']
    normalized = {k:v for k,v in settings.items()
                  if k not in ('cone_layout','start_station_m','timeout','frames')}
    # Compare each applied mode once. A CLI override supersedes the default recorded in the TOML.
    for name, default in profile['modes'].items():
        setting = 'speed_m_per_s' if name == 'cruise_speed_m_per_s' else name
        if normalized.get(setting) is None:
            normalized[setting] = default
    if 'effective_vio_motion' in setup:
        normalized['vio_motion'] = setup['effective_vio_motion']
    effective = {k:v for k,v in profile.items() if k != 'modes'}
    effective['pursuit'] = {k:v for k,v in profile['pursuit'].items() if k != 'lookahead_m'}
    control = ('policy.py','pan_policy.py','pursuit_gaze.py','cone_geometry.py','drive.py','odometry.py',
               'pan_servo.py','imu.py','pan_imu.py','motion_filter.py','plant.py','camera_setup.py','command_timing.py')
    sensor_and_vehicle = ('perception/adapter.py','perception/cone_track.py','perception/route_tf.py',
                          'models/slash_campus.usda','models/blue_cone.usda','models/camera_rig.py',
                          'models/camera_profiles.py','models/cameras/rigs.json','models/cameras/d455/sensor.usda')
    files = ['autonomy/'+name for name in control] + list(sensor_and_vehicle)
    # Earlier runs performed the final command checks entirely inside drive.py.
    if 'autonomy/command_output.py' in setup['source_sha256']:
        files.append('autonomy/command_output.py')
    files.extend(name for name in setup['source_sha256'] if name.startswith('cone_policy/'))
    sources = {name:setup['source_sha256'][name] for name in files}
    return (normalized, effective, sources, setup['engine'], setup['effective_imu_profile_sha256'], setup['isaac_version'])


def analyze(record):
    layout, end, look = (record[k] for k in ('layout', 'end', 'lookahead_m'))
    adaptive = record.get('adaptive',False)
    folder = ROOT/record['run']
    setup = read(folder/'setup.json')
    cfg = setup['settings']
    profile = tomllib.loads(current_profile_bytes(recorded_parameter_file(folder, setup).read_bytes()).decode())
    full = read(folder/'verification.json')
    if (cfg['cone_layout'] != LAYOUTS[layout] or cfg['course']!='double-turnaround-j08' or end not in ENDS
            or cfg['adaptive'] is not adaptive or look not in LOOKAHEADS or profile['pursuit']['lookahead_m']!=look
            or cfg['pan_rule']!='pursuit-preview' or cfg['command_delay_ms']!=0 or cfg['plant']!='limited'):
        raise ValueError(f"Manifest conflicts with the study configuration in {folder}")
    if any(profile['vehicle'][k]!=v for k,v in PARAMS.vehicle._asdict().items()):
        raise ValueError(f"Vehicle differs from actuator replay in {folder}")
    for key in ('complete','odometry_inputs','command_timing','actuator_replay','independent_steering','boundary_history'):
        if not full['checks'][key]:
            raise ValueError(f"{folder}: failed {key}")
    with (folder/'frames.jsonl').open() as stream:
        rows = [decode_record(line) for line in stream]
    if len(rows)!=cfg['frames'] or any(not lookahead_matches(row['policy'],profile['pursuit'],adaptive) for row in rows):
        raise ValueError(f"Unexpected lookahead or recording length in {folder}")

    scene = course_scene(cfg['course'],cfg['cone_layout'])
    scene_sha256 = hashlib.sha256(scene.read_bytes()).hexdigest()
    if setup['source_sha256'][str(scene.relative_to(ROOT))] != scene_sha256:
        raise ValueError(f"Scoring scene differs from the archived scene in {folder}")
    archive = course_archive(cfg['course'], cfg['cone_layout'])
    design = archive['geometry']
    placement = archive['placements']['j08']
    walls = ShuttleClearance(placement['cones'], design, wall_records=placement.get('wall_cones'))
    poses, directions, bounds = motion_samples(rows,cfg['fps'],cfg['plant'])
    substeps = math.ceil(profile['vehicle']['integration_rate_hz']/cfg['fps'])
    if len(poses) != 1+(len(rows)-1)*substeps:
        raise ValueError("Unexpected replay grid")
    progress = ShuttleProgress(design)
    stop = len(poses)-1
    for i,pose in enumerate(poses):
        progress.update(*pose)
        if progress.visits:
            stop = i
            if progress.visits[0]['end'] != end:
                raise ValueError(f"First visit was to a different bulb in {folder}")
            break
    observed = progress.visits or ([progress.active] if progress.active else [])
    reported = full['visits'][:1] or ([full['unfinished_visit']] if full['unfinished_visit'] else [])
    if observed != reported or any(v['end']!=end for v in observed):
        raise ValueError(f"Independent target-end progress disagrees with verification in {folder}")
    visit = observed[0] if observed else {}
    exit_found = bool(progress.visits)
    mouth, axis = progress.ends[end]
    basis = np.column_stack((axis,[-axis[1],axis[0]]))
    rear_mouth_exit_s = None
    whole_body_exited = False
    if exit_found:
        rear_mouth_exit_s = stop/(substeps*cfg['fps'])
        # The rear axle triggers the legal-exit scorer. Include the rear overhang as it follows.
        projected_heading = directions[stop:]@basis
        extent = np.abs(projected_heading)@[geometry.HALF_LENGTH,geometry.HALF_WIDTH]
        farthest_corner = (poses[stop:,:2]-mouth)@axis + extent
        clear_steps = np.flatnonzero(farthest_corner <= 0.)
        whole_body_exited = bool(len(clear_steps))
        stop = stop+int(clear_steps[0]) if whole_body_exited else len(poses)-1
    clearance = fixture_clearances(poses[:stop+1],directions[:stop+1],bounds[:stop],walls,walls.cones)
    row_gap = clearance['minimum_swept_row_margin_m']
    flange = clearance['minimum_swept_body_to_cone_flange_m']
    if not exit_found and not all(math.isclose(value, full[key], abs_tol=1e-7)
            for key,value in [('minimum_swept_row_margin_m', row_gap),('minimum_swept_body_to_cone_flange_m',flange)]):
        raise ValueError(f"Replayed clearances disagree with verification in {folder}")

    rear = poses[:stop+1,:2]-profile['vehicle']['wheelbase_m']/2*directions[:stop+1]
    xy = (rear-mouth)@basis
    center_q = float((design['landmarks'][end+'_center']-mouth)@axis)
    arm = visit.get('entry_arm')
    angle = 0.
    if arm:
        out = xy[:,0] >= center_q
        if np.any(out):
            heading = np.arctan2(xy[out,0]-center_q, xy[out,1]*(1 if arm=='left' else -1))
            angle = float(np.degrees(heading).max())
            last_out = np.flatnonzero(out)[-1]
            if angle>90 and last_out<len(xy)-1 and xy[last_out,1]*(1 if arm=='left' else -1)<0:
                angle = 180.
    if exit_found:
        stage = 'at exit mouth'
    elif angle >= 180.:
        stage = 'outgoing arm'
    elif angle > 90.:
        stage = 'return half of semicircle'
    elif angle > 0.:
        stage = 'entry half of semicircle'
    else:
        stage = 'before semicircle'

    scope = rows[:stop//substeps+1]
    terminal = scope[-1]
    zero_tail = 0
    for row in reversed(scope):
        if row['command']['speed_m_per_s']!=0.: break
        zero_tail+=1
    if min(row_gap,flange) <= 0.:
        outcome = 'clearance'
    elif exit_found and not whole_body_exited:
        outcome = 'window'
    elif exit_found:
        outcome = 'returned' if visit['legal_return'] else 'wrong_arm'
    elif terminal['pan']['search_phase']=='parked' and zero_tail:
        outcome = 'stopped'
    elif zero_tail and terminal['pan']['mode']=='search':
        outcome = 'searching'
    else:
        outcome = 'window'
    failed_checks = [k for k,v in full['checks'].items() if not v]
    interlocked = [r['policy']['state']=='driving' and r['command']['speed_m_per_s']==0. for r in rows]
    semicircle = [r for r,pos in zip(scope,xy[::substeps]) if pos[0]>=center_q]
    active_modes = Counter(r['policy']['path_mode'] for r in semicircle if r['command']['speed_m_per_s']>0.)
    metric = dict(layout=layout,end=end,lookahead_m=look,run=record['run'], outcome=outcome,visit=visit,
                  rear_mouth_exit_s=rear_mouth_exit_s,whole_body_exited=whole_body_exited,
                  start_station_m=cfg['start_station_m'],frames=len(rows),fps=cfg['fps'],fresh=full['fresh_results'],
                  scene_sha256=scene_sha256,policy_parameters_sha256=setup['policy_parameters_sha256'],
                  whole_run_interlocked_positive_plans=sum(interlocked),target_section_frames=len(scope),
                  target_section_fresh=sum(r['input_fresh'] for r in scope),
                  target_section_interlocked_positive_plans=sum(interlocked[:len(scope)]),
                  semicircle_capture_count=len(semicircle),semicircle_positive_command_path_modes=dict(active_modes),
                  traveled_to_exit_or_end_m=float(np.linalg.norm(np.diff(rear,axis=0),axis=1).sum()),
                  angle_around_bulb_deg=angle,furthest_stage=stage,final_rear_xy_from_mouth_m=xy[-1].tolist(),
                  time_to_exit_or_end_s=stop/(substeps*cfg['fps']),final_zero_command_s=zero_tail/cfg['fps'],
                  final_planner_reason=terminal['policy']['reason'],final_search_phase=terminal['pan']['search_phase'],
                  final_search_extrema_completed=terminal['pan']['search_extrema_completed'],
                  row_clearance_m=row_gap,flange_clearance_m=flange,
                  sampled_row_intersection=clearance['sampled_row_intersection'],
                  full_recording_row_clearance_m=full['minimum_swept_row_margin_m'],
                  full_recording_flange_clearance_m=full['minimum_swept_body_to_cone_flange_m'],
                  full_recording_failed_checks=failed_checks)
    # Retain the exact exit pose in the plotting trace even when it falls between exposures.
    trace = np.vstack((xy[::substeps], xy[-1]))
    surveyed = ([(line-mouth)@basis for line in walls.labeled_walls.values()], (walls.cones-mouth)@basis, center_q)
    return metric, trace, surveyed, matched_conditions(setup,profile), setup['spawn_base_xy_yaw']


def plots(metrics, traces, scenes, dest):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.lines import Line2D
    from matplotlib.patches import Rectangle

    plt.rcParams.update({'font.family':'DejaVu Sans','text.color':'#243848','axes.labelcolor':'#243848',
                         'xtick.color':'#365369','ytick.color':'#365369'})
    fig, ax = plt.subplots(figsize=(12,5.1))
    fig.subplots_adjust(left=.19,right=.99,top=.78,bottom=.17)
    fig.text(.02,.94,'Opposite-arm returns by pure-pursuit lookahead',fontsize=18,weight='bold')
    fig.text(.02,.875,'Each cell gives the driving outcome, angular progress around the U, and the minimum vehicle clearance.',
             fontsize=10)
    order = [(end,layout) for end in ENDS for layout in LAYOUTS]
    for r in metrics:
        i,j = LOOKAHEADS.index(r['lookahead_m']),order.index((r['end'],r['layout']))
        color=COLORS[r['outcome']]
        ax.add_patch(Rectangle((i-.48,j-.46),.96,.92,facecolor=color,edgecolor='none'))
        label = 'Exit · lost margin' if r['outcome']=='clearance' and r['visit'].get('legal_return') else LABELS[r['outcome']]
        ax.text(i,j-.1,label,ha='center',va='center',weight='bold',fontsize=11)
        margin=100*min(r['row_clearance_m'],r['flange_clearance_m'])
        ax.text(i,j+.19,f"{r['angle_around_bulb_deg']:.0f}°   ·   {margin:.1f} cm",ha='center',va='center',fontsize=10)
    ax.set_xlim(-.5,5.5)
    ax.set_ylim(3.5,-.5)
    ax.set_xticks(range(len(LOOKAHEADS)),[f"{v:.1f} m" for v in LOOKAHEADS])
    ax.xaxis.tick_top()
    ax.set_yticks(range(4),[f"{end.title()}  ·  {'original' if layout=='original' else 'smooth outer'}"
                            for end,layout in order])
    ax.tick_params(length=0,pad=7)
    for spine in ax.spines.values(): spine.set_visible(False)
    fig.text(.02,.095,'0° = turn-in or earlier     ·     90° = geometric nose     ·     180° = end of semicircle     ·     Searching = sweep active at the time limit',fontsize=10)
    fig.text(.02,.045,'A clear return requires reaching the opposite-arm mouth and positive swept body clearance to every surveyed row and cone flange.',
             fontsize=9)
    fig.savefig(dest/'outcomes.png',dpi=160)
    plt.close(fig)

    palette = ('#3b7293','#d0641c','#38835c','#a44067','#6864a8','#927121')
    fig, axs = plt.subplots(2,2,figsize=(10.4,7.5),sharex=True,sharey=True)
    fig.subplots_adjust(left=.075,right=.985,top=.845,bottom=.16,hspace=.23,wspace=.1)
    fig.text(.02,.94,'Rear-axle paths around each semicircle',fontsize=18,weight='bold')
    fig.text(.02,.89,'Arrows show entry direction. Triangles mark cones along surveyed rows. The dotted line marks 90°.',
             fontsize=10)
    # Keep a shared scale across the four panels while including all terminal stalls.
    stalled_q = [r['final_rear_xy_from_mouth_m'][0] for r in metrics if not r['visit'].get('legal_return')]
    xmin=min([4.8,*[v-.3 for v in stalled_q]])
    for (i,end) in enumerate(ENDS):
        for j,layout in enumerate(LAYOUTS):
            axis=axs[i,j]
            walls,cones,center_q=scenes[end,layout]
            for wall in walls:
                axis.plot(*wall.T,color='#b4bfc7',lw=1.1,zorder=1)
            axis.plot([center_q,9.1],[0.,0.],color='#65717c',ls=':',lw=1.15,zorder=1)
            axis.scatter(*cones.T,marker='^',color='#465d6c',s=17,zorder=3)
            for k,look in enumerate(LOOKAHEADS):
                r,trace=traces[end,layout,look]
                axis.plot(*trace.T,color=palette[k],lw=1.5,alpha=.82)
                if not r['visit'].get('legal_return'):
                    axis.scatter(*trace[-1],s=30,color=palette[k],edgecolor='white',lw=.6,zorder=5)
            entry = traces[end,layout,LOOKAHEADS[0]][1]
            start,tip = [np.flatnonzero(entry[:,0]>=q) for q in (5.55,5.88)]
            if len(tip) and len(start):
                axis.annotate('',xy=entry[tip[0]],xytext=entry[start[0]],
                              arrowprops=dict(arrowstyle='-|>',color='#293b48',lw=1.3,mutation_scale=13))
            axis.set(aspect='equal',xlim=(xmin,9.1),ylim=(-1.68,1.68),
                     title=f"{end.title()}   /   {'Original placement' if layout=='original' else 'Smooth outer curve'}")
            axis.spines[['top','right']].set_visible(False)
            axis.grid(color='#e6eaec',lw=.65)
            axis.set_axisbelow(True)
    handles=[Line2D([],[],color=c,lw=2.3,label=f'{r:.1f} m') for c,r in zip(palette,LOOKAHEADS)]
    handles.append(Line2D([],[],marker='o',linestyle='',color='#415363',label='Unfinished endpoint'))
    fig.legend(handles=handles,loc='lower center',bbox_to_anchor=(.5,.015),frameon=False,ncol=len(handles))
    fig.text(.5,.105,'Distance along the bulb axis (m)',ha='center',fontsize=10)
    fig.text(.015,.52,'Left of the outward axis (m)',ha='center',va='center',rotation=90,fontsize=10)
    fig.savefig(dest/'traces.png',dpi=160)
    plt.close(fig)


def compare(folder, report, assets):
    metrics, traces, scenes = [], {}, {}
    reference, starts = None, {}
    for end in ENDS:
        for layout in LAYOUTS:
            for look in LOOKAHEADS:
                record = read(folder/f'{layout}-{end}-{look:.1f}.json')
                if (record['end'],record['layout'],record['lookahead_m'])!=(end,layout,look):
                    raise ValueError(f"Unexpected condition in {record}")
                metric,trace,scene,settings,spawn = analyze(record)
                if reference is not None and reference!=settings:
                    raise ValueError(f"Matched controller, sensor or plant settings changed in {record['run']}")
                if end in starts and starts[end]!=spawn:
                    raise ValueError(f"Matched spawn changed at the {end} end")
                reference,starts[end] = settings,spawn
                metrics.append(metric)
                traces[end,layout,look] = metric, trace
                scenes[end,layout] = scene
    report.parent.mkdir(parents=True,exist_ok=True)
    assets.mkdir(parents=True,exist_ok=True)
    settings,_,_,engine,_,isaac_version=reference
    conditions = {key:settings[key] for key in ('camera_model','pan_rule','odometry','vio_motion','offset_mode',
                                                'plant','adaptive','speed_m_per_s','fps','command_delay_ms')}
    report.write_text(json.dumps(dict(course='double-turnaround-j08',pan='pursuit-preview',settings=conditions,
                     isaac_version=isaac_version,detector_engine_sha256=engine['engine_sha256'],
                     target='first opposite-arm return at the specified end, with positive swept row and cone clearance from spawn until the whole chassis clears the exit mouth',
                     angular_progress='maximum polar angle of the rear axle around the surveyed semicircle center, measured from the entry arm',
                     clearance=dict(method='conservative swept clearance over actuator subarcs to surveyed row lines and physical cone flanges',
                                    vehicle_length_m=2*geometry.HALF_LENGTH,vehicle_width_m=2*geometry.HALF_WIDTH,
                                    cone_flange_radius_m=geometry.FLANGE),
                     comparison='24 drives, one per end, layout and fixed pure-pursuit lookahead', runs=metrics),
                     indent=2, allow_nan=False)+'\n')
    plots(metrics,traces,scenes,assets)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('batch',nargs='?',type=Path,default=ROOT/'.local/uturn-lookahead-study')
    parser.add_argument('--report',type=Path,default=ROOT/'docs/uturn-lookahead/results.json')
    parser.add_argument('--assets',type=Path,default=ROOT/'docs/uturn-lookahead')
    args=parser.parse_args()
    compare(args.batch,args.report,args.assets)
