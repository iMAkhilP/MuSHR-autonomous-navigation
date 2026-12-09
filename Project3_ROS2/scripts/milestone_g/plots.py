"""Generate offline diagnostic figures from a full-circuit recording and its replay bundle."""
import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages
from matplotlib.patches import Circle, Rectangle
import numpy as np
from scipy.spatial.transform import Rotation

from evidence import NANO, Recording, jsonl
from mushr_projects.applications.tracking import errors
from mushr_projects.circuits import load_circuit
from mushr_projects.control.reference import wrap
from mushr_projects.visualization.replay import load_replay

BLUE, GREEN, ORANGE, GRAY = '#1675a5', '#18846a', '#b85718', '#545e70'


def chart(ax, x, y, label, color, **options):
    ax.plot(x, y, color=color, label=label, linewidth=1.2, **options)


def decorate(ax, ylabel, xlabel='Simulation time (s)'):
    ax.set(ylabel=ylabel, xlabel=xlabel)
    ax.grid(alpha=.22)
    if ax.get_legend_handles_labels()[0]:
        ax.legend(loc='best', frameon=False, fontsize=8)


def temporal_events(ax, events):
    for event in events:
        color = ORANGE if event['event']=='obstructed_bypass' else GREEN
        ax.axvline(event['time'], color=color, alpha=.3, linewidth=.9)


def trajectory(recording, ref, truth, telemetry, overlays, events):
    fig, ax = plt.subplots(figsize=(9,7), layout='constrained')
    for loop in recording.metadata['barriers']:
        for edge in ('inner','outer'):
            points = np.vstack((loop[edge],loop[edge][0]))
            chart(ax,*points.T,None,GRAY,alpha=.6)
    for i, box in enumerate(recording.metadata['boxes']):
        label = 'Physical obstacle' if i == 0 else None
        if box['shape']=='cylinder':
            patch = Circle((box['x'],box['y']),box['hx'],facecolor=ORANGE,alpha=.7,label=label)
        else:
            patch = Rectangle((box['x']-box['hx'],box['y']-box['hy']),2*box['hx'],2*box['hy'],
                              facecolor=ORANGE,alpha=.7,label=label)
        ax.add_patch(patch)
    chart(ax,*ref.xy.T,'Circuit centerline',GRAY,linestyle='--')
    chart(ax,*telemetry['odometry'][:,:2].T,'Raw odometry',ORANGE,alpha=.85)
    chart(ax,*telemetry['ekf'][:,:2].T,'EKF',BLUE)
    chart(ax,*truth[:,1:3].T,'Physical rear axle','#1e293b',alpha=.8)
    bypass_label = 'Active bypass'
    for event in events:
        row = next(r for r in overlays if r['time']>=event['time'])
        if row['route'] and event['event']=='obstructed_bypass':
            chart(ax,*np.asarray(row['route']).T,bypass_label,GREEN,linestyle='--')
            bypass_label = None
        point = truth[np.argmin(abs(truth[:,0]-event['time'])),1:3]
        ax.scatter(*point,c=GREEN,s=24,zorder=4)
        ax.annotate(event['event'].replace('_',' '),point,xytext=(8,9),textcoords='offset points',fontsize=8)
    ax.set_title('Trajectories and recorded replanning events',loc='left',weight='bold')
    ax.set_aspect('equal')
    decorate(ax,'Map y (m)','Map x (m)')
    return fig


def tracking(recording, ref, truth, overlays, events, plant, states):
    fig, axes = plt.subplots(4,1,figsize=(11,9),sharex=True,layout='constrained')
    steps = []
    i = 0
    for t,x,y,yaw in truth[:,:4]:
        pose = np.array([x,y,0.,yaw])
        i = ref.nearest(pose,i)
        cte,heading,_,_ = errors(pose,ref,i)
        steps.append((t,cte,heading))
    t,cte,heading = np.asarray(steps).T
    chart(axes[0],t,cte,'Cross-track error',BLUE)
    chart(axes[1],t,heading,'Heading error',BLUE)
    body = Rotation.from_quat(states['qpos'][:,3:7],scalar_first=True).inv().apply(states['qvel'][:,:3])
    body += np.cross(states['qvel'][:,3:6],plant._rear_offset)
    chart(axes[2],states['time'],body[:,0],'Physical rear-axle speed',BLUE)
    applications = jsonl(recording.run/'applied.jsonl')
    requests = [r for r in jsonl(recording.run/'received.jsonl') if r['accepted']]
    chart(axes[2],[r['sim_ns']/NANO for r in applications],[r['speed_target_mps'] for r in applications],
          'Applied wheel target',GRAY,drawstyle='steps-post')
    horizon = [(r['time'],np.linalg.norm(np.diff(r['horizon'][:2],axis=0))/.1)
               for r in overlays if len(r.get('horizon',[]))>=2]
    chart(axes[2],*np.asarray(horizon).T,'MPC reference speed from first horizon interval',GREEN,alpha=.8)
    steering = plant.model.joint('buddy_steering_wheel').qposadr[0]
    chart(axes[3],states['time'],states['qpos'][:,steering],'Measured central steering',BLUE)
    chart(axes[3],[r['sim_ns']/NANO for r in applications],[r['steering_ctrl_rad'] for r in applications],
          'Applied steering target',GRAY,drawstyle='steps-post')
    chart(axes[3],[r['stamp_ns']/NANO for r in requests],[r['steering'] for r in requests],
          'Accepted steering request',ORANGE,alpha=.55)
    for limit in (-.32,.32):
        axes[3].axhline(limit,color=GRAY,ls=':',lw=.8)
    for ax, unit in zip(axes,('Cross-track (m)','Heading (rad)','Speed (m/s)','Steering (rad)')):
        temporal_events(ax,events)
        decorate(ax,unit)
    axes[0].set_title('Physical tracking and actuator response',loc='left',weight='bold')
    return fig


def localization(recording, truth, telemetry):
    fig, axes = plt.subplots(3,1,figsize=(11,8),sharex=True,layout='constrained')
    physical = {round(row[0]*NANO):row[1:4] for row in truth}
    for key,label,color in (('odometry','Raw odometry',ORANGE),('ekf','EKF',BLUE)):
        samples = [(t,p[:3]-physical[round(t*NANO)]) for t,p in zip(telemetry[key+'_time'],telemetry[key])
                   if round(t*NANO) in physical]
        times = [t for t,_ in samples]
        residuals = np.array([r for _,r in samples])
        chart(axes[0],times,np.linalg.norm(residuals[:,:2],axis=1),label,color)
        chart(axes[1],times,np.abs(wrap(residuals[:,2])),label,color)
    scans = [r for r in jsonl(recording.path/'localization.jsonl') if r['kind']=='scan']
    for label,select,color in (('Accepted',True,GREEN),('Rejected',False,ORANGE)):
        stamps = [r['ns']/NANO for r in scans if (r['reason']=='accepted')==select]
        axes[2].eventplot(stamps,lineoffsets=1 if select else 0,linelengths=.65,colors=color,label=label)
    axes[2].set(yticks=[0,1],yticklabels=['Rejected','Accepted'],ylim=(-.6,1.6))
    for ax,unit in zip(axes,('XY error (m)','Absolute yaw error (rad)','Wall corrections')):
        decorate(ax,unit)
    axes[0].set_title('Localization errors at matching observation stamps',loc='left',weight='bold')
    return fig


def timing(recording):
    fig, axes = plt.subplots(4,1,figsize=(11,9),sharex=True,layout='constrained')
    trace = jsonl(recording.path/'autonomy.jsonl')
    decisions = [r for r in trace if r.get('prediction_available')]
    stamps = [r['decision_ns']/NANO for r in decisions]
    chart(axes[0],stamps,[r['state_age_ns']/1e6 for r in decisions],'State age at decision',BLUE)
    ekf = [r for r in jsonl(recording.path/'localization_timing.jsonl') if r['kind']=='filtered_publish']
    chart(axes[0],[r['source_ns']/NANO for r in ekf],
          [(r['clock_ns']-r['source_ns'])/1e6 for r in ekf],'Acquisition to EKF publication',GREEN)
    chart(axes[1],stamps,[r['mpc_wall_ms'] for r in decisions],'MPC call',BLUE)
    axes[1].set_yscale('log')
    axes[1].axhline(150,color=ORANGE,linestyle=':',label='150 ms total-work gate')
    for row in trace:
        if row.get('missed_ticks'):
            axes[1].axvline(row['decision_ns']/NANO,color=ORANGE,alpha=.3)
    received = {r['stamp_ns']:r for r in jsonl(recording.run/'received.jsonl') if r['accepted']}
    published = {r['decision_ns']:r for r in decisions if r['drive']}
    applications = jsonl(recording.run/'applied.jsonl')
    first = {}
    for row in applications:
        if row['state']=='drive' and row['stamp_ns'] in published:
            first.setdefault(row['stamp_ns'],row)
    chart(axes[2],[row['sim_ns']/NANO for row in first.values()],
          [(received[k]['wall_monotonic_ns']-published[k]['command_publish_wall_ns'])/1e6 for k in first],
          'Command publication to bridge callback',ORANGE)
    chart(axes[3],[row['sim_ns']/NANO for row in first.values()],
          [(row['sim_ns']-published[k]['observation_ns'])/1e6 for k,row in first.items()],
          'Observation to first application',BLUE)
    watchdog = [r['sim_ns']/NANO for i,r in enumerate(applications)
                if r['state']=='watchdog' and (not i or applications[i-1]['state']!='watchdog')]
    for i,stamp in enumerate(watchdog):
        axes[3].axvline(stamp,color=ORANGE,alpha=.23,label='Watchdog activation' if i==0 else None)
    for ax,unit in zip(axes,('Age (sim ms)','MPC (wall ms, log)','ROS callback (wall ms)','Actuation (sim ms)')):
        decorate(ax,unit)
    axes[0].set_title('Sensor and control timing',loc='left',weight='bold')
    return fig


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source',type=Path)
    parser.add_argument('replay',type=Path)
    parser.add_argument('output',type=Path,nargs='?',help='Defaults to performance_plots/ beside the simulation recording')
    args = parser.parse_args()
    output = args.output or args.source.resolve().parent / 'performance_plots'
    output.mkdir(parents=True,exist_ok=False)
    recording = Recording(args.source)
    reference = load_circuit().course().ref
    with np.load(args.source/'evaluation.npz') as data:
        truth = data['truth'].copy()
    truth[:,0] /= NANO
    with np.load(args.replay/'telemetry.npz') as data:
        telemetry = dict(data)
    overlays = json.loads((args.replay/'overlays.json').read_text())
    events = json.loads((args.replay/'metrics.json').read_text())['events']
    plant,states = load_replay(args.replay)
    graphs = {
        'planned_vs_actual_trajectory': lambda: trajectory(recording,reference,truth,telemetry,overlays,events),
        'trajectory_tracking': lambda: tracking(recording,reference,truth,overlays,events,plant,states),
        'ekf_localization': lambda: localization(recording,truth,telemetry),
        'controller_timing': lambda: timing(recording),
    }
    with PdfPages(output/'diagnostics.pdf') as pdf:
        for name,render in graphs.items():
            fig = render()
            fig.suptitle(f'Technical circuit   |   Seed {recording.metadata["seed"]}   |   {len(recording.metadata["boxes"])} obstacles',
                         fontsize=10,color=GRAY)
            fig.savefig(output/(name+'.png'),dpi=160)
            pdf.savefig(fig)
            plt.close(fig)


if __name__ == '__main__':
    main()
