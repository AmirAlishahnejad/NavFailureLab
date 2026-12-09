#!/usr/bin/env python3
"""Offline top-view replay of NavFailureLab E01 trials (no ROS/Gazebo runtime).
Reads the actual SDF collision primitives and timestamped CSVs. Only E01's
simple model/link poses and fixed-geometry planar projection are supported.
"""
import argparse
import csv
import itertools
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter
from matplotlib.patches import Polygon
import numpy as np


def pose(node):
    p = node.find('pose')
    if p is None:
        return np.zeros(3), np.eye(3)
    if any(p.get(a) for a in ('relative_to', 'frame', 'rotation_format', 'degrees')):
        raise ValueError('Unsupported explicit SDF pose frame/format')
    x, y, z, r, pitch, yaw = map(float, p.text.split())
    cr, sr = np.cos(r), np.sin(r)
    cp, sp = np.cos(pitch), np.sin(pitch)
    cy, sy = np.cos(yaw), np.sin(yaw)
    R = np.array([[cy,-sy,0],[sy,cy,0],[0,0,1]]) @ np.array([[cp,0,sp],[0,1,0],[-sp,0,cp]]) @ np.array([[1,0,0],[0,cr,-sr],[0,sr,cr]])
    return np.array([x,y,z]), R


def hull(points):
    pts = sorted(set(map(tuple, np.round(points, 10))))
    def cross(a,b,c):
        return (b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0])
    def half(seq):
        out = []
        for p in seq:
            while len(out) >= 2 and cross(out[-2], out[-1], p) <= 0:
                out.pop()
            out.append(p)
        return out
    return np.array(half(pts)[:-1] + half(reversed(pts))[:-1])


def primitives(model, include_model_pose=False):
    # SDF 1.5/1.6 default pose semantics: collision in link, link in model.
    mt, mr = pose(model) if include_model_pose else (np.zeros(3),np.eye(3))
    polys = []
    theta = np.linspace(0, 2*np.pi, 96, endpoint=False)
    for link in model.findall('link'):
        lt, lr = pose(link)
        for col in link.findall('collision'):
            ct, cr = pose(col)
            g = col.find('geometry')
            if g is None:
                raise ValueError('Collision without geometry')
            if g.find('box') is not None:
                sizes = np.array(list(map(float,g.findtext('box/size').split()))) / 2
                pts = np.array(list(itertools.product(*[[-a,a] for a in sizes])))
            elif g.find('cylinder') is not None:
                radius = float(g.findtext('cylinder/radius'))
                height = float(g.findtext('cylinder/length'))
                pts = np.array([[radius*np.cos(t),radius*np.sin(t),z] for t in theta for z in (-height/2,height/2)])
            elif g.find('sphere') is not None:
                radius = float(g.findtext('sphere/radius'))
                center = mt + mr @ (lt + lr @ ct)
                polys.append(center[:2]+radius*np.column_stack((np.cos(theta),np.sin(theta))))
                continue
            else:
                raise ValueError(f'Unsupported collision geometry: {col.get("name")}')
            pts = (pts @ cr.T + ct) @ lr.T + lt
            pts = pts @ mr.T + mt
            polys.append(hull(pts[:,:2]))
    if not polys:
        raise ValueError(f'No collision shapes for {model.get("name")}')
    return polys


def read_csv(path, columns, allow_duplicate_times=False):
    with path.open(newline='') as f:
        a = np.array([[float(r[c]) for c in columns] for r in csv.DictReader(f)],dtype=float)
    if a.ndim != 2 or len(a)<2 or not np.isfinite(a).all():
        raise ValueError(f'Insufficient/nonfinite samples: {path}')
    a = a[np.argsort(a[:,0],kind='stable')]
    if not allow_duplicate_times and np.any(np.diff(a[:,0])<=0):
        raise ValueError(f'Duplicate timestamps: {path}')
    return a


def at(a,t):
    if t < a[0,0]-1e-8 or t > a[-1,0]+1e-8:
        return None
    i = np.searchsorted(a[:,0],t)
    if 0 < i < len(a) and a[i,0]-a[i-1,0] > .25 and a[i,0]-t > 1e-8 and t-a[i-1,0]>1e-8:
        return None
    return np.array([np.interp(t,a[:,0],a[:,j]) for j in range(1,a.shape[1])])


def rotate(poly,x,y,yaw):
    c,s = np.cos(yaw),np.sin(yaw)
    return poly @ np.array([[c,s],[-s,c]]) + [x,y]


def draw_run(run, root, robot_sdf, fps, speed, gif):
    summary = json.loads((run/'summary.json').read_text())
    scenario = summary['scenario']
    if not summary.get('metrics_valid') or not summary.get('obstacle_valid'):
        raise ValueError(f'Invalid metrics: {run}')
    start = float(summary['mission_start_sim_s'])
    end = float(summary['mission_end_sim_s'])
    robot = read_csv(run/'ground_truth.csv',['sim_time_s','x','y','yaw'])
    robot[:,3] = np.unwrap(robot[:,3])
    obstacle = read_csv(run/'obstacle_pose.csv',['sim_time_s','x','y'])
    contact = read_csv(run/'collision_count.csv',['received_sim_time_s','collision_count'], allow_duplicate_times=True)
    # collision counter timestamps are receipt times, not physics event times.
    contact_time = next((t for t,n in contact if n>0),None)
    lo = max(start,robot[0,0],obstacle[0,0]); hi = min(end,robot[-1,0],obstacle[-1,0])
    if hi <= lo:
        raise ValueError('No common mission-time coverage')
    world_file = root/scenario['world']
    world = ET.parse(world_file).getroot().find('world')
    robot_model = ET.parse(robot_sdf).getroot().find('model')
    robot_shapes = primitives(robot_model)
    moving = world.find("model[@name='crossing_obstacle']")
    if moving is None:
        raise ValueError('This replay supports the E01 crossing obstacle only')
    # The crossing recorder logs the cylinder link centre. For S02B its sole
    # link and collision have identity poses and its orientation is fixed.
    links = moving.findall('link')
    if len(links)!=1 or links[0].find('pose') is not None or any(c.find('pose') is not None for c in links[0].findall('collision')):
        raise ValueError('Unsupported obstacle centre offset')
    if not np.allclose(pose(moving)[1],np.eye(3)):
        raise ValueError('Unsupported obstacle rotation')
    obs_shapes = primitives(moving)
    walls = []
    for m in world.findall('model'):
        if m is moving:
            continue
        if m.findtext('static','false').lower()!='true':
            raise ValueError(f'Unlogged moving model: {m.get("name")}')
        walls.extend(primitives(m,True))
    if not walls:
        raise ValueError('No explicit static wall geometry')
    allwalls = np.vstack(walls)
    bounds = (allwalls.min(axis=0)-.12, allwalls.max(axis=0)+.12)
    goal = scenario['goal_pose']; initial = scenario['initial_pose']
    controller = summary['controller'].upper()
    result = summary['status']; count = summary['collision_count']
    out = run/'replay'; out.mkdir(exist_ok=True)
    # Keep outputs separate from original data and never silently overwrite.
    names = ['trajectory.png','trajectory.svg'] + (['replay.gif'] if gif else [])
    if any((out/n).exists() for n in names):
        raise FileExistsError(f'Existing replay outputs in {out}; move them before rerunning')
    fig,ax = plt.subplots(figsize=(6.4,6.8),dpi=110)
    fig.subplots_adjust(left=.12,right=.96,bottom=.15,top=.88)
    ax.set_aspect('equal',adjustable='box')
    ax.set_xlim(bounds[0][0],bounds[1][0]); ax.set_ylim(bounds[0][1],bounds[1][1])
    ax.set_xlabel('World x (m)'); ax.set_ylabel('World y (m)'); ax.grid(alpha=.22)
    ax.set_title(f'{controller} | {scenario["scenario_id"]}\n{result} | recorded contact episodes: {count}')
    for p in walls:
        ax.add_patch(Polygon(p,closed=True,facecolor='.6',edgecolor='.3',zorder=2))
    ax.plot(initial['x'],initial['y'],'o',color='.35',ms=4,label='Start (scenario)')
    ax.plot(goal['x'],goal['y'],'*',color='green',ms=9,label='Goal (map; assumed aligned)')
    ax.plot([initial['x'],goal['x']],[initial['y'],goal['y']],':',color='.55',lw=1)
    rline, = ax.plot([],[],color='tab:blue',lw=1.5,label='Robot ground truth')
    oline, = ax.plot([],[],color='tab:orange',lw=1.4,ls='--',label='Obstacle measured path')
    rp = [ax.add_patch(Polygon(p,closed=True,fc='tab:blue',ec='black',lw=.6,zorder=5)) for p in robot_shapes]
    op = [ax.add_patch(Polygon(p,closed=True,fc='tab:orange',ec='black',lw=.6,zorder=4)) for p in obs_shapes]
    heading, = ax.plot([],[],color='white',lw=1.3,zorder=6)
    contact_marker, = ax.plot([],[],'x',color='red',ms=8,mew=1.5,label='First contact (receipt time)')
    stamp = ax.text(.02,.98,'',transform=ax.transAxes,va='top',fontsize=9,bbox=dict(facecolor='white',alpha=.9,edgecolor='none'))
    ax.legend(loc='upper center',bbox_to_anchor=(.5,-.10),ncol=2,fontsize=7.6,frameon=False)
    fig.text(.5,.015,'SDF collision geometry, planar projection | no visual mesh reconstruction',ha='center',fontsize=7.5)
    def trail(a,t):
        mask = (a[:,0]>=lo)&(a[:,0]<=t)
        p = a[mask,:3]
        # Break paths across unobserved gaps instead of connecting them.
        if len(p)>1:
            p = np.insert(p,np.where(np.diff(p[:,0])>.25)[0]+1,np.nan,axis=0)
        return p[:,1],p[:,2]
    def update(t):
        rline.set_data(*trail(robot,t)); oline.set_data(*trail(obstacle,t))
        r = at(robot,t); o = at(obstacle,t)
        for p, shape in zip(rp,robot_shapes):
            p.set_visible(r is not None)
            if r is not None: p.set_xy(rotate(shape,*r))
        for p, shape in zip(op,obs_shapes):
            p.set_visible(o is not None)
            if o is not None: p.set_xy(shape+o[:2])
        if r is None: heading.set_data([],[])
        else: heading.set_data([r[0],r[0]+.065*np.cos(r[2])],[r[1],r[1]+.065*np.sin(r[2])])
        if contact_time is not None and lo<=contact_time<=t:
            c = at(robot,contact_time)
            if c is not None: contact_marker.set_data([c[0]],[c[1]])
        else: contact_marker.set_data([],[])
        dist = np.linalg.norm(r[:2]-o[:2]) if r is not None and o is not None else None
        stamp.set_text(f't = {t-start:.2f} s (sim)\n'+(f'Center distance: {dist:.3f} m' if dist is not None else 'Missing pose data') + ('\nContact recorded' if contact_time is not None and t>=contact_time else ''))
    update(hi)
    # On the static summary, also show synchronized silhouettes at contact.
    if contact_time is not None and lo<=contact_time<=hi:
        r,o = at(robot,contact_time),at(obstacle,contact_time)
        extras=[]
        if r is not None and o is not None:
            for shape in robot_shapes:
                extras.append(ax.add_patch(Polygon(rotate(shape,*r),closed=True,fc='tab:blue',ec='tab:blue',alpha=.30,zorder=3)))
            for shape in obs_shapes:
                extras.append(ax.add_patch(Polygon(shape+o[:2],closed=True,fc='tab:orange',ec='tab:orange',alpha=.30,zorder=3)))
        ax.set_title(f'{controller} | {scenario["scenario_id"]}\n{result} | first contact observed at {contact_time-start:.2f} s')
    else: extras=[]
    fig.savefig(out/'trajectory.png',dpi=180); fig.savefig(out/'trajectory.svg')
    for a in extras: a.remove()
    ax.set_title(f'{controller} | {scenario["scenario_id"]}\n{result} | playback {speed:g}x simulation time')
    if gif:
        frames = np.r_[np.arange(lo,hi,speed/fps),hi]
        ani=FuncAnimation(fig,update,frames=frames,interval=1000/fps,blit=False,repeat=False)
        ani.save(out/'replay.gif',writer=PillowWriter(fps=fps),dpi=90)
    plt.close(fig)
    print(f'{controller}: {out} | observed common interval {lo-start:.3f}..{hi-start:.3f}s')
    shape=np.vstack(robot_shapes)
    print('Robot projected collision extent (x, y) m:', np.ptp(shape,axis=0).round(5))
    print('Obstacle projected collision extent (x, y) m:', np.ptp(np.vstack(obs_shapes),axis=0).round(5))


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root',type=Path,default=Path.cwd())
    g=p.add_mutually_exclusive_group(required=True); g.add_argument('--batch',type=Path); g.add_argument('--run',type=Path)
    p.add_argument('--robot-sdf',type=Path,default=Path('/opt/ros/humble/share/turtlebot3_gazebo/models/turtlebot3_burger/model.sdf'))
    p.add_argument('--fps',type=int,default=8); p.add_argument('--speed',type=float,default=2); p.add_argument('--no-gif',action='store_true')
    a=p.parse_args(); root=a.root.resolve()
    if a.fps<=0 or a.speed<=0: p.error('fps and speed must be positive')
    if a.batch:
        records=json.loads((root/a.batch/'batch_summary.json').read_text())
        runs=[Path(r['summary_path']).parent for r in records]
    else: runs=[root/a.run]
    if not runs: raise ValueError('No runs')
    for run in runs: draw_run(run,root,a.robot_sdf,a.fps,a.speed,not a.no_gif)

if __name__=='__main__': main()
