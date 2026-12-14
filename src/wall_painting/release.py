"""Regenerate every published figure and software metric from source.

Usage: PYTHONPATH=src python -m wall_painting.release --out docs

The simulator does not produce real paint, physical control, force feedback,
verified continuous robot motion, or calibrated robot/manufacturer dynamics.
"""
from __future__ import annotations
import argparse
import csv
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from .coverage import Wall, idealized_coverage, raster_path
from .diagnostics import sample_position_reachability
from .ik import position_ik
from .kinematics import forward_kinematics, joint_positions
from .task import TaskSettings, simulate_task
from .tracking import position_only_joint_samples
from .kinematics import joint_positions as chain_points
from .model.legacy import coursework_joint_bounds

# Preserve the superseded data and GIF used by the independent v1 audit.
_ARCHIVED_V1_BOUNDS = (-np.pi * np.ones(6), np.pi * np.ones(6))

NAVY='#101b2d'; TEAL='#38d8b2'; ORANGE='#f0a768'; PALE='#eff5fa'; GREY='#a9b8c9'; RED='#ff6f7d'


def _set_dark(ax):
    ax.set_facecolor('#152339')
    ax.tick_params(colors=GREY)
    ax.xaxis.label.set_color(GREY)
    ax.yaxis.label.set_color(GREY)
    ax.title.set_color(PALE)
    for spine in ax.spines.values():
        spine.set_color('#31445c')


def _write_preview(out: Path, path: np.ndarray, ratio: float, q: np.ndarray,
                   target: np.ndarray, residual: float):
    wall=Wall()
    fig=plt.figure(figsize=(14.7, 5.7), dpi=148, facecolor=NAVY)
    ax=fig.add_subplot(121,projection='3d')
    ax.set_facecolor(NAVY)
    points=joint_positions(q)
    ax.plot(points[:,0],points[:,1],points[:,2],'-o',color=ORANGE,
            lw=4,markersize=5,label='Coursework 6R FK chain')
    ax.plot(path[:,0],path[:,1],path[:,2],lw=2,color=TEAL,
            alpha=.85,label='Desired raster targets')
    ax.scatter(*target,color='#eab6fa',marker='x',s=68,label='Isolated IK target')
    # Wall surface: targets, not an obstacle contact model.
    xs,zs=np.meshgrid([wall.x_min,wall.x_min+wall.width],[0,wall.height])
    ax.plot_surface(xs,np.ones_like(xs)*wall.y,zs,color='#4ea8c1',alpha=.16)
    ax.set_xlim(-1.6,1.6);ax.set_ylim(-1.8,1.8);ax.set_zlim(-0.5,3.1)
    ax.set_box_aspect((2.7,2.7,3.2),zoom=1.2)
    ax.set_xlabel('X [m]',color=GREY);ax.set_ylabel('Y [m]',color=GREY)
    ax.set_zlabel('Z [m]',color=GREY)
    ax.tick_params(colors=GREY,labelsize=7)
    ax.set_title('SOURCE-DERIVED ROBOT + CARTESIAN TARGETS',pad=17,fontsize=10,color=PALE)
    ax.view_init(23,-64)
    ax.legend(loc='lower left',fontsize=7,facecolor='#1d304b',labelcolor=PALE,edgecolor='#31455b')
    ax2=fig.add_subplot(122)
    _set_dark(ax2)
    cover,_=idealized_coverage(wall,path)
    ax2.imshow(cover.astype(float),origin='lower',extent=(wall.x_min, wall.x_min+wall.width,0,wall.height),
               aspect='auto',cmap='BuGn',vmin=0,vmax=1)
    ax2.plot(path[:,0],path[:,2],color=NAVY,lw=1.6,alpha=.8)
    ax2.set_xlabel('Wall X [m]');ax2.set_ylabel('Wall Z [m]')
    ax2.set_title('IDEALIZED WALL FOOTPRINT — NOT REAL PAINT',pad=16,fontsize=10)
    ax2.grid(color='white',alpha=.14)
    fig.suptitle('WALL PAINTING ROBOT   /   ENGINEERING RECONSTRUCTION',color=PALE,
                 fontsize=17,fontweight='bold',y=.99)
    fig.text(.5,.018,f'{len(path)} target samples  •  geometric footprint {100*ratio:.0f}%  •  isolated IK residual {residual*1000:.2f} mm  •  NO physical motion verified',
             ha='center',color=GREY,fontsize=10)
    fig.tight_layout(rect=(0,.05,1,.93),pad=2.7)
    fig.savefig(out/'simulation_overview.png',dpi=148,bbox_inches='tight',facecolor=fig.get_facecolor())
    plt.close(fig)


def _write_progress(out: Path, baseline, recovered, interrupted, path: np.ndarray):
    fig,axs=plt.subplots(1,2,figsize=(13,4.6),dpi=150,facecolor=NAVY)
    for ax in axs:_set_dark(ax)
    t=np.arange(len(path))
    axs[0].plot(t,100*(t+1)/len(path),color=TEAL,lw=2.8,label='Sample completion')
    axs[0].axvline(48,color=RED,lw=1.7,linestyle='--',label='Fault at target 48')
    axs[0].set(xlabel='Waypoint index',ylabel='Completed samples [%]',title='LOGICAL TASK PROGRESS')
    axs[0].set_ylim(0,105)
    axs[0].legend(facecolor='#22354d',labelcolor=PALE,edgecolor='#31445c',fontsize=8)
    ax=axs[1]
    labels=['Clean','Fault + resume','Fault + halt']
    vals=[baseline.coverage_fraction*100,recovered.coverage_fraction*100,interrupted.coverage_fraction*100]
    bar=ax.bar(labels,vals,color=[TEAL,ORANGE,RED],width=.55)
    for b,v in zip(bar,vals):
        ax.text(b.get_x()+b.get_width()/2,v+1,f'{v:.1f}%',color=PALE,ha='center',fontsize=11,weight='bold')
    ax.set_ylim(0,110);ax.set_ylabel('Theoretical geometric coverage [%]')
    ax.set_title('SCENARIOS / NO REAL PAINT DEPOSITION')
    fig.suptitle('DETERMINISTIC FAULT-RECOVERY SCENARIOS',color=PALE,fontsize=15,fontweight='bold',y=1.03)
    fig.tight_layout(pad=2)
    fig.savefig(out/'task_scenarios.png',bbox_inches='tight',facecolor=fig.get_facecolor())
    plt.close(fig)


def _write_gif(out: Path, points: np.ndarray, frames: int = 30):
    """Animated *desired* wall-raster path, intentionally separate from the arm model."""
    width,height=880,500
    wall_left,wall_top,wall_width,wall_height=150,75,150,345
    # Frame at selected sample indices, including full coverage.
    indexes=np.unique(np.linspace(0,len(points),frames,dtype=int))
    images=[]
    font=ImageFont.load_default()
    for progress in indexes:
        im=Image.new('RGB',(width,height),'#101b2d')
        d=ImageDraw.Draw(im)
        d.text((44,29),'CARTESIAN WALL-COVERAGE DEMONSTRATOR',fill='#edf4f9',font=font)
        d.text((430,29),'SYNTHETIC / PLANNED TARGETS ONLY',fill='#8c9fb5',font=font)
        d.rounded_rectangle((wall_left-3,wall_top-3,wall_left+wall_width+3,wall_top+wall_height+3),
                            radius=5,outline='#8ca0b7',width=2)
        d.rectangle((wall_left,wall_top,wall_left+wall_width,wall_top+wall_height),fill='#24354b')
        painted=points[:progress]
        for j,p in enumerate(painted):
            # Rectangular idealized footprint, visualized at each sample.
            xp=(p[0]+.4)/.8
            zp=p[2]/2.8
            px=wall_left+xp*wall_width
            py=wall_top+(1-zp)*wall_height
            d.rounded_rectangle((px-18,py-10,px+18,py+10),radius=3,fill='#47cbaa')
        if progress:
            p=points[progress-1]
            xp=(p[0]+.4)/.8
            zp=p[2]/2.8
            px=wall_left+xp*wall_width;py=wall_top+(1-zp)*wall_height
            d.ellipse((px-7,py-7,px+7,py+7),fill='#ffbb83')
        d.text((384,131),'ROLLER RASTER PLAN',fill='#f0a768',font=font)
        d.text((384,178),f'WAYPOINTS: {progress:03d} / {len(points)}',fill='#ffffff',font=font)
        d.text((384,211),f'PROGRESS: {100*progress/len(points):5.1f}%',fill='#38d8b2',font=font)
        d.text((384,277),'Wall: 0.8 m x 2.8 m',fill='#b4c3d3',font=font)
        d.text((384,300),'Assumed roller: 0.20 m',fill='#b4c3d3',font=font)
        d.text((384,350),'No IK-tracked robot trajectory',fill='#ffae9f',font=font)
        d.text((384,373),'No collision/contact/paint model',fill='#ffae9f',font=font)
        d.line((383,252,770,252),fill='#405570',width=1)
        images.append(im)
    images[0].save(out/'coverage_animation.gif',save_all=True,append_images=images[1:],
                   duration=115,loop=0,optimize=True)


def _write_kinematic_gif(out: Path, targets: np.ndarray, joints: np.ndarray, frames: int = 40):
    """2D projected 6R chain at solved POSITION-ONLY wall targets.

    Important: frames are independent robot sample poses, NOT physical movement
    or collision-safe trajectories; tool orientation / wall force are unchecked.
    """
    width,height=900,530
    indices=np.unique(np.linspace(0,len(targets)-1,frames,dtype=int))
    images=[];font=ImageFont.load_default()
    def project(point):
        x,y,z=point
        return (int(width*.45 + 108*(.83*x+.58*y)),
                int(height*.77 + 108*(.28*x-.34*y-.90*z)))
    wallcorners=[[-.4,1.,0],[.4,1.,0],[.4,1.,2.8],[-.4,1.,2.8]]
    wallpolygon=[project(v) for v in wallcorners]
    for frame_id in indices:
        im=Image.new('RGB',(width,height),'#0c1829')
        d=ImageDraw.Draw(im)
        d.polygon(wallpolygon,fill='#173748')
        d.line(wallpolygon+[wallpolygon[0]],fill='#489c9f',width=3)
        for v in targets[:frame_id+1]:
            x,y=project(v)
            d.ellipse((x-3,y-3,x+3,y+3),fill='#3ecead')
        pts=[project(v) for v in chain_points(joints[frame_id])]
        d.line(pts,fill='#f3a86f',width=12,joint='curve')
        for k,(x,y) in enumerate(pts):
            r=8 if k in (0,6) else 6
            d.ellipse((x-r,y-r,x+r,y+r),fill='#4e7086',outline='#efaa7d',width=2)
        x,y=pts[-1];d.ellipse((x-6,y-6,x+6,y+6),fill='#51e5bd')
        d.text((35,27),'SIX-AXIS POSITION-IK WALL WAYPOINTS',font=font,fill='#eef7fc')
        d.text((35,55),'COURSEWORK DH MODEL / NOT CALIBRATED KUKA GEOMETRY',font=font,fill='#9db5c8')
        d.text((35,111),f'Waypoint {frame_id+1:03d} / {len(targets)}',font=font,fill='#4ce4bc')
        d.text((35,139),f'Tool XYZ target: {targets[frame_id][0]:+.2f}, {targets[frame_id][1]:+.2f}, {targets[frame_id][2]:+.2f} m',font=font,fill='#f1bc96')
        d.text((35,height-78),'Position-only IK samples; tool pose & obstacle clearance unchecked.',font=font,fill='#dba4a4')
        d.text((35,height-56),'Not a physically valid painting or force-control simulation.',font=font,fill='#dba4a4')
        images.append(im)
    images[0].save(out/'position_ik_robot_animation.gif',save_all=True,
                   append_images=images[1:],duration=125,loop=0,optimize=True)


def build(out: Path, reachability_samples: int = 12) -> dict:
    media=out/'media';data=out/'data'
    media.mkdir(parents=True,exist_ok=True);data.mkdir(parents=True,exist_ok=True)
    wall=Wall();settings=TaskSettings()
    path=raster_path(wall,settings.stroke_width_m,settings.sample_step_m)
    _,ratio=idealized_coverage(wall,path,settings.stroke_width_m)
    clean=simulate_task(wall,settings)
    recovered=simulate_task(wall,settings,fault_at_waypoint=48,recover=True)
    halted=simulate_task(wall,settings,fault_at_waypoint=48,recover=False)
    center=np.array([wall.x_min + wall.width/2,wall.y,wall.height/2])
    solution=position_ik(center,n_restarts=20,joint_bounds=_ARCHIVED_V1_BOUNDS)
    diagnostics=sample_position_reachability(path,count=reachability_samples,joint_bounds=_ARCHIVED_V1_BOUNDS)
    tracking=position_only_joint_samples(path,joint_bounds=_ARCHIVED_V1_BOUNDS)
    corrected=position_only_joint_samples(path)
    _write_preview(media,path,ratio,solution.joints_rad,center,solution.residual_m)
    _write_progress(media,clean,recovered,halted,path)
    _write_gif(media,path)
    _write_kinematic_gif(media,path,tracking.joint_samples_rad)
    with (data/'waypoints.csv').open('w',newline='',encoding='utf-8') as f:
        w=csv.writer(f);w.writerow(['waypoint_id','x_m','y_m','z_m','kind'])
        for i,xyz in enumerate(path): w.writerow([i,*[f'{v:.6f}' for v in xyz],'TARGET_ONLY'])
    with (data/'position_ik_joint_samples.csv').open('w',newline='',encoding='utf-8') as f:
        w=csv.writer(f);w.writerow(['waypoint_id','position_error_m','joint1_rad','joint2_rad','joint3_rad','joint4_rad','joint5_rad','joint6_rad'])
        for i,(q,err) in enumerate(zip(tracking.joint_samples_rad,tracking.position_errors_m)):
            w.writerow([i,f'{err:.9f}',*[f'{angle:.8f}' for angle in q]])
    with (data/'task_event_log.json').open('w',encoding='utf-8') as f:
        json.dump(recovered.events,f,indent=2)
    report={
        'report_title':'2026 source-grounded wall-painting coursework reconstruction',
        'version':'1.0.0',
        'model':'Uncalibrated 2024 Group 9 standard-DH, six-revolute educational reconstruction',
        'wall_reference':{'width_m':wall.width,'height_m':wall.height,'y_m':wall.y,
                          'x_min_m_assumption':wall.x_min},
        'roller_footprint_width_m_assumption':settings.stroke_width_m,
        'raster_waypoint_count':len(path),
        'raster_stroke_count':clean.expected_strokes,
        'idealized_geometric_coverage_fraction':round(ratio,6),
        'one_position_ik_example':{'target_xyz_m':center.tolist(),
                                   'position_only_success':solution.success,
                                   'position_error_m':round(solution.residual_m,9),
                                   'joint_solution_rad':solution.joints_rad.round(6).tolist()},
        'sparse_waypoint_ik':diagnostics,
        'position_only_joint_samples':{
            'sampled_waypoints_checked':len(tracking.position_errors_m),
            'waypoints_within_position_tolerance':tracking.achieved_sample_count,
            'tolerance_m':tracking.tolerance_m,
            'max_position_error_m':round(float(np.max(tracking.position_errors_m)),9),
            'max_joint_increment_rad_per_sample':round(tracking.largest_absolute_joint_step_rad,6),
            'note':'Position-only joint samples follow Cartesian targets numerically. No tool pose, physical time, motor constraints, collisions, clearance, wall contact or actual painting verified.',
        },
        'logic_task_scenarios':{'clean':clean.metrics(),'fault_and_resume':recovered.metrics(),
                                'fault_and_halt':halted.metrics()},
        'interpretation':{
            'coverage':'Geometric 2D footprint only, assumes every desired sample could be executed',
            'task':'Deterministic state transitions using a synthetic clock; paint samples are *logical* events',
            'IK':'Source-derived uncalibrated DH model, position-only IK for all raster samples with sample-wise regularization; no verified continuous-time motion, collision clearance or tool orientation.',
            'prohibited_conclusions':['manufacturer-equivalent KUKA kinematics','paint quality or actual deposition',
                                      'collision-free motion','wall contact force','hardware readiness',
                                      'real recovery-time performance','dynamic torque compliance']
        }
    }
    lower, upper = coursework_joint_bounds()
    report["position_only_with_kuka_limits"] = {
        "joint_limits_source": "KUKA xacro, converted to coursework DH coordinates",
        "joint_limits_rad": np.column_stack((lower, upper)).round(9).tolist(),
        "sample_count": len(corrected.joint_samples_rad),
        "within_position_tolerance": corrected.achieved_sample_count,
        "max_position_error_m": round(float(np.max(corrected.position_errors_m)), 9),
        "largest_sample_step_rad": round(corrected.largest_absolute_joint_step_rad, 9),
        "scope": "Historical 453 mm target frame, position only. Roller pose and collisions unchecked.",
    }
    (data/'metrics.json').write_text(json.dumps(report,indent=2)+'\n',encoding='utf-8')
    return report


def main():
    parser=argparse.ArgumentParser(description='Rebuild GitHub Pages data and figures')
    parser.add_argument('--out',type=Path,default=Path('docs'))
    parser.add_argument('--reachability-samples',type=int,default=12)
    args=parser.parse_args()
    report=build(args.out,args.reachability_samples)
    print(f"generated {args.out}, waypoints={report['raster_waypoint_count']}, samples={report['sparse_waypoint_ik']['checked_sample_waypoints']}, reached={report['sparse_waypoint_ik']['sample_successes_position_only']}")
    print('All measures are computational and idealized; not robot painting validation.')

if __name__=='__main__': main()
