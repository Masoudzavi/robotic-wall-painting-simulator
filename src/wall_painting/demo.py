"""Create independently reproducible images and metrics, without implying executed painting."""
from __future__ import annotations
import argparse
import json
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from .coverage import Wall, raster_path, idealized_coverage
from .kinematics import forward_kinematics, joint_positions
from .ik import position_ik
from .model.legacy import coursework_joint_bounds


def run(output_dir: Path, stroke_width: float = 0.2):
    output_dir.mkdir(parents=True, exist_ok=True)
    wall = Wall()
    targets = raster_path(wall, stroke_width)
    coverage_grid, coverage_ratio = idealized_coverage(wall, targets, stroke_width)
    target_xyz = np.array([wall.x_min + wall.width/2,wall.y,wall.height/2])
    ik = position_ik(target_xyz, n_restarts=18)
    joints = joint_positions(ik.joints_rad)
    real_end = forward_kinematics(ik.joints_rad)[:3,3]

    fig = plt.figure(figsize=(13,5.4),dpi=150)
    fig.patch.set_facecolor('#f7f9fc')
    ax = fig.add_subplot(121, projection='3d')
    ax.plot(joints[:,0],joints[:,1],joints[:,2],'-o',color='#d66d36',lw=3,markersize=4,label='Legacy DH chain')
    # This path is NOT realized as a continuous robot configuration trajectory.
    ax.plot(targets[:,0],targets[:,1],targets[:,2],color='#219e81',lw=1.2,alpha=.9,label='Desired painting path (targets only)')
    ax.scatter(*target_xyz,s=80,color='#2472b5',marker='x',label='One IK target')
    ax.scatter(*real_end,s=25,color='#a3338b',label='IK end frame')
    xx,zz=np.meshgrid([wall.x_min,wall.x_min+wall.width],[0,wall.height])
    yy=np.ones_like(xx)*wall.y
    ax.plot_surface(xx,yy,zz,alpha=.13,color='#5396b3')
    ax.set(xlabel='X [m]',ylabel='Y [m]',zlabel='Z [m]',title='3D source-derived model + proposed targets')
    ax.set_xlim(-2.5,2.5);ax.set_ylim(-2.2,2.2);ax.set_zlim(-1.8,3.2)
    ax.view_init(elev=25,azim=-64)
    ax.legend(loc='lower left',fontsize=7)
    ax2=fig.add_subplot(122)
    ax2.imshow(coverage_grid.astype(float),origin='lower',extent=(wall.x_min,wall.x_min+wall.width,0,wall.height),aspect='auto',cmap='Greens',vmin=0,vmax=1)
    ax2.plot(targets[:,0],targets[:,2],color='#163a54',lw=.95)
    ax2.set(xlabel='Wall X [m]',ylabel='Wall Z [m]',title='Idealized 2D coverage (not physically validated)')
    ax2.grid(color='white',linewidth=.6,alpha=.5)
    fig.suptitle('MSc coursework reconstruction — Phase 1 engineering audit',weight='bold')
    fig.text(.5,.015,'NOT a demonstration of actual contact, collision-free motion, or tool-orientation control',ha='center',fontsize=8,color='#7c3650')
    fig.tight_layout(rect=(0,.045,1,.95))
    image_path=output_dir/'phase1_preview.png'
    fig.savefig(image_path,bbox_inches='tight')
    plt.close(fig)
    lower, upper = coursework_joint_bounds()
    report = {
        'model':'2024 Group 9 source-derived educational six-revolute-joint DH model; not calibrated KUKA URDF',
        'reference_wall_m':{'width':wall.width,'height':wall.height,'y':wall.y,'x_min_assumed':wall.x_min},
        'assumptions':{'roller_stroke_width_m':stroke_width,'kuka_joint_bounds_dh_rad':np.column_stack((lower, upper)).round(9).tolist()},
        'target_waypoint_count':int(len(targets)),
        'idealized_geometry_only_coverage_fraction':round(coverage_ratio,6),
        'single_point_position_ik':{
            'target_xyz_m':target_xyz.round(6).tolist(),
            'solved_ee_xyz_m':real_end.round(6).tolist(),
            'residual_m':round(ik.residual_m,9),
            'success_position_only':ik.success,
            'joint_solution_rad':ik.joints_rad.round(6).tolist(),
        },
        'not_validated':['physical controller limits','end-effector roller TCP','tool orientation','continuous IK path','self-collision','wall collision','real force control','dynamics','paint deposition','physical robot'],
    }
    report_path=output_dir/'phase1_metrics.json'
    report_path.write_text(json.dumps(report,indent=2)+'\n',encoding='utf-8')
    return image_path, report_path, report


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--output',type=Path,default=Path('outputs'))
    args=parser.parse_args()
    im,rep,report=run(args.output)
    print(f'Preview: {im}\nMetrics: {rep}')
    print('Position-only IK residual (m):', report['single_point_position_ik']['residual_m'])
    print('Theoretical raster coverage ONLY:',report['idealized_geometry_only_coverage_fraction'])
    print('No collision-aware painting motion has been demonstrated.')

if __name__=='__main__':
    main()
