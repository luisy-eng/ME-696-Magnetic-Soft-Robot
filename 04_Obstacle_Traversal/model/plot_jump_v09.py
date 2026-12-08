#!/usr/bin/env python3
"""Render v0.9 recorded trajectory comparison (no extra dynamics assumptions)."""
import argparse,csv,json,math
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
from matplotlib.animation import FuncAnimation, PillowWriter

def loadcsv(path):
    return [{k:float(v) if k not in ('geometry_accepted','full_beyond_step') else v=='True' for k,v in row.items()} for row in csv.DictReader(open(path))]
def main():
    ap=argparse.ArgumentParser();ap.add_argument('--results',type=Path,required=True);ap.add_argument('--figures',type=Path,required=True);args=ap.parse_args()
    args.figures.mkdir(parents=True,exist_ok=True)
    rapid=loadcsv(args.results/'rapid_field_switch_conditional_trace.csv')
    servo=loadcsv(args.results/'actual_servo_rate_screen_trace.csv')
    comp=json.loads((args.results/'v09_comparison.json').read_text())
    fig,ax=plt.subplots(figsize=(9.2,5.2))
    r=np.array([[v['com_x_m']*1000,v['com_z_m']*1000] for v in rapid])
    s=np.array([[v['com_x_m']*1000,v['com_z_m']*1000] for v in servo])
    ax.plot(r[:,0],r[:,1],color='#1b788a',lw=2,label='Hypothetical fast field step; assumed launch')
    ax.plot(s[:,0],s[:,1],color='#bd6e2a',lw=2,label='Actual servo rate — heuristic rate screen')
    ax.add_patch(Rectangle((0,0),.35,1.85,facecolor='#d4a08a',edgecolor='#99563b',label='1.85 mm step'))
    ax.axhline(0,color='black',lw=.8);ax.set(xlabel='COM X (mm)',ylabel='COM Z (mm)',title='ME696 v0.9: Conditional jump flight vs. slow-rotation rate screen')
    ax.grid(alpha=.25);ax.legend(fontsize=8);fig.tight_layout();fig.savefig(args.figures/'v09_trajectory_comparison.png',dpi=180);plt.close(fig)
    # Animation of actual rigid C strip pose from saved trace, not a separately authored jump path.
    L=.0037; theta=np.linspace(-5*np.pi/6,5*np.pi/6,61);rad=L/(5*np.pi/3)
    off=np.column_stack((rad*np.cos(theta),rad*np.sin(theta)));off-=off.mean(axis=0)
    fig,ax=plt.subplots(figsize=(9,4.7))
    ax.add_patch(Rectangle((0,0),.35,1.85,facecolor='#d4a08a',edgecolor='#99563b',label='10t obstacle'))
    ax.axhline(0,color='black',lw=1)
    trail,=ax.plot([],[],color='#4d9eab',alpha=.35,lw=1.3)
    robot,=ax.plot([],[],color='#00677e',lw=4,label='Rigid C profile')
    caption=ax.text(.02,.94,'',transform=ax.transAxes,va='top',fontsize=9)
    ax.set(xlim=(-2.8,3.3),ylim=(-.25,8.4),xlabel='X (mm)',ylabel='Z (mm)',title='Conditional jump: prescribed energy-to-takeoff conversion')
    ax.set_aspect('equal',adjustable='box');ax.grid(alpha=.15);ax.legend(loc='upper right',fontsize=9)
    inds=np.linspace(0,len(rapid)-1,45,dtype=int)
    def draw(n):
        j=inds[n];row=rapid[j];xy=off+np.array([row['com_x_m'],row['com_z_m']]);robot.set_data(xy[:,0]*1000,xy[:,1]*1000)
        trail.set_data(r[:j+1,0],r[:j+1,1]);caption.set_text(f"t={row['t_s']*1000:.1f} ms   |   full strip beyond step: {row['full_beyond_step']}")
        return robot,trail,caption
    anim=FuncAnimation(fig,draw,frames=len(inds),interval=90,blit=True)
    anim.save(args.figures/'v09_conditional_jump.gif',writer=PillowWriter(fps=11));plt.close(fig)
    print('SAVED v09_trajectory_comparison.png and v09_conditional_jump.gif')
if __name__=='__main__':main()
