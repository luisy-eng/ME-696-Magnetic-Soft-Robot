import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import Rectangle, FancyArrowPatch
from pathlib import Path
p=Path(__file__).parent/'figures';p.mkdir(exist_ok=True)
plt.rcParams.update({'font.size':10,'axes.spines.top':False,'axes.spines.right':False,'figure.dpi':150})
# Source: terminal output of v25_final_settling, sampled every 20 ms.
t=np.arange(0,201,20); x=[.042738,1.25153703,2.59630249,3.94105664,6.32356534,9.64055988,12.51659604,14.98646768,17.18574677,17.2651588,17.23100114]; z=[.68981646,5.4507049,6.90867327,4.44397967,3.44051164,3.35695484,3.47437607,3.46520903,.30650438,.41098069,.09249962]
f,a=plt.subplots(1,2,figsize=(9,2.9));a[0].plot(x,z,'o-',label='COM, 20 ms samples');a[0].add_patch(Rectangle((2.542804,0),1,1.85,color='0.65',label='Obstacle'));a[0].set(xlabel='Horizontal position (mm)',ylabel='Height (mm)',ylim=(0,7.5));a[0].legend(fontsize=8);a[1].plot(t,x,'o-',label='Horizontal');a[1].plot(t,z,'s-',label='Vertical');a[1].axvline(37,ls=':',color='0.4',label='Field off');a[1].set(xlabel='Time (ms)',ylabel='COM coordinate (mm)');a[1].legend(fontsize=8);f.tight_layout();f.savefig(p/'trajectory.pdf');plt.close(f)
f,a=plt.subplots(1,2,figsize=(8.8,2.65));labels=['1.1 mm gap\n1 mm width','1.1 mm gap\n0.3 mm width','1.8 mm gap\n1 mm width'];a[0].bar(labels,[-.020286,-.020286,.649486]);a[0].axhline(0,color='k',lw=.8);a[0].set(ylabel='Minimum clearance bound (mm)');a[0].tick_params(axis='x',labelsize=8);a[1].bar(['12 / 4 µs','12 / 2 µs','24 / 1 µs'],[.649486,.145071,.610012]);a[1].set(ylabel='Minimum clearance bound (mm)',xlabel='Segments / time step');f.tight_layout();f.savefig(p/'clearance.pdf');plt.close(f)
f,a=plt.subplots(figsize=(7.5,2.55));a.plot([1625,1650,1675,1700],[6,8.5714286,11.7647059,14.7420147],'o-');a.set(xlabel='Rotor command pulse width (µs)',ylabel='Average speed (RPM)');a.grid(alpha=.2);f.tight_layout();f.savefig(p/'calibration.pdf');plt.close(f)
# Conceptual schematic, not a photograph or field solution.
f,a=plt.subplots(figsize=(8,2.6));a.set_xlim(0,12);a.set_ylim(0,4);a.axis('off');a.add_patch(Rectangle((2,2.1),8,.18,color='#95aebc'));a.add_patch(Rectangle((4,2.28),4,.25,fill=False,edgecolor='#537786'));xx=np.linspace(5,7,100);a.plot(xx,2.55+.35*np.sin((xx-5)*np.pi/2),lw=4,color='#234f7d');a.add_patch(Rectangle((5.35,.85),.65,.7,color='#bb554b'));a.add_patch(Rectangle((6,.85),.65,.7,color='#3976a6'));a.text(5.67,1.18,'N',ha='center',color='white');a.text(6.32,1.18,'S',ha='center',color='white');a.add_patch(Rectangle((4.2,.4),3.6,.35,color='#64748b'));a.annotate('X/Y stage',xy=(7.7,.55),xytext=(10,.55),arrowprops={'arrowstyle':'->'},va='center');a.annotate('Rotating N52 cube',xy=(6.6,1.2),xytext=(9,1.4),arrowprops={'arrowstyle':'->'});a.annotate('Soft strip in dish',xy=(6,2.9),xytext=(8.2,3.5),arrowprops={'arrowstyle':'->'});a.annotate('Stationary acrylic',xy=(2.5,2.2),xytext=(.2,3.1),arrowprops={'arrowstyle':'->'});a.annotate('',xy=(4,.55),xytext=(2.8,.55),arrowprops={'arrowstyle':'<->'});a.annotate('',xy=(5.3,1.7),xytext=(6.8,1.7),arrowprops={'arrowstyle':'<->','connectionstyle':'arc3,rad=-.4'});f.tight_layout();f.savefig(p/'apparatus.pdf');plt.close(f)
# Published fabrication schematic; simplified, not actual apparatus or measured geometry.
f,a=plt.subplots(figsize=(9,2.0));a.set_xlim(0,12);a.set_ylim(0,2.5);a.axis('off');
for i,title in enumerate(['1. Mix','2. Cast, cure, cut','3. Magnetize','4. Release']):
 x=3*i;a.text(x+1.4,2.3,title,ha='center',weight='bold',fontsize=10);a.add_patch(Rectangle((x+.1,.15),2.6,1.9,fill=False,ec='.75',lw=.8))
 if i==0:
  a.add_patch(Rectangle((x+.6,.8),1.6,.7,fc='#c2d8df',ec='#527487'));a.scatter(x+.7+np.array([.1,.45,.9,1.2,.2,.7,1.1]),[1,1.2,1.05,1.28,1.4,1.4,1.4],s=10,color='#405366');a.text(x+1.4,.45,'Silicone + NdFeB\n1:1 mass',ha='center',fontsize=8)
 elif i==1:
  a.add_patch(Rectangle((x+.4,.85),2,.18,fc='#aabcc3'));a.add_patch(Rectangle((x+.5,1.04),1.8,.15,fc='#537786'));a.plot([x+1.8,x+1.8],[1.75,1.15],color='#bb554b',lw=1.6);a.text(x+1.4,.45,'185 µm film\nLaser-cut strip',ha='center',fontsize=8)
 elif i==2:
  from matplotlib.patches import Circle
  a.add_patch(Circle((x+1.4,1.22),.53,fc='#d5e3e8',ec='#527487'));a.add_patch(Circle((x+1.4,1.22),.6,fill=False,ec='#405366',lw=3));
  for xx in np.linspace(x+.55,x+2.25,5):a.annotate('',(xx,.66),(xx,1.85),arrowprops={'arrowstyle':'->','color':'#147d71','lw':.8})
  a.text(x+1.4,.4,'Glass rod\n1.65 T field',ha='center',fontsize=8)
 else:
  a.add_patch(Rectangle((x+.3,1.05),2.2,.18,fc='#aabcc3'))
  for j in range(8):
   th=np.pi/4+j*np.pi/4;xx=x+.45+j*.27;dx=.11*np.cos(th);dy=.11*np.sin(th);a.annotate('',(xx+dx,1.14+dy),(xx-dx,1.14-dy),arrowprops={'arrowstyle':'->','lw':.9,'color':'#147d71'})
  a.text(x+1.4,.45,'Stored directions\nHarmonic profile',ha='center',fontsize=8)
 if i<3:a.annotate('',(x+3.06,1.2),(x+2.75,1.2),arrowprops={'arrowstyle':'->','color':'.4'})
f.tight_layout();f.savefig(p/'fabrication.pdf');plt.close(f)
