"""Two release panels, rebuilt from accepted simulation logs."""
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import mujoco as mj
import numpy as np
from .config import NAMES, TORQUE
from .model import SCENE, OUT, check
from .sim import workspace
from .trajectory import POINTS

INK, TEAL, GOLD = '#243649', '#00877E', '#E6A23C'
COLORS = ['#3765AD', TEAL, '#BF581A', '#814FAB']
plt.rcParams.update({'font.size':11, 'axes.spines.top':False, 'axes.spines.right':False,
    'axes.edgecolor':'#BECBD5', 'axes.titleweight':'bold', 'axes.titlepad':12,
    'axes.labelcolor':INK, 'text.color':INK, 'xtick.color':INK, 'ytick.color':INK,
    'axes.axisbelow':True, 'axes.grid':True, 'grid.color':'#E4EAEF'})


def logs(seconds):
    data = np.genfromtxt(OUT/f'run_{seconds}s.csv', names=True, delimiter=',')
    assert data['time_s'][-1] == seconds and not data['contacts'].any()
    assert not data['saturated_drives'].any() and max(data['tcp_error_m']) <= .005
    return data


def reach(data):
    model = mj.MjModel.from_xml_path(str(SCENE))
    check(model)
    cloud = workspace(model)
    free = cloud[:,3].astype(bool)
    fig, (ax, detail) = plt.subplots(1,2,figsize=(13,5.9))
    fig.subplots_adjust(left=.075,right=.97,top=.78,bottom=.22,wspace=.25)
    fig.suptitle('KineXeno    /    TCP workspace and unloaded transfer',fontsize=18,weight='bold',y=.96)
    ax.set_title(f'Geometric samples  ·  {len(cloud):,} configurations')
    for mask,color,label in [(free,'#819CB6','No contact'),(~free,'#C35539','Contact')]:
        ax.scatter(*(1000*cloud[mask,:3:2].T),s=6 if mask is free else 20,alpha=.52,color=color,lw=0,
                   label=f'{label}  {mask.sum():,}')
    ax.plot(*(1000*POINTS[:,::2].T),color=INK,lw=3,label='Path')
    ax.legend(loc='upper center',bbox_to_anchor=(.5,-.21),ncol=3,frameon=False,fontsize=10)
    detail.set_title('Transfer detail  ·  commanded Y = -300 mm')
    for mode,color,lw,label in [('actual',TEAL,5,'Simulated'),('desired',INK,1.7,'Command')]:
        x,z = [1000*data[f'{mode}_tcp_{axis}_m'] for axis in 'xz']
        detail.plot(x[::10],z[::10],color=color,lw=lw,ls='--' if mode=='desired' else '-',label=label)
    detail.scatter(*(1000*POINTS[:,::2].T),s=80,color=GOLD,zorder=4,label='Waypoints')
    for x,label in [(-45,'A'),(45,'B')]:
        detail.text(x,346,label,ha='center',va='top',weight='bold')
    detail.text(0,375,'12 s cycle\nOut and back',ha='center',va='center')
    detail.set_xlim(-59,59)
    detail.legend(loc='upper center',bbox_to_anchor=(.5,-.21),ncol=3,frameon=False,fontsize=10)
    for a in (ax,detail):
        a.set(xlabel='World X (mm)',ylabel='World Z (mm)')
        a.set_aspect('equal',adjustable='datalim')
    fig.savefig(OUT/'workspace.png',dpi=180)


def tracking(data,slow):
    fig, ((pose,err),(util,tcp)) = plt.subplots(2,2,figsize=(13,8))
    fig.subplots_adjust(left=.08,right=.97,top=.81,bottom=.09,hspace=.49,wspace=.23)
    fig.suptitle('KineXeno    /    Closed-loop tracking in simulation',fontsize=18,weight='bold',y=.97)
    t = data['time_s']
    for i,(j,color) in enumerate(zip(NAMES,COLORS)):
        q,r = [np.degrees(data[f'{mode}_{j}_rad']) for mode in ('desired','actual')]
        pose.plot(t,r,color=color,lw=2.7,label=f'J{i+1} {j.split("_")[0].title()}')
        pose.plot(t,q,'--',color=INK,lw=1)
        err.plot(t,q-r,color=color,lw=1.8)
        util.plot(t,100*abs(data[j+'_Nm'])/TORQUE[i],color=color,lw=2)
    fig.legend(*pose.get_legend_handles_labels(),loc='upper center',bbox_to_anchor=(.5,.93),
               ncol=4,frameon=False)
    for a,title,unit in [(pose,'12 s   /   Simulated and dashed command','Position (deg)'),
                         (err,'12 s   /   Command minus simulated','Error (deg)'),
                         (util,'12 s   /   Actuator torque magnitude','Share of limit (%)')]:
        a.set(title=title,ylabel=unit,xlabel='Time (s)',xticks=np.arange(0,13,2),xlim=(0,12))
    for run,color in [(data,TEAL),(slow,INK)]:
        time = run['time_s']
        e = 1000*run['tcp_error_m']
        tcp.plot(100*time/time[-1],e,color=color,lw=2,label=f'{time[-1]:g} s   /   peak {max(e):.2f} mm')
    tcp.set(title='Both durations   /   TCP distance error',xlabel='Elapsed cycle (%)',
            ylabel='Error (mm)',xlim=(0,100),ylim=(0,3.6))
    tcp.legend(loc='upper center',ncol=2,frameon=False,fontsize=10)
    fig.savefig(OUT/'tracking.png',dpi=180)


if __name__ == '__main__':
    fast = logs(12)
    reach(fast)
    tracking(fast,logs(18))

