"""Plot explicit mechanism-fixture tests, never presented as robot rollouts."""
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import mujoco
import numpy as np

from robot_bench.dual_yam import ROOT
from robot_bench.dual_yam_contact import ContactDualYamTask


def main():
    s=ContactDualYamTask();out=ROOT/'docs/contact_v2';out.mkdir(parents=True,exist_ok=True)
    traces={};original_eq=s.model.eq_data.copy()
    def force(name,value,local=(0,0,0)):
        b=s.data.body(name);f=np.array(value);p=b.xpos+b.xmat.reshape(3,3)@local
        s.data.xfrc_applied[b.id,:3]+=f;s.data.xfrc_applied[b.id,3:]+=np.cross(p-b.xipos,f)
    def press():s.data.qfrc_applied[int(s.model.joint('roller_release_button').dofadr[0])]+=3
    def advance(seconds,load):
        values=[]
        for i in range(round(seconds/s.model.opt.timestep)):
            s.physics_step(score=False,external_load=load)
            values.append({'time_s':(i+1)*s.model.opt.timestep,'roller_x_m':float(s.pose('roller')[0]),
                           'roller_lift_m':s.connections.metrics['roller']['near_end_lift_m'],
                           'cap_axial_m':s.connections.metrics['end_cap']['axial_extraction_m'],
                           'cap_radial_m':s.connections.metrics['end_cap']['radial_offset_m']})
        return values
    for mode in ('unpressed','press_then_release','held'):
        s.reset_case('roller_remove')
        if mode=='press_then_release':
            advance(.1,lambda t:press());advance(.06,lambda t:None)
        def load(t):
            if mode=='held':press()
            force('roller',[0,0,8],(-.12,0,0))
        traces['roller_'+mode]=advance(.045,load)
    s.reset_case('end_cap_remove')
    start=float(s.pose('roller')[0]);traces['table_drag']=advance(.15,lambda t:force('roller',[5,0,0]))
    for row in traces['table_drag']:row['roller_displacement_m']=row['roller_x_m']-start
    for mode in ('transverse','axial'):
        s.model.eq_data[:]=original_eq;s.reset_case('end_cap_remove')
        s._place('roller',[-.2,-.2,.7,1,0,0,0]);s.model.equality('mount_roller').data[3:6]=[-.05,.15,-.3]
        s.data.eq_active[s.model.equality('mount_roller').id]=1;s.model.opt.gravity[:]=0
        mujoco.mj_forward(s.model,s.data)
        traces['cap_'+mode]=advance(.045,lambda t:force('end_cap',[-12,0,0] if mode=='axial' else [0,8,0]))
    plt.rcParams.update({'font.size':10,'axes.spines.top':False,'axes.spines.right':False})
    fig,axes=plt.subplots(1,3,figsize=(14,4.4),layout='constrained')
    def plot(ax,key,value,label):
        rows=traces[key];ax.plot([r['time_s']*1000 for r in rows],[r[value]*1000 for r in rows],label=label,linewidth=2)
    for mode,label in [('unpressed','Not pressed'),('press_then_release','Released + spring returned'),('held','Continuously held')]:
        plot(axes[0],'roller_'+mode,'roller_lift_m',label)
    axes[0].axhline(10,color='.5',linestyle=':',label='Nominal hook clearance')
    axes[0].set(title='Roller: 8 N near-end lift',xlabel='Elapsed load time (ms)',ylabel='Near-end lift (mm)')
    plot(axes[1],'table_drag','roller_displacement_m','Roller moves across table')
    plot(axes[1],'table_drag','cap_axial_m','Cap extraction relative to roller')
    axes[1].set(title='5 N table drag: cap stays attached',xlabel='Elapsed load time (ms)',ylabel='Displacement (mm)')
    plot(axes[2],'cap_axial','cap_axial_m','12 N axial pull')
    plot(axes[2],'cap_transverse','cap_axial_m','8 N transverse load: axial motion')
    plot(axes[2],'cap_transverse','cap_radial_m','8 N transverse load: radial deflection')
    axes[2].axhline(18,color='.5',linestyle=':',label='Nominal shaft engagement')
    axes[2].set(title='Cap in test fixture: first 16 ms',xlabel='Elapsed load time (ms)',ylabel='Relative displacement (mm)',xlim=(0,16),ylim=(-1,35))
    for ax in axes:ax.grid(alpha=.2);ax.legend(fontsize=8)
    fig.suptitle('Contact v2 mechanism probes — assumed parameters, external test loads; NOT robot-policy successes',fontsize=12)
    fig.savefig(out/'mechanism_probes.png',dpi=170)
    report={'purpose':'Mechanism fixture tests with applied external loads; not policy rollouts or physical calibration',
            'version':s.config['version'],'traces':traces}
    (out/'mechanism_probes.json').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps({name:{k:round(v,6) for k,v in rows[-1].items() if k!='roller_x_m'} for name,rows in traces.items()},indent=2))


if __name__=='__main__':main()
