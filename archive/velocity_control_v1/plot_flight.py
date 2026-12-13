#!/usr/bin/env python3
"""Plot completed or live CSV logs. Run live plots in the VNC desktop terminal."""
import argparse
import csv
import json
from pathlib import Path
import time
import numpy as np

def read_log(path):
    with path.open(newline='') as f:
        raw=list(csv.DictReader(f))
    rows=[]
    for row in raw:
        try:
            parsed={k:(v if k=='phase' else float(v)) for k,v in row.items()}
            if all(np.isfinite(v) for k,v in parsed.items() if k!='phase'): rows.append(parsed)
        except (ValueError,TypeError): pass # Writer may be partway through its last line.
    if not rows: return None
    return {k:np.array([r[k] for r in rows]) for k in rows[0]}

def metrics(d):
    result={'samples':len(d['time_s']),'duration_s':float(d['time_s'][-1]),
            'max_abs_roll_deg':float(np.max(np.abs(d['roll_deg']))),
            'max_abs_pitch_deg':float(np.max(np.abs(d['pitch_deg']))),
            'max_position_error_m':float(np.max(d['position_error_m'])),
            'final_phase':str(d['phase'][-1]),'steady_windows':{}}
    # Last 5 s of each completed hold segment, excluding commanded motion and landing.
    starts=np.r_[0,np.where(d['phase'][1:]!=d['phase'][:-1])[0]+1]
    for j,start in enumerate(starts):
        end=int(starts[j+1]) if j+1<len(starts) else len(d['time_s'])
        phase=str(d['phase'][start])
        if phase in ('LAND','LANDED','PULSE_X') or end-start<2: continue
        finish=d['time_s'][end-1]
        if finish-d['time_s'][start]<5: continue
        mask=(np.arange(len(d['time_s']))>=start)&(np.arange(len(d['time_s']))<end)&(d['time_s']>=finish-5)
        stats={}
        for key in ['roll_deg','pitch_deg']:
            a=d[key][mask]
            stats[key+'_mean']=float(np.mean(a))
            stats[key+'_std_about_mean']=float(np.std(a))
            stats[key+'_peak_to_peak']=float(np.ptp(a))
        stats['position_rmse_m']=float(np.sqrt(np.mean(d['position_error_m'][mask]**2)))
        stats['window_start_s']=float(d['time_s'][mask][0]);stats['window_end_s']=float(finish)
        stats['segment_finished']=j+1<len(starts)
        result['steady_windows'][phase]=stats
    return result

def draw(fig,axes,d):
    for ax in axes.flat: ax.clear();ax.grid(True,alpha=.25)
    t=d['time_s'];ground=d['ground_z_m'][0]
    a=axes[0,0];a.plot(d['x_m'],d['y_m'],label='actual');a.plot(d['target_x_m'],d['target_y_m'],'--',label='target')
    a.scatter(d['target_x_m'],d['target_y_m'],s=5,alpha=.15)
    a.set(xlabel='World x (m)',ylabel='World y (m)',title='Waypoint path');a.axis('equal');a.legend()
    a=axes[0,1]
    a.plot(t,d['z_m']-ground,label='height');a.plot(t,d['target_z_m']-ground,'--',label='target')
    a.set(ylabel='Height above initial reference (m)',title='Takeoff, height changes, landing');a.legend()
    a=axes[1,0]
    for axis in 'xyz':a.plot(t,d[f'v{axis}_m_s'],label=axis)
    a.set(ylabel='Estimated world velocity (m/s)',title='Velocity from filtered pose differences');a.legend(ncol=3)
    a=axes[1,1]
    for axis in 'xyz':a.plot(t,d[f'cmd_v{axis}_m_s'],label=axis)
    a.set(ylabel='Requested world velocity (m/s)',title='Commands');a.legend(ncol=3)
    a=axes[2,0]
    for key in ['roll','pitch']:a.plot(t,d[key+'_deg'],label=key)
    a.set(ylabel='Angle (degrees)',title='Attitude: inspect recovery and hover');a.legend()
    a=axes[2,1]
    for key in ['roll','pitch']:a.plot(t,d[key+'_rate_deg_s'],label=key)
    a.set(ylabel='Estimated angle rate (degrees/s)',title='Attitude oscillation rates');a.legend()
    changes=np.r_[0,np.where(d['phase'][1:]!=d['phase'][:-1])[0]+1]
    for ax in [axes[0,1],*axes[1,:],*axes[2,:]]:
        ax.set_xlabel('Simulation time (s)')
        for i in changes[1:]:ax.axvline(t[i],color='grey',alpha=.3,lw=.7)
    for i in changes:
        axes[0,1].text(t[i],.98,str(d['phase'][i]),rotation=90,va='top',fontsize=7,
                       bbox={'facecolor':'white','alpha':.65,'edgecolor':'none'},
                       transform=axes[0,1].get_xaxis_transform())
    fig.suptitle('MSQTO 1003 — provisional physics model; ground-truth feedback',fontsize=13)
    fig.tight_layout(rect=[0,0,1,.96])

def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('csv',type=Path);ap.add_argument('--watch',action='store_true')
    ap.add_argument('--show',action='store_true');args=ap.parse_args()
    import matplotlib
    if not(args.watch or args.show):matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig,axes=plt.subplots(3,2,figsize=(13,10))
    if args.watch:plt.ion()
    data=None;signature=None
    try:
        while True:
            stat=args.csv.stat();current=(stat.st_size,stat.st_mtime_ns)
            if current!=signature:
                candidate=read_log(args.csv)
                if candidate is not None:
                    data=candidate;draw(fig,axes,data)
                    if args.watch:plt.show(block=False)
                signature=current
            if not args.watch:break
            if not plt.fignum_exists(fig.number):break
            plt.pause(.5)
    except KeyboardInterrupt:pass
    if data is None:raise SystemExit('No complete numeric rows found. Wait for flight data and retry.')
    output=args.csv.with_suffix('.png');fig.savefig(output,dpi=160)
    report=metrics(data)
    metadata=args.csv.with_suffix('.json')
    if metadata.exists():report['mission_status']=json.loads(metadata.read_text()).get('status')
    args.csv.with_name(args.csv.stem+'_metrics.json').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps(report,indent=2));print('Plot:',output)
    if args.show and not args.watch:plt.show()

if __name__=='__main__':main()
