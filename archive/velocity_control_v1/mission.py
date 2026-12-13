#!/usr/bin/env python3
"""Simulation only. Position feedback uses Gazebo ground truth, not real sensors."""
import argparse
import csv
import json
import math
from pathlib import Path
import threading
import time

ROOT=Path(__file__).resolve().parent

def clamp(x,limit): return max(-limit,min(limit,x))

def rotation(q):
    norm=math.sqrt(sum(v*v for v in q))
    if norm<1e-9: raise RuntimeError('Invalid orientation quaternion')
    w,x,y,z=[v/norm for v in q]
    return ((1-2*(y*y+z*z),2*(x*y-w*z),2*(x*z+w*y)),
            (2*(x*y+w*z),1-2*(x*x+z*z),2*(y*z-w*x)),
            (2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)))

def world_to_body(v,r):
    return [sum(r[j][i]*v[j] for j in range(3)) for i in range(3)]

def attitude(r):
    return [math.atan2(r[2][1],r[2][2]),math.asin(clamp(-r[2][0],1)),math.atan2(r[1][0],r[0][0])]

def position_command(pos,target):
    result=[.7*(target[0]-pos[0]),.7*(target[1]-pos[1]),clamp(.8*(target[2]-pos[2]),.20)]
    xy=math.hypot(*result[:2])
    if xy>.20: result[0]*=.20/xy;result[1]*=.20/xy
    return result

def segments(mission):
    # x,y,z are offsets from grounded initial position. Times are seconds in tolerance.
    seq=[('TAKEOFF_HOLD',(0,0,1),20)]
    if mission=='rise': seq += [('RISE_HOLD',(0,0,1.4),8),('LOWER_HOLD',(0,0,.6),8),('RETURN_HOLD',(0,0,1),8)]
    if mission=='waypoints': seq += [('WP1',(.5,0,1),5),('WP2',(.5,.5,1),5),('WP3',(0,.5,1),5),('HOME',(0,0,1),8)]
    if mission=='wobble': seq += [('PULSE_X',(0,0,1),1),('RECOVER',(0,0,1),15)]
    return seq

class FlightSequence:
    """Small testable mission state machine; update returns world velocity command."""
    def __init__(self,mission,start,origin):
        self.steps=segments(mission);self.index=0;self.phase=self.steps[0][0]
        self.start=start;self.entered=start;self.origin=origin;self.in_band=None
        self.touch=None;self.landed_at=None;self.complete=False;self.target=None

    def update(self,t,pos,vel,angles):
        if t-self.start>200: raise RuntimeError('Mission exceeded 200 simulation seconds')
        if max(abs(angles[0]),abs(angles[1]))>math.radians(35): raise RuntimeError('Tilt exceeded 35 degrees; pause Gazebo and inspect')
        if math.hypot(pos[0]-self.origin[0],pos[1]-self.origin[1])>2 or pos[2]-self.origin[2]>2.2:
            raise RuntimeError('Position exceeded test envelope; pause Gazebo')
        if self.phase=='LANDED':
            grounded=abs(pos[2]-self.origin[2])<.008 and max(abs(v) for v in vel)<.03 and max(abs(a) for a in angles[:2])<math.radians(10)
            if not grounded: raise RuntimeError('Post-shutdown ground check failed')
            self.complete=t-self.landed_at>=2
            return [0,0,0]
        if self.phase=='LAND':
            self.target=[self.origin[0],self.origin[1],self.origin[2]]
            cmd=position_command(pos,self.target)
            cmd[2]=-.10 if pos[2]-self.origin[2]>.15 else -.035
            grounded=(abs(pos[2]-self.origin[2])<.008 and max(abs(v) for v in vel)<.02
                      and max(abs(a) for a in angles[:2])<math.radians(8)
                      and math.hypot(pos[0]-self.origin[0],pos[1]-self.origin[1])<.08)
            self.touch=(self.touch if self.touch is not None else t) if grounded else None
            if self.touch is not None and t-self.touch>=1:
                self.phase='LANDED';self.landed_at=t;return [0,0,0]
            return cmd
        name,offset,dwell=self.steps[self.index]
        self.target=[self.origin[i]+offset[i] for i in range(3)]
        cmd=position_command(pos,self.target)
        if name=='PULSE_X':
            # A commanded motion, not a physical wind impulse. Its release excites recovery.
            cmd[0]=.20;cmd[1]=0
            advance=t-self.entered>=dwell
        else:
            near=math.hypot(pos[0]-self.target[0],pos[1]-self.target[1])<.05 and abs(pos[2]-self.target[2])<.05
            slow=math.sqrt(sum(v*v for v in vel))<.05
            self.in_band=(self.in_band if self.in_band is not None else t) if near and slow else None
            advance=self.in_band is not None and t-self.in_band>=dwell
        if advance:
            self.index+=1;self.in_band=None;self.entered=t
            self.phase=self.steps[self.index][0] if self.index<len(self.steps) else 'LAND'
            return self.update(t,pos,vel,angles)
        return cmd

def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--mission',choices=['hover','rise','waypoints','wobble'],default='hover')
    args=ap.parse_args()
    # Delayed imports allow state-machine checks without a Gazebo installation.
    from gz.transport import Node
    from gz.msgs.odometry_pb2 import Odometry
    from gz.msgs.twist_pb2 import Twist
    from gz.msgs.boolean_pb2 import Boolean
    node=Node();lock=threading.Lock();latest=None
    def callback(m):
        nonlocal latest
        p=m.pose.position;q=m.pose.orientation
        row=(m.header.stamp.sec+m.header.stamp.nsec*1e-9,[p.x,p.y,p.z],[q.w,q.x,q.y,q.z],time.monotonic())
        with lock: latest=row
    if not node.subscribe(Odometry,'/msqto/odometry',callback): raise RuntimeError('Odometry subscription failed')
    velocity_pub=node.advertise('/msqto/cmd_vel',Twist)
    enable_pub=node.advertise('/msqto/enable',Boolean)
    def enable(flag):
        msg=Boolean();msg.data=flag;enable_pub.publish(msg)
    def send(cmd,r):
        msg=Twist();v=world_to_body(cmd,r)
        msg.linear.x,msg.linear.y,msg.linear.z=v;msg.angular.z=0;velocity_pub.publish(msg)
    logdir=ROOT/'logs';logdir.mkdir(exist_ok=True)
    path=logdir/f'{args.mission}_{time.time_ns()}.csv'
    fields=['time_s','phase','x_m','y_m','z_m','target_x_m','target_y_m','target_z_m',
            'vx_m_s','vy_m_s','vz_m_s','cmd_vx_m_s','cmd_vy_m_s','cmd_vz_m_s',
            'roll_deg','pitch_deg','yaw_deg','roll_rate_deg_s','pitch_rate_deg_s','yaw_rate_deg_s',
            'position_error_m','ground_z_m','disable_requested']
    meta={'mission':args.mission,'status':'running','velocity_source':'filtered finite differences of world pose',
          'model_report':json.loads((ROOT/'model_report.json').read_text()),'log':path.name}
    meta_path=path.with_suffix('.json');meta_path.write_text(json.dumps(meta,indent=2))
    sequence=None;armed=False;last=None;start_wall=time.monotonic();settle_start=None;vel=[0,0,0]
    rates=[0,0,0];next_print=0;reason='';success=False
    print('Fresh world, press Play, start grounded. Close all other controllers.')
    print('CSV:',path,flush=True)
    try:
        with path.open('w',newline='') as f:
            writer=csv.writer(f);writer.writerow(fields);f.flush()
            while True:
                with lock: sample=latest
                if sample is None:
                    if time.monotonic()-start_wall>15: raise RuntimeError('No odometry: check world, Play, and GZ_PARTITION')
                    time.sleep(.01);continue
                t,pos,q,wall=sample
                if time.monotonic()-wall>3: raise RuntimeError('Odometry stopped or simulation paused for >3 seconds')
                if not all(math.isfinite(v) for v in [t]+pos+q): raise RuntimeError('Non-finite state')
                r=rotation(q);ang=attitude(r)
                if last is not None:
                    dt=t-last[0]
                    if dt<0: raise RuntimeError('Simulation reset: restart the script')
                    if dt==0: time.sleep(.002);continue
                    if dt > .1:
                        if sequence is None:
                            # Still initializing: keep motors disabled and
                            # require a new uninterrupted settling period.
                            enable(False)
                            settle_start = None
                            vel = [0, 0, 0]
                            rates = [0, 0, 0]
                            last = (t, pos, ang)
                            print(
                                f'Startup gap {dt:.3f}s; restarting ground settling.',
                                flush=True
                            )
                            if time.monotonic() - start_wall > 30:
                                raise RuntimeError(
                                    'Could not establish stable startup timing '
                                    'within 30 wall seconds'
                                )
                            time.sleep(.002)
                            continue

                        raise RuntimeError(
                            f'In-flight odometry gap: dt={dt:.6f}s, '
                            f'sample_age={time.monotonic()-wall:.3f}s, '
                            f'phase={sequence.phase}'
                        )
                    alpha=dt/(.05+dt)
                    vel=[vel[i]+alpha*((pos[i]-last[1][i])/dt-vel[i]) for i in range(3)]
                    rates=[rates[i]+alpha*(math.atan2(math.sin(ang[i]-last[2][i]),math.cos(ang[i]-last[2][i]))/dt-rates[i]) for i in range(3)]
                if sequence is None:
                    # Battery bottom is z=-.029 in this model; reject accidental airborne starts.
                    if not (.020<pos[2]<.045) or max(abs(a) for a in ang[:2])>math.radians(5):
                        raise RuntimeError('Start must be level and grounded in a fresh msqto world')
                    enable(False)
                    quiet=max(abs(v) for v in vel)<.01
                    settle_start=(settle_start if settle_start is not None else t) if quiet else None
                    if settle_start is not None and t-settle_start>=1:
                        sequence=FlightSequence(args.mission,t,pos[:]);enable(True);armed=True
                        print('Ground reference:',pos,'Mission:',args.mission,flush=True)
                    last=(t,pos,ang);time.sleep(.002);continue
                cmd=sequence.update(t,pos,vel,ang)
                disabled=sequence.phase=='LANDED'
                if disabled: enable(False)
                else: send(cmd,r)
                target=sequence.target
                error=math.sqrt(sum((target[i]-pos[i])**2 for i in range(3)))
                elapsed=t-sequence.start
                writer.writerow([elapsed,sequence.phase]+pos+target+vel+cmd+
                    [math.degrees(a) for a in ang]+[math.degrees(a) for a in rates]+[error,sequence.origin[2],int(disabled)])
                f.flush()  # Enables a separate plotting process to tail the CSV.
                if elapsed>=next_print:
                    print(f'{elapsed:6.1f}s {sequence.phase:14s} z={pos[2]-sequence.origin[2]:.3f}m '
                          f'error={error:.3f}m roll={math.degrees(ang[0]):+.2f} pitch={math.degrees(ang[1]):+.2f}',flush=True)
                    next_print=elapsed+1
                if sequence.complete: success=True;break
                last=(t,pos,ang);time.sleep(.002)
    except KeyboardInterrupt: reason='Interrupted by user'
    except Exception as exc: reason=str(exc)
    finally:
        for _ in range(5):
            if sequence is not None and sequence.phase=='LANDED': enable(False)
            elif armed: velocity_pub.publish(Twist())
            time.sleep(.03)
        meta.update(status='complete' if success else 'aborted',reason=reason,
                    final_phase=sequence.phase if sequence else 'initializing')
        meta_path.write_text(json.dumps(meta,indent=2)+'\n')
        if success: print('COMPLETE: landing detected, disable requested, and stable for 2 seconds.')
        else:
            print('INCOMPLETE:',reason)
            if armed and sequence.phase!='LANDED': print('Zero velocity requested; drone may remain airborne. Pause Gazebo and restart the world.')
        print('Log:',path)
    return 0 if success else 1

if __name__=='__main__': raise SystemExit(main())
