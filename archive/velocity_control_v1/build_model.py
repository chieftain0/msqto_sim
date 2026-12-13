#!/usr/bin/env python3
"""Generate a self-contained Gazebo Jetty world. All unmeasured values are provisional."""
import argparse
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parent

def element(parent, tag, text=None, **attrs):
    obj = ET.SubElement(parent, tag, attrs)
    if text is not None:
        obj.text = str(text)
    return obj

def vec(values):
    return ' '.join(f'{v:.12g}' for v in values)

def box_inertia(m, size):
    x,y,z = size
    return [m*(y*y+z*z)/12, m*(x*x+z*z)/12, m*(x*x+y*y)/12]

def cylinder_inertia(m, r, h):
    return [m*(3*r*r+h*h)/12]*2 + [m*r*r/2]

def aggregate(parts):
    mass = sum(p[0] for p in parts)
    com = [sum(p[0]*p[1][i] for p in parts)/mass for i in range(3)]
    tensor = [[0.0]*3 for _ in range(3)]
    for m,pos,diag in parts:
        d = [pos[i]-com[i] for i in range(3)]
        for i in range(3):
            for j in range(3):
                tensor[i][j] += (diag[i] if i==j else 0) + m*((sum(v*v for v in d) if i==j else 0)-d[i]*d[j])
    return mass,com,tensor

def inertial(link, mass, com, tensor):
    it = element(link,'inertial')
    element(it,'pose',vec(com+[0,0,0]))
    element(it,'mass',mass)
    ii=element(it,'inertia')
    for name,i,j in [('ixx',0,0),('iyy',1,1),('izz',2,2),('ixy',0,1),('ixz',0,2),('iyz',1,2)]:
        element(ii,name,f'{tensor[i][j]:.12g}')

def shape(link,name,pose,kind,dims,color,collision=False):
    for tag in (['visual','collision'] if collision else ['visual']):
        ob=element(link,tag,name=name)
        element(ob,'pose',vec(pose))
        geom=element(element(ob,'geometry'),kind)
        if kind=='box': element(geom,'size',vec(dims))
        else:
            element(geom,'radius',dims[0]); element(geom,'length',dims[1])
        if tag=='visual':
            material=element(ob,'material')
            element(material,'ambient',color); element(material,'diffuse',color)

def plugin(parent,filename,name,params):
    p=element(parent,'plugin',filename=filename,name='gz::sim::systems::'+name)
    for key,value in params.items(): element(p,key,value)
    return p

def main():
    ap=argparse.ArgumentParser()
    ap.add_argument('--step',type=float,default=.001,help='Physics step in seconds; try .0005 for numerical comparison')
    args=ap.parse_args()
    if not 0 < args.step <= .002: ap.error('Use a step in (0, 0.002]')
    cfg=json.loads((ROOT/'config.json').read_text())
    coords=[(.03,.03),(-.03,-.03),(.03,-.03),(-.03,.03)]
    parts=[(.0826,[0,0,0],box_inertia(.0826,[.04,.04,.012])),
           (.100,[0,0,-.0185],box_inertia(.100,[.068,.040,.021]))]
    for x,y in coords:
        parts.append((.00335,[x,y,.010],cylinder_inertia(.00335,.00685,.0092)))
    bm,bc,bi=aggregate(parts)
    rotor_i=cylinder_inertia(.001,.020,.001)
    allparts=parts+[(.001,[x,y,.018],rotor_i) for x,y in coords]
    mass,com,inertia=aggregate(allparts)
    kf=cfg['max_thrust_per_rotor_n']/cfg['assumed_max_rotor_rad_s']**2
    model=ET.Element('model',{'name':'msqto_1003'})
    element(model,'static','false')
    base=element(model,'link',name='base_link')
    inertial(base,bm,bc,bi)
    shape(base,'electronics',[0,0,0,0,0,0],'box',[.04,.04,.012],'0.1 0.4 0.7 1',True)
    shape(base,'battery',[0,0,-.0185,0,0,0],'box',[.068,.040,.021],'0.2 0.25 0.2 1',True)
    shape(base,'front_marker',[.019,0,.007,0,0,0],'box',[.006,.015,.002],'1 0.2 0.1 1')
    for i,(x,y) in enumerate(coords):
        angle=math.atan2(y,x)
        shape(base,f'arm_{i}',[x/2,y/2,.001,0,0,angle],'box',[math.hypot(x,y),.005,.003],'0.3 0.3 0.3 1',True)
        shape(base,f'motor_{i}',[x,y,.010,0,0,0],'cylinder',[.00685,.0092],'0.7 0.7 0.7 1',True)
        link=element(model,'link',name=f'rotor_{i}')
        element(link,'pose',vec([x,y,.018,0,0,0]))
        inertial(link,.001,[0,0,0],[[rotor_i[j] if j==k else 0 for k in range(3)] for j in range(3)])
        # Visual disk only: no blade collisions or blade-resolved aerodynamics.
        shape(link,'propeller',[0,0,0,0,0,0],'cylinder',[.020,.001], '0.9 0.4 0.1 0.5' if i<2 else '0.1 0.8 0.7 0.5')
        joint=element(model,'joint',name=f'rotor_{i}_joint',type='revolute')
        element(joint,'parent','base_link'); element(joint,'child',f'rotor_{i}')
        axis=element(joint,'axis'); element(axis,'xyz','0 0 1')
        limit=element(axis,'limit'); element(limit,'lower','-1e16'); element(limit,'upper','1e16')
        plugin(model,'gz-sim-multicopter-motor-model-system','MulticopterMotorModel',{
            'robotNamespace':'msqto','jointName':f'rotor_{i}_joint','linkName':f'rotor_{i}',
            'turningDirection':'ccw' if i<2 else 'cw','timeConstantUp':cfg['assumed_motor_tau_up_s'],
            'timeConstantDown':cfg['assumed_motor_tau_down_s'],'maxRotVelocity':cfg['assumed_max_rotor_rad_s'],
            'motorConstant':kf,'momentConstant':cfg['assumed_torque_thrust_ratio_m'],
            'commandSubTopic':'command/motor_speed','actuator_number':i,
            'rotorDragCoefficient':0,'rollingMomentCoefficient':0,'rotorVelocitySlowdownSim':100,'motorType':'velocity'})
    wn=cfg['attitude_natural_frequency_rad_s']; damping=cfg['attitude_damping_ratio']
    # Gazebo Lee controller divides these gains by inertia; velocity gains by mass.
    gains=[inertia[i][i]*wn**2 for i in range(3)]
    rates=[inertia[i][i]*2*damping*wn for i in range(3)]
    control=plugin(model,'gz-sim-multicopter-control-system','MulticopterVelocityControl',{
        'robotNamespace':'msqto','commandSubTopic':'cmd_vel','enableSubTopic':'enable','comLinkName':'base_link',
        'velocityGain':vec([mass*3]*3),'attitudeGain':vec(gains),'angularRateGain':vec(rates),
        'maximumLinearAcceleration':'1 1 1','maximumLinearVelocity':'0.5 0.5 0.5','maximumAngularVelocity':'0 0 0.5'})
    rc=element(control,'rotorConfiguration')
    for i in range(4):
        r=element(rc,'rotor')
        for key,value in {'jointName':f'rotor_{i}_joint','forceConstant':kf,'momentConstant':cfg['assumed_torque_thrust_ratio_m'],'direction':1 if i<2 else -1}.items(): element(r,key,value)
    plugin(model,'gz-sim-odometry-publisher-system','OdometryPublisher',{
        'dimensions':3,'odom_publish_frequency':100,'odom_topic':'/msqto/odometry','odom_frame':'world','robot_base_frame':'base_link'})
    modeldir=ROOT/'models'/'msqto_1003'; modeldir.mkdir(parents=True,exist_ok=True)
    sdf=ET.Element('sdf',version='1.9'); sdf.append(model)
    ET.indent(sdf); ET.ElementTree(sdf).write(modeldir/'model.sdf',encoding='unicode',xml_declaration=True)
    (modeldir/'model.config').write_text('<model><name>msqto_1003</name><version>1.0</version><sdf version="1.9">model.sdf</sdf><description>Provisional capstone quadcopter</description></model>\n')
    worldroot=ET.Element('sdf',version='1.9'); world=element(worldroot,'world',name='msqto_lab')
    physics=element(world,'physics',name='physics',type='ignored')
    element(physics,'max_step_size',args.step); element(physics,'real_time_factor',1)
    element(world,'gravity','0 0 -9.81')
    for filename,name in [('physics','Physics'),('user-commands','UserCommands'),('scene-broadcaster','SceneBroadcaster')]:
        plugin(world,f'gz-sim-{filename}-system',name,{})
    scene=element(world,'scene'); element(scene,'ambient','0.6 0.6 0.6 1');element(scene,'background','0.85 0.9 1 1')
    light=element(world,'light',name='sun',type='directional');element(light,'pose','0 0 10 0 0 0');element(light,'diffuse','0.9 0.9 0.9 1');element(light,'direction','-0.5 0.2 -1')
    ground=element(world,'model',name='ground');element(ground,'static','true');gl=element(ground,'link',name='ground_link')
    shape(gl,'floor',[0,0,-.05,0,0,0],'box',[10,10,.1],'0.6 0.6 0.6 1',True)
    # Inlined model makes this world independent of Fuel or environment paths.
    world.append(model);element(model,'pose','0 0 0.035 0 0 0')
    out=ROOT/'worlds';out.mkdir(exist_ok=True)
    ET.indent(worldroot);ET.ElementTree(worldroot).write(out/'msqto_1003.sdf',encoding='unicode',xml_declaration=True)
    report={'mass_kg':mass,'com_body_m':com,'inertia_com_kg_m2':inertia,'motor_constant':kf,
        'attitude_gain':gains,'rate_gain':rates,'physics_step_s':args.step,'hover_rotor_rad_s':math.sqrt(mass*9.81/(4*kf)),
        'rotor_speed_is_assumed_not_measured':True,'config':cfg}
    (ROOT/'model_report.json').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps(report,indent=2));print('Generated:',out/'msqto_1003.sdf')

if __name__=='__main__': main()
