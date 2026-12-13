#!/usr/bin/env python3
"""Offline checks, not a Gazebo flight validation."""
import math
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path
from mission import FlightSequence,rotation,world_to_body,position_command

class Checks(unittest.TestCase):
    def test_frames(self):
        # 90 degree yaw: world forward maps to body right.
        r=rotation([math.sqrt(.5),0,0,math.sqrt(.5)])
        v=world_to_body([1,0,0],r)
        self.assertAlmostEqual(v[0],0);self.assertAlmostEqual(v[1],-1)
        # A pitched body must receive a compensating x command for world vertical.
        r=rotation([math.cos(.2),0,math.sin(.2),0])
        b=world_to_body([0,0,.2],r)
        back=[sum(r[i][j]*b[j] for j in range(3)) for i in range(3)]
        for a,c in zip(back,[0,0,.2]):self.assertAlmostEqual(a,c)

    def test_hover_landing(self):
        f=FlightSequence('hover',0,[0,0,.029])
        f.update(1,[0,0,1.029],[0,0,0],[0,0,0])
        f.update(21,[0,0,1.029],[0,0,0],[0,0,0]);self.assertEqual(f.phase,'LAND')
        f.update(30,[0,0,.029],[0,0,-.1],[0,0,0]);self.assertEqual(f.phase,'LAND')
        f.update(31,[0,0,.029],[0,0,0],[0,0,0])
        f.update(32.1,[0,0,.029],[0,0,0],[0,0,0]);self.assertEqual(f.phase,'LANDED')
        f.update(34.2,[0,0,.029],[0,0,0],[0,0,0]);self.assertTrue(f.complete)

    def test_hover_timer_resets(self):
        f=FlightSequence('hover',0,[0,0,.029]);f.update(0,[0,0,1.029],[0,0,0],[0,0,0])
        f.update(19,[0,0,1.2],[0,0,0],[0,0,0])
        f.update(20,[0,0,1.029],[0,0,0],[0,0,0])
        f.update(21,[0,0,1.029],[0,0,0],[0,0,0]);self.assertEqual(f.phase,'TAKEOFF_HOLD')

    def test_all_missions(self):
        # Perfect-following fixture checks scheduling; it is NOT simulated physics.
        for name in ['rise','waypoints','wobble']:
            f=FlightSequence(name,0,[0,0,.029]);t=0
            while f.phase not in ('LAND','LANDED') and t<190:
                if f.index<len(f.steps):pos=[f.origin[i]+f.steps[f.index][1][i] for i in range(3)]
                f.update(t,pos,[0,0,0],[0,0,0]);t+=.1
            self.assertEqual(f.phase,'LAND',name)

    def test_speed_limit(self):
        v=position_command([0,0,0],[10,10,10])
        self.assertLessEqual(math.hypot(*v[:2]),.20000001);self.assertEqual(v[2],.2)

    def test_model(self):
        root=ET.parse(Path(__file__).parent/'worlds/msqto_1003.sdf')
        m=root.find(".//model[@name='msqto_1003']")
        self.assertAlmostEqual(sum(float(l.findtext('inertial/mass')) for l in m.findall('link')),.2)
        for l in m.findall('link'):
            d=[float(l.findtext('inertial/inertia/'+key)) for key in ['ixx','iyy','izz']]
            self.assertTrue(all(v>0 for v in d));self.assertLessEqual(2*max(d),sum(d)+1e-12)
        self.assertEqual(len(m.findall('joint')),4)
        motors=[p for p in m.findall('plugin') if p.attrib['name'].endswith('MulticopterMotorModel')]
        self.assertEqual(len(motors),4)
        for p in motors:
            self.assertAlmostEqual(float(p.findtext('motorConstant'))*float(p.findtext('maxRotVelocity'))**2,1.20663)
        for l in m.findall('link')[1:]:
            x,y,*_=map(float,l.findtext('pose').split())
            self.assertAlmostEqual(abs(x)+.02,.05);self.assertAlmostEqual(abs(y)+.02,.05)

if __name__=='__main__':unittest.main()
