import sys,math,json,time

import numpy as np,mujoco as mj
from math import cos,sin,radians,degrees,atan2
def vec(*x):return ' '.join(str(a*.001) for a in x)
def box(n,pos,size,mu=.26,rot=0):
 return f'<geom name="{n}" type="box" pos="{vec(*pos)}" size="{vec(*(a/2 for a in size))}" euler="0 0 {rot}" priority="3" friction="{mu}"/>'
def make(objects,yaw=0,left=.65,right=.65,mu=.4,film=.10,skew=0,dt=.001,side=0,shape="Oval"):
 a=radians(yaw)
 xml=f"""<mujoco><compiler angle="degree" inertiafromgeom="auto"/><option timestep="{dt}" cone="elliptic" iterations="40" tolerance="1e-10" integrator="implicitfast"/>
 <default><geom condim="3" solref=".004 1" solimp=".97 .995 .0005" contype="2" conaffinity="5" friction=".4 .0002 .0001"/></default>
 <asset><mesh name="pyr" vertex="-.02 -.011547 0 .02 -.011547 0 0 .023094 0 0 0 .03266"/><mesh name="slope" vertex="-.15 0 0 -.15 .03 0 -.15 .03 .02 .45 0 0 .45 .03 0 .45 .03 .02"/></asset>
 <worldbody><geom type="plane" name="ground" size="1 1 .1" contype="1" conaffinity="6"/><geom name="rail" type="mesh" mesh="slope" contype="1" conaffinity="6"/>
 <geom name="redmat" type="box" pos=".15 .18 .00001" size=".30 .15 .00001" contype="0" conaffinity="0" rgba=".86 .11 .17 1"/>
 <geom name="divider"  type="box" pos=".15 .18 .01" size=".01 .15 .01" contype="1" conaffinity="6"/>
 <geom name="wall" type="box" pos="-.16 .18 .01" size=".01 .15 .01" contype="1" conaffinity="6"/>
 <geom name="rear" type="box" pos=".15 .315 .01" size=".33 .015 .01" contype="1" conaffinity="6"/>
 <geom name="rightwall" type="box" pos=".465 .18 .01" size=".015 .15 .01" contype="1" conaffinity="6"/>
 <geom name="blue_rail" type="mesh" mesh="slope" pos=".30 -2.28 0" euler="0 0 180" contype="1" conaffinity="6"/>
 <geom name="bluemat" type="box" pos=".15 -2.46 .00001" size=".30 .15 .00001" contype="0" conaffinity="0" rgba=".13 .51 .82 1"/>
 <geom name="blue_divider" type="box" pos=".15 -2.46 .01" size=".01 .15 .01" contype="1" conaffinity="6"/>
 <geom name="blue_wall" type="box" pos=".46 -2.46 .01" size=".01 .15 .01" contype="1" conaffinity="6"/>
 <geom name="blue_rear" type="box" pos=".15 -2.595 .01" size=".33 .015 .01" contype="1" conaffinity="6"/>
 <geom name="blue_rightwall" type="box" pos="-.165 -2.46 .01" size=".015 .15 .01" contype="1" conaffinity="6"/>
 <body name="car" pos="0 -.1654 .00004" euler="0 0 {yaw}"><freejoint/>
 <inertial pos="0 -.115 .067" mass=".94" diaginertia=".006 .0045 .008"/>
 """
 xml+=box("deck",(0,-112,24),(145,171,4))+box("plate",(0,-2,33.5),(98,4,19))+box("pad",(0,.2,32.5),(85,.4,21),film)
 xml+=box('servo',(88,-10,35),(25,54,18))+box('nose',(0,-8,34),(108,8,20))
 for i,(s,m) in enumerate([(-1,left),(1,right)]):
  xml+=box(f"tip{i}",(s*49.7,9,32),(5.6,19,16),.25,-s*23)
  xml+=f"""<body name="wheel{i}" pos="{vec(s*91,-72,32.5)}"><joint name="drive{i}" type="hinge" axis="-1 0 0" damping=".0001" armature=".00002"/>
  <geom type="cylinder" name="tire{i}" size=".0325 .011" euler="0 90 0" priority="4" friction="{m}" mass=".044"/></body>"""
 xml+='''<body name="fork" pos="0 -.219 .045"><joint type="hinge" name="swivel" axis="0 0 1" damping=".00016"/><inertial pos="0 -.01 -.004" mass=".014" diaginertia=".000004 .000003 .000005"/>
 <body name="caster" pos="0 -.0205 -.025"><joint type="hinge" axis="-1 0 0" damping=".000025"/><geom name="tail" type="cylinder" size=".02 .009" euler="0 90 0" friction=".45" priority="3" mass=".018"/></body></body>
 <body name="arch" pos="0 -.009 .034"><joint name="lift" axis="1 0 0" damping=".008" armature=".00015"/><inertial mass=".04" pos="0 .081 -.011" diaginertia=".00016 .00012 .00022"/>'''
 if shape!='Flat':
  b=64 if shape=='Circle' else 42
  L=160-b
  for sign in (-1,1):
   xml+=box('arm'+str(sign),(sign*61,(18+L)/2,-11),(6,L-18,12))
   for j in range(16):
    a0=j*math.pi/32;a1=(j+1)*math.pi/32
    pts=[(sign*61*cos(a),L+(b-3)*sin(a)) for a in [a0,a1]]
    (x0,y0),(x1,y1)=pts
    xml+=box(f'arc{sign}_{j}',((x0+x1)/2,(y0+y1)/2,-11),(6,math.hypot(x1-x0,y1-y0)+.32,12),.26,degrees(atan2(x0-x1,y1-y0)))
  xml+='</body></body>'
 else:
  for s in (-1,1):
   xml+=box('arm'+str(s),(s*61,69,-11),(6,102,12))
   for j in range(4):
    b=(j+.5)*math.pi/8
    xml+=box(f'arc{s}_{j}',(s*(40+21*cos(b)),120+21*sin(b),-11),(6,8.4,12),.26,s*degrees(b))
  xml+=box('bar',(0,141,-11),(80,6,12))+'</body></body>'

 for i,(x,y,kind,ang) in enumerate(objects):
  sz='type="mesh" mesh="pyr"' if kind=='black' else ('type="box" size=".04 .02 .02"' if kind=='orange' else 'type="box" size=".02 .02 .02"')
  xml+=f'<body name="b{i}" pos="{vec(x,y,.05 if kind=="black" else 20.05)}" euler="0 0 {ang}"><freejoint/><geom {sz} mass="{.065 if kind=="orange" else .02 if kind=="black" else .04}" contype="4" conaffinity="7" name="cube{i}" priority="1" friction="{mu}"/></body>'
 xml+='</worldbody></mujoco>'
 m=mj.MjModel.from_xml_string(xml);d=mj.MjData(m);mj.mj_forward(m,d)
 return m,d,len(objects)


