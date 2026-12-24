import bpy as b,json,math,sys,random,os
from mathutils import Matrix,Vector,Quaternion
from pathlib import Path as P
from math import radians as rad
os.chdir(P(__file__).parent)
paired = os.getenv('SHOPB_RELOOK')
out=P('runs/local/relook' if paired else 'runs/local/blender').resolve();out.mkdir(parents=True,exist_ok=True)
for f in ['rgb','mask','raw']: (out/f).mkdir(exist_ok=True)
b.ops.wm.read_factory_settings(use_empty=True)
s=b.context.scene;s.render.engine='CYCLES';s.cycles.samples=2;s.cycles.max_bounces=2;s.cycles.use_denoising=False
s.render.resolution_x=640;s.render.resolution_y=480;s.render.resolution_percentage=50
s.render.image_settings.file_format='PNG';s.render.image_settings.color_mode='RGB';s.view_settings.view_transform='Standard'
s.world=b.data.worlds.new('Hall');s.world.use_nodes=True;bg=next(n for n in s.world.node_tree.nodes if n.type=='BACKGROUND');bg.inputs[0].default_value=(.78,.84,.99,1);bg.inputs[1].default_value=.36
mats={}
def mat(h):
 if h in mats:return mats[h]
 m=b.data.materials.new(h);m.use_nodes=True;t=next(n for n in m.node_tree.nodes if n.type=='BSDF_PRINCIPLED');c=[(int(h[i:i+2],16)/255)**2.2 for i in (0,2,4)]+[1]
 m.diffuse_color=c;t.inputs[0].default_value=c;t.inputs[2].default_value=.65;mats[h]=m;return m
def mesh(n,V,F,h):
 a=b.data.meshes.new(n);a.from_pydata([[v*.001 for v in p] for p in V],[],F);a.update()
 o=b.data.objects.new(n,a);s.collection.objects.link(o);o.data.materials.append(mat(h));return o
def box(n,x,y,z,u,v,w,h):
 o=mesh(n,[(i*u/2,j*v/2,k*w/2)for i in [-1,1]for j in [-1,1]for k in [-1,1]],[(0,1,3,2),(4,6,7,5),(0,4,5,1),(2,3,7,6),(0,2,6,4),(1,5,7,3)],h);o.location=Vector((x,y,z))*.001;return o
box('Ground',0,0,-5,3000,3000,10,'bbbcb9')
for sign in [-1,1]:
 for swap in [0,1]:
  o=box('Wall',0,sign*1506,35,3024,12,70,'7c8086')
  if swap:o.location.x,o.location.y=o.location.y,0;o.rotation_euler.z=rad(90)
 for x in [-1350,1350]:
  y=1350*sign;box('Start',x,y,.1,300,300,.2,'dc26bb')
  txt=b.data.curves.new('Number','FONT');txt.body=str((1 if x<0 else 2)+(2 if sign<0 else 0));txt.align_x='CENTER';txt.align_y='CENTER';txt.size=.14
  ob=b.data.objects.new('Start ID',txt);s.collection.objects.link(ob);ob.location=(x*.001,y*.001,.0003);ob.data.materials.append(mat('262634'))
  for i in range(3):
   a=1120-110*i;box('Bump',x,sign*a,5,300,60,10,'e3e0da');box('Bump',a*(1 if x>0 else -1),y,5,60,300,10,'e3e0da')
 purple='873cb3'
 box('Safe',0,sign*1320,.1,600,300,.2,'c52432' if sign>0 else '1567c9')
 box('Divider',0,sign*1320,10,20,300,20,'24212b')
 for x in [-315,315]:box('Side',x,sign*1320,10,30,300,20,purple)
 box('Rear',0,sign*1485,10,660,30,20,purple)
 o=mesh('Ramp',[(x,y,z)for x in [-330,330]for y,z in [(1140,0),(1170,0),(1170,20)]],[(0,2,1),(3,4,5),(0,1,4,3),(1,2,5,4),(2,0,3,5)],purple)
 if sign<0:o.rotation_euler.z=math.pi
objects=[]
def target(k):
 h=['459633','ed702d','39b9df','202029'][k]
 if k==3:o=mesh('Tetra',[(-20,-11.547,0),(20,-11.547,0),(0,23.094,0),(0,0,32.66)],[(0,2,1),(0,1,3),(1,2,3),(2,0,3)],h)
 else:o=box(['Green','Orange','Cyan'][k],0,0,0,80 if k==1 else 40,40,40,h)
 o.pass_index=len(objects)+1;objects.append(o);return o
for i in range(20):target(0 if i<8 else 1 if i<12 else 2 if i<16 else 3)
b.ops.object.light_add(type='AREA',location=(-.9,-.8,2.6));light=b.context.object;light.data.energy=145;light.data.size=2.3
b.ops.object.camera_add(location=(0,0,4.5));cam=b.context.object;s.camera=cam;cam.data.type='ORTHO';cam.data.ortho_scale=4.28;cam.data.clip_start=.002
def render(path):
 s.render.filepath=str(path);b.ops.render.render(write_still=True)


cam.data.type='PERSP';cam.data.sensor_width=32;cam.data.lens=28
parts=[]
for i,h in [(22,'f1eee4'),(23,'65717b'),(29,'e0e3e4')]:
 f=next(P('.').glob(f'N3A_{i}_*.json'))
 V,F=json.loads(f.read_text());parts.append((mesh(f.stem,V,F,h),i==29))
s.use_nodes=True;s.view_layers[0].use_pass_object_index=True
nt=s.node_tree;layer=next(n for n in nt.nodes if n.type=='R_LAYERS')
sink=nt.nodes.new('CompositorNodeOutputFile');sink.format.file_format='OPEN_EXR';sink.format.color_mode='RGB';sink.format.color_depth='32';sink.base_path=str(out/'raw')
nt.links.new(layer.outputs['IndexOB'],sink.inputs[0])
def turn(p,a):
 T=Matrix.Translation(p);return T@Matrix.Rotation(rad(a),4,'X')@T.inverted()
s.render.use_persistent_data=True
s.render.threads_mode='FIXED';s.render.threads=9
import numpy as np
post = paired or os.getenv('SHOPB_TURN')
for j in (range(2000,3440) if post else range(1200 if os.getenv('SHOPB_CLOSE') else 0,1500)):
 if paired and (j//4)%5 != 4:continue
 name=f"shop{j:04d}"
 dst=out/'mask'/(name+'.txt')
 if dst.exists() or (j<1200 and j%6==4):continue
 rng=random.Random(17643+j)
 group=j%6 if j<1200 else 4
 count=[1,2,3,8,1,0][group]
 if group==4:count=1+j%3
 distance=rng.uniform(.049,.083) if group==4 else rng.uniform(.18,.88)
 angle=rng.uniform(-32,32)
 tilt=max(10,min(64,math.degrees(math.atan2(.135,distance)) + rng.uniform(-11,10)))
 guard=rng.choice([0,106]) if group==4 else rng.choice([106,106,106,0,rng.uniform(10,95)])
 A=Matrix.Translation((rng.uniform(-.62,.62),rng.uniform(-.92,.05),0))@Matrix.Rotation(rad(angle),4,'Z')
 for o,move in parts:o.matrix_world=A@(turn((0,-.009,.034),guard) if move else Matrix.Identity(4))
 cam.matrix_world=A@turn((0,-.051,.102),-tilt)@Matrix.Translation((0,-.04494,.15597))@Matrix.Rotation(rad(90),4,'X')
 cam.data.lens=rng.uniform(26,30)
 shift=rng.uniform(-.29,.29)*distance
 if group==4:shift=rng.uniform(-.008,.008)
 spacing=rng.uniform(.041,.055) if group==3 else rng.uniform(.045,.095)
 if group==4:spacing=.042
 if post:
  count=(j-2000)%4
  guard=0
  tilt=rng.uniform(31,56)
  if paired:tilt=50.0
  distance=rng.uniform(.027,.067 if count==3 else .096)
  spacing=rng.uniform(.041,.047)
  shift=rng.uniform(-.037,.037) if count==1 else rng.uniform(-.01,.01)
  if count==1 and j%8==1:shift=rng.choice([-.037,.037])
  for ob,moving in parts:
   if moving:ob.matrix_world=A
  cam.matrix_world=A@turn((0,-.051,.102),-tilt)@Matrix.Translation((0,-.04494,.15597))@Matrix.Rotation(rad(90),4,'X')

 for i,o in enumerate(objects):
  o.hide_render=True
  if i<count:
   width=min(2 if group==4 else 4,count)
   x=shift+(i%width-(width-1)/2)*spacing
   y=distance+i//width*spacing
   if group==4 and i==2:x=shift
   rot=0 if spacing<.057 else rng.uniform(-35,35)
  elif i>=8 and i%4<2 and rng.random()<.55:
   x=shift+(-1 if i%2 else 1)*(.078+min(count,4)*spacing/2)
   y=distance+((i-8)//4-1)*.115
   if group==4:y+=.20
   rot=rng.uniform(-30,30)
  else:continue
  o.hide_render=False
  o.matrix_world=A@Matrix.Translation((x,y,.02 if i<16 else 0))@Matrix.Rotation(rad(rot),4,'Z')
 light.location=(rng.uniform(-1.5,1.5),rng.uniform(-1.5,1.5),rng.uniform(1.6,3))
 light.data.energy=rng.uniform(56,250);light.data.size=rng.uniform(.4,2.7)
 light.data.color=rng.choice([(1,.83,.66),(.72,.83,1),(1,1,1)])
 bg.inputs[1].default_value=rng.uniform(.18,.58)
 sink.file_slots[0].path=name+'_'
 if group==4:s.cycles.samples=3 if post else 5
 if j==0:b.ops.wm.save_as_mainfile(filepath=str(out/'ShopB.blend'))
 if j==2000:b.ops.wm.save_as_mainfile(filepath=str(out/'Turn.blend'))
 render(out/'rgb'/(name+'.png'))
 exr=out/'raw'/(name+'_0001.exr')
 im=b.data.images.load(str(exr));a=np.empty(320*240*4,np.float32);im.pixels.foreach_get(a)
 ids=np.rint(a.reshape(240,320,4)[::-1,:,0]).astype(np.uint8);b.data.images.remove(im)
 labels=[]
 for idx in np.unique(ids):
  if idx==0:continue
  yy,xx=np.where(ids==idx)
  if len(xx)<22:continue
  x,y,X,Y=xx.min(),yy.min(),xx.max()+1,yy.max()+1
  labels.append(f'{max(0,(int(idx)-1)//4-1)} {(x+X)/640} {(y+Y)/480} {(X-x)/320} {(Y-y)/240}')
 dst.write_text('\n'.join(labels))
 with (out/'poses.csv').open('a') as fp:print(name,count,tilt,guard,angle,distance,light.data.energy,light.data.size,tuple(light.data.color),bg.inputs[1].default_value,file=fp)
