import sys
sys.path.insert(0,'../../vision/k230')
from host import *
from vision import detect,annotate
from decision import evidence
out=P('../../simulation/results')

import cv2

from two import scene
from rig import *
from PIL import Image,ImageDraw,ImageFont
def run(key,tilt,off=60,fr=.4,yaw0=0):
 pts,want,x,y=scene('grid1',.5,off)
 M,d,n=make(pts,mu=fr);q=d.qpos
 q[0]=x/1000;q[1]=(y+310)/1000;q[3:7]=[-sin(radians(yaw0)/2),0,0,cos(radians(yaw0)/2)];q[11]=radians(106)
 M.vis.map.znear=.001;M.geom('ground').size[:]=[4,4,.1]
 M.vis.headlight.ambient[:]=[.55]*3;M.vis.headlight.diffuse[:]=[.41]*3
 M.geom('ground').rgba[:]=[.78,.79,.8,1]
 for name in ['divider','rear','wall','rail']:M.geom(name).rgba[:]=[.57,.34,.84,1]
 for j,pt in enumerate(pts):M.geom('cube'+str(j)).rgba[:]=dict(green=[.3,.75,.11,1],orange=[1,.48,.09,1],blue=[.11,.67,.98,1],black=[.08,.09,.1,1])[pt[2]]
 rend=mj.Renderer(M,480,640)
 test=TripTest();test.program=P('firmware/test.exe').resolve();test.setUp();test.send(cmd='r4');test.trip_team='RED'
 lock=m.GreenLock();frames=[];history=[];audit=[];danger=0;contact=False;wheel=q[7]+q[8];yaw=0;last=math.pi+radians(yaw0)
 font=ImageFont.truetype('C:/Windows/Fonts/msyhbd.ttc',15)
 for j in range(521):
  mj.mj_forward(M,d);rend.update_scene(d)
  deg=max(0,min(67,tilt+(test.actual_pitch-1700)*.070));p=radians(deg);R=d.xmat[1].reshape(3,3)
  for cam in rend.scene.camera:
   cam.pos[:]=d.xpos[1]+R@np.array([0,-.051+.00606*cos(p)+.05397*sin(p),.102-.00606*sin(p)+.05397*cos(p)])
   cam.forward[:]=R@[0,cos(p),-sin(p)];cam.up[:]=R@[0,sin(p),cos(p)]
   cam.frustum_bottom=-cam.frustum_near*240/560;cam.frustum_top=-cam.frustum_bottom
  rgb=rend.render();boxes=detect(rgb);obs=evidence(boxes)
  if test.camera_view=='ZONE':

   red=cv2.inRange(rgb,(110,0,0),(255,63,86))
   purple=cv2.inRange(rgb,(48,18,92),(184,116,255))
   rects=sorted([cv2.boundingRect(c) for c in cv2.findContours(red,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)[0] if cv2.contourArea(c)>65])
   obs=(0,0,0,0,0,0)
   if rects:
    xx,yy,ww,hh=rects[0]
    if ww>35 and np.count_nonzero(purple[max(0,yy+hh-18):yy+hh+78,max(0,xx-15):xx+ww+15])>45:
     obs=(0,0,0,0,4|(1024|4096 if yy+hh>397 else (4096 if yy+hh>260 else 0)),xx+ww//2-320)
  rgb=annotate(rgb,boxes)
  if key=='N' and j in [0,180,190,290,325]:Image.fromarray(rgb).save(out/f'frame{j}.png')
  delta=round((q[7]+q[8]-wheel)*16.25);wheel=q[7]+q[8];a=math.atan2(R[1,0],R[0,0]);yaw+=math.remainder(a-last,2*math.pi);last=a
  test.send(obs=obs,ms=20,delta=delta,yaw=round(degrees(yaw)*10))
  loc=[(d.xpos[M.body('b'+str(i)).id]-d.xpos[1])@d.xmat[1].reshape(3,3)*1000 for i in range(n)]
  inside=[i for i,v in enumerate(loc) if abs(v[0])<58 and 0<v[1]<109+36*math.sqrt(max(0,1-(v[0]/58)**2))]
  danger=max(danger,max(float(np.linalg.norm(d.xpos[M.body('b'+str(i)).id,:2]*1000-np.array(pts[i][:2]))) for i in range(12,16)))
  if test.step in ('CHECK_ONE','EXTRACT','TURN_HOME','FIND_BAY','DRIVE_BAY','RELEASE','EXIT_BAY','FINISHED'):audit.append([test.step,inside,round(degrees(q[11]),1)])
  history.append([j/10,test.step,test.v,test.w,test.actual_pitch,test.actual_claw,round(deg,1),round(degrees(q[11]),1),*obs,round(q[0]*1000),round(q[1]*1000),round(degrees(yaw),1),test.delivered])
  if len(history)<2 or history[-1][1]!=history[-2][1]:print(key,history[-1],flush=True)
  if j%2==0:
   im=Image.new('RGB',(480,398),'#152939');im.paste(Image.fromarray(rgb).resize((480,360)),(0,38));ImageDraw.Draw(im).text((8,8),f'{j/10:.1f}s  {test.step}   v {test.v}   w {test.w}   俯角 {deg:.0f}°   框 {degrees(q[11]):.0f}°',font=font,fill='white');frames.append(im)
  if test.step in ('FINISHED','STOP_N'):break
  for k in range(5):
   if k:test.send(ms=20)
   goal=radians(max(0,min(106,(1800-test.actual_claw)*106/560)))
   for tick in range(20):
    for ii in (0,1):
     vel=max(-110,min(110,test.v+(2*ii-1)*test.w))*math.pi/30
     d.qfrc_applied[6+ii]=max(-.056875,min(.056875,.031*(vel-d.qvel[6+ii])))
    d.qfrc_applied[10]=max(-.15,min(.15,3*(goal-q[11])-.045*d.qvel[10]+.0318*cos(q[11])))
    mj.mj_step(M,d)
    if test.step in ('DRIVE_BAY','RELEASE','EXIT_BAY') and not contact:
     for cc in d.contact:
      names=[M.geom(int(gid)).name for gid in cc.geom]
      if any(h in ['rail','wall','divider','rear'] for h in names) and not any(h.startswith('cube') for h in names):contact=names;break
 loc=[(d.xpos[M.body('b'+str(i)).id]-d.xpos[1])@d.xmat[1].reshape(3,3)*1000 for i in range(n)]
 print('FINAL',key,[(i,v.round(1).tolist()) for i,v in enumerate(loc) if abs(v[0])<58 and 0<v[1]<145],flush=True)
 delivery=[]
 for i in range(8):
  b=M.body('b'+str(i)).id;c=d.xpos[b]*1000;w=np.abs(d.xmat[b].reshape(3,3)).sum(1)*20
  if c[1]-w[1]>30 and c[1]+w[1]<330 and c[0]-w[0]>-150 and c[0]+w[0]<140:delivery.append(i)
 (out/f'{key}.json').write_text(json.dumps(dict(key=key,off=off,tilt=tilt,fr=fr,yaw0=yaw0,audit=audit,danger=round(danger,1),contact=contact,delivery=delivery,final=test.step,t=j/10)))
 rend.close();test.doCleanups()
 with open(out/f'闭环{key}.csv','w',encoding='utf-8-sig',newline='') as fp:
  w=csv.writer(fp);w.writerow(['秒','状态','v','w','俯仰us','爪us','俯角','框角','数量','dx','dy','像素','flags','区偏差','x','y','yaw','送达']);w.writerows(history)
 frames[0].save(out/f'闭环{key}.gif',save_all=True,append_images=frames[1:],duration=150,loop=0)
 print(key,collections.Counter(z[1] for z in history),history[-1],flush=True)
if __name__=='__main__':
 run('N',18)


