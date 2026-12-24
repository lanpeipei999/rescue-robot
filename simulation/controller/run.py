import sys
from pathlib import Path
sys.path.insert(0,str(Path('../../embedded/k230').resolve()))
from host import *
assert P(m.__file__).resolve()==P('../../embedded/k230/k230_green_mission.py').resolve()
from referee import Audit
from progress_watch import ProgressWatch
out=P('firmware/shopb');out.mkdir(exist_ok=True)

import cv2

from two import scene
from rig import *
from PIL import Image,ImageDraw,ImageFont
def camera_view(rend,d,R,p):
  for cam in rend.scene.camera:
   cam.pos[:]=d.xpos[1]+R@np.array([0,-.051+.00606*cos(p)+.05397*sin(p),.102-.00606*sin(p)+.05397*cos(p)])
   cam.forward[:]=R@[0,cos(p),-sin(p)];cam.up[:]=R@[0,sin(p),cos(p)]
   cam.frustum_bottom=-cam.frustum_near*240/560;cam.frustum_top=-cam.frustum_bottom
  return rend.render()


def appearance(M,pts):
 M.vis.map.znear=.001;M.geom('ground').size[:]=[4,4,.1]
 M.vis.headlight.ambient[:]=[.55]*3;M.vis.headlight.diffuse[:]=[.41]*3
 M.geom('ground').rgba[:]=[.78,.79,.8,1]
 M.geom('divider').rgba[:]=[.14,.13,.17,1]
 for name in ['rear','wall','rightwall','rail','divider']:
  if name != 'divider':M.geom(name).rgba[:]=[.57,.34,.84,1]
  M.geom('blue_'+name).rgba[:]=M.geom(name).rgba
 for j,pt in enumerate(pts):M.geom('cube'+str(j)).rgba[:]=dict(green=[.3,.75,.11,1],orange=[1,.48,.09,1],blue=[.39,.65,.79,1],black=[.08,.09,.1,1])[pt[2]]

def run(key,tilt=12,off=60,fr=.4,yaw0=0,count=20,near=36,spacing=43,overlay=True,overhead=False,forward_offset=0,wheel_pulse=None,grid=1,record=True,historical=False):
 if historical != Path("firmware/visual_grid").exists():
  raise RuntimeError("Historical replay requires an explicit --corner build and historical=True")
 if overlay:
  from vision import detect,annotate
 else:
  cv2.setNumThreads(1)
 pts,want,x,y=scene('grid'+str(grid),.5,off)
 if count<20:
  pts=[(x+(i-(count-1)/2)*spacing,y-120,'green',0) for i in range(count)]
 M,d,n=make(pts,mu=fr);q=d.qpos
 q[0]=x/1000;q[1]=(y+310+forward_offset)/1000;q[3:7]=[-sin(radians(yaw0)/2),0,0,cos(radians(yaw0)/2)];q[11]=radians(106)
 appearance(M,pts)
 rend=mj.Renderer(M,480,640)
 test=TripTest();test.program=P('firmware/test.exe').resolve();test.setUp();test.send(cmd='r4');test.trip_team='RED'
 lock=m.GreenLock();frames=[];history=[];audit=[];danger=0;travel=[0.0]*n;contact=False;wheel=q[7]+q[8];odom=0;yaw=0;last=math.pi+radians(yaw0)
 font=ImageFont.truetype('C:/Windows/Fonts/msyhbd.ttc',15)
 checks=set();watch=ProgressWatch();final='TIMEOUT';reason='65 s';holds=[]
 # Diagnostic camera and physics-step audit never feed the controller.
 referee=Audit(pts)
 closed_violation=None
 if overhead:
  top=mj.MjvCamera()
  top.lookat[:]=[.06,-.56,0]
  top.azimuth=90;top.elevation=-90;top.distance=2.55

 servo=None
 for j in range(651):
  mj.mj_forward(M,d);rend.update_scene(d)
  deg=max(0,min(67,tilt+(test.actual_pitch-1700)*(near-tilt)/600));p=radians(deg);R=d.xmat[1].reshape(3,3)
  if lock.deep and test.actual_pitch>2300:
   # Bench-only pose: synthetic 2400 endpoint, not a real servo calibration.
   deg=36+14*(test.actual_pitch-2300)/100
   p=radians(deg)
  rgb=camera_view(rend,d,R,p)
  if test.step in ('SEAT','PROBE','FIND_ZONE') and test.actual_claw==1800 and deg in (36,50) and test.step not in checks:
   deep=camera_view(rend,d,R,radians(50))
   Image.fromarray(deep).save(out/f'{key}_{test.step}_50.png')
   checks.add(test.step)
  if test.step=="FIND_ZONE" and lock.guide_view and deg==36 and "returned" not in checks:
   Image.fromarray(rgb).save(out/f'{key}_return.png')
   checks.add("returned")
  boxes=detect(rgb) if overlay and j%2==0 else []
  frame=ReplayFrame.__new__(ReplayFrame)
  frame.bgr=cv2.cvtColor(rgb,cv2.COLOR_RGB2BGR)
  frame.lab=cv2.cvtColor(frame.bgr,cv2.COLOR_BGR2LAB)
  if j==0 or token!=test.session:
   token=test.session;lock=m.GreenLock(checking=test.team.startswith('CHECK'))
  lock.delivery_view=test.camera_view
  obs=m.observe(frame,lock,'RED',j*100,operator.sub)
  if obs[4]==m.OBSTRUCTED and 'blocked' not in checks:
   Image.fromarray(rgb).save(out/f'{key}_blocked.png');checks.add('blocked')
  if record and (j in (0,46,52,60,75,160,170,240,310) or test.camera_view=="DROP"):
   Image.fromarray(rgb).save(out/f'{key}_raw{j}.png')
  if j==0 and historical and Path('firmware/visual_grid').is_file():
   from grid_servo import GridServo
   servo=GridServo.start(rgb,appearance,camera_view)
  if servo:
   servo.observe(rgb,deg)
  # Detection overlays are diagnostic only. Control uses observe() above.
  if boxes: rgb=annotate(rgb,boxes)
  if record and j in (0,50,65,75,135): Image.fromarray(rgb).save(out/f'{key}_{j}.png')
  total=round((q[7]+q[8]-wheel)*16.25);delta=total-odom;odom=total;a=math.atan2(R[1,0],R[0,0]);yaw+=math.remainder(a-last,2*math.pi);last=a
  test.send(cmd=servo.command() if servo else "-",obs=obs,ms=20,delta=delta,yaw=round(degrees(yaw)*10))
  if test.gaze:
   lock.edge=test.gaze=="EDGE"
   lock.mixed=32 if test.gaze=="MID" else test.gaze=="MIX"
  if test.gaze:lock.wing=-1 if test.gaze=='LEFT' else 1 if test.gaze=='RIGHT' else 0
  if test.gaze in ('TRACK','MIX','MID'):lock.deep=lock.guide_view=lock.looking_up=False
  elif test.gaze:
   lock.set_gaze(test.gaze=='LOOK');lock.deep=test.gaze=='DEEP'
  loc=[(d.xpos[M.body('b'+str(i)).id]-d.xpos[1])@d.xmat[1].reshape(3,3)*1000 for i in range(n)]
  inside=[i for i,v in enumerate(loc) if abs(v[0])<58 and 0<v[1]<109+36*math.sqrt(max(0,1-(v[0]/58)**2))]
  for i,pt in enumerate(pts):
   xy=d.xpos[M.body('b'+str(i)).id,:2]*1000
   travel[i]=max(travel[i],math.hypot(xy[0]-pt[0],xy[1]-pt[1]))
   if pt[2]=='blue':danger=max(danger,travel[i])
  if test.step in ('SEAT','PROBE','FIND_ZONE','ESCORT','RELEASE','VERIFY','DONE'):audit.append([test.step,inside,round(degrees(q[11]),1)])
  history.append([j/10,test.step,test.v,test.w,test.actual_pitch,test.actual_claw,round(deg,1),round(degrees(q[11]),1),*obs,round(q[0]*1000),round(q[1]*1000),round(degrees(yaw),1),test.delivered,int(test.hold_recheck),test.hold_reason])
  if len(history)<2 or history[-1][1]!=history[-2][1]:print(key,history[-1],flush=True)
  if record and j%2==0:
   im=Image.new('RGB',(960 if overhead else 480,398),'#152939');im.paste(Image.fromarray(rgb).resize((480,360)),(0,38));ImageDraw.Draw(im).text((8,8),f'{j/10:.1f}s  {test.step}   v {test.v}   w {test.w}   俯角 {deg:.0f}°   框 {degrees(q[11]):.0f}°',font=font,fill='white')
   if overhead:
    rend.update_scene(d,camera=top)
    im.paste(Image.fromarray(rend.render()).resize((480,360)),(480,38))
    ImageDraw.Draw(im).text((492,8),f'全场俯视     浅蓝最大位移 {referee.peak:.3f} mm',font=font,fill='white')
   frames.append(im)
  if test.step=='HOLD' and (len(history)==1 or history[-2][1]!='HOLD' or history[-2][-2:]!=history[-1][-2:]):
   holds.append([j/10,test.hold_recheck,test.hold_reason])
  if test.step=='DONE' or (test.step=='HOLD' and not test.hold_recheck):
   final=test.step;reason=test.hold_reason;break
  if watch.stalled(j,q[0]*1000,q[1]*1000,degrees(yaw),degrees(q[11])):
   final='STALL_15S';reason='stationary envelope';break
  for k in range(5):
   if k:
    total=round((q[7]+q[8]-wheel)*16.25)
    test.send(cmd=servo.command() if servo else "-",ms=20,delta=total-odom)
    if test.gaze in ("MIX","MID"):lock.mixed=32 if test.gaze=="MID" else True
    if test.gaze in ('LEFT','RIGHT'):lock.wing=-1 if test.gaze=='LEFT' else 1
    odom=total
   goal=radians(max(0,min(106,(1800-test.actual_claw)*106/560)))
   for tick in range(20):
    for ii in (0,1):
     target=test.v+(2*ii-1)*test.w
     if wheel_pulse and ii==1 and j==wheel_pulse[0]:
      target+=wheel_pulse[1]  # One 100 ms motor disturbance, invisible to the controller.
     vel=max(-110,min(110,target))*math.pi/30
     d.qfrc_applied[6+ii]=max(-.056875,min(.056875,.031*(vel-d.qvel[6+ii])))
    d.qfrc_applied[10]=max(-.15,min(.15,3*(goal-q[11])-.045*d.qvel[10]+.0318*cos(q[11])))
    mj.mj_step(M,d)
    referee.step(q)
    if test.step in ("PROBE","FIND_ZONE","ESCORT") and abs(q[11])<radians(5) and not closed_violation:
     # Body poses at the start of this physics step, independent of image rate.
     local=(d.xpos[-n:]-d.xpos[1])@d.xmat[1].reshape(3,3)*1000
     xx,yy=local[:,0],local[:,1]
     ids=np.flatnonzero((abs(xx)<58)&(yy>0)&(yy<109+36*np.sqrt(np.maximum(0,1-(xx/58)**2)))).tolist()
     if len(ids)!=1 or pts[ids[0]][2]!="green" or ids!=inside:
      closed_violation=[j*100+k*20+tick,test.step,ids]
    if not contact and (q[1] > -0.30 or q[1] < -1.98):
     for cc in d.contact:
      names=[M.geom(int(gid)).name for gid in cc.geom]
      if any(h.startswith('blue_') or h in ['rail','wall','rightwall','divider','rear'] for h in names) and not any(h.startswith('cube') for h in names):contact=names;break
 loc=[(d.xpos[M.body('b'+str(i)).id]-d.xpos[1])@d.xmat[1].reshape(3,3)*1000 for i in range(n)]
 print('world',key,(d.xpos[M.body('b0').id]*1000).round(1),flush=True)
 print('FINAL',key,[(i,v.round(1).tolist()) for i,v in enumerate(loc) if abs(v[0])<58 and 0<v[1]<145],flush=True)
 delivery=[]
 for i in range(n):
  if pts[i][2]!="green":continue
  b=M.body('b'+str(i)).id;c=d.xpos[b]*1000;w=np.abs(d.xmat[b].reshape(3,3)).sum(1)*20
  if abs(c[2]-20)<2 and c[1]-w[1]>30 and c[1]+w[1]<300 and c[0]-w[0]>-150 and c[0]+w[0]<140:delivery.append(i)
 (out/f'{key}.json').write_text(json.dumps(dict(key=key,closed_violation=closed_violation,centers_mm=(q[12:].reshape(-1,7)[:,:3]*1000).round(2).tolist(),wheel_pulse=wheel_pulse,forward_offset=forward_offset,visual=servo.report() if servo else None,spacing=spacing,reported=test.delivered,first_center_mm=(d.xpos[M.body('b0').id]*1000).round(2).tolist(),off=off,tilt=tilt,near=near,count=count,fr=fr,yaw0=yaw0,audit=audit,max_probe_angle=max([abs(angle) for step,ids,angle in audit if step=="PROBE"]+[0]),max_closed=max([len(ids) for step,ids,angle in audit if angle<5 and step in ('SEAT','PROBE','FIND_ZONE','ESCORT')]+[0]),peak_mm=[round(v,2) for v in travel],danger=round(danger,3),blue_peak_1ms=referee.peak,blue_clearance=referee.min_clearance,opponent=referee.opponent,grid=grid,contact=contact,delivery=delivery,final=final,last_step=test.step,reason=reason,holds=holds,t=j/10)))
 test.send(cmd='0',ms=20)
 assert (test.v,test.w)==(0,0)
 if servo:servo.close()
 rend.close();test.doCleanups()
 with open(out/f'闭环{key}.csv','w',encoding='utf-8-sig',newline='') as fp:
  w=csv.writer(fp);w.writerow(['秒','状态','v','w','俯仰us','爪us','俯角','框角','跟踪','dx','dy','像素','flags','区偏差','x','y','yaw','送达','临时复核','停车原因']);w.writerows(history)
 if frames: frames[0].save(out/f'闭环{key}.gif',save_all=True,append_images=frames[1:],duration=200,loop=0)
 print(key,collections.Counter(z[1] for z in history),history[-1],flush=True)
if __name__=='__main__':
 for n in (1,2,3,20):run('ShopB'+str(n),count=n)
