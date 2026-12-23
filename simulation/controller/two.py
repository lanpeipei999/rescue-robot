from rig import *
def scene(kind,gap,offset):
 p=40+gap;Y=-1140;X=150
 if kind.startswith('grid'):
  pts=[(X+x*p,Y+y*p,'green',0) for y in [.5,-.5] for x in [-1.5,-.5,.5,1.5]]
  pts+=[(X+x*p,Y+y*p,'orange',0) for y in [1.5,-1.5] for x in [-2,2]]
  pts+=[(X+x*p,Y+y*p,'blue',0) for x,y in [(.5,1.5),(-.5,-1.5),(-2.5,.5),(2.5,-.5)]]
  pts+=[(X+x*p,Y+y*p,'black',a) for x,y,a in [(-.5,1.5,0),(.5,-1.5,180),(-2.5,-.5,90),(2.5,.5,-90)]]
  r=int(kind[-1]);a=math.pi*r/2
  pts=[(X+(x-X)*cos(a)-(y-Y)*sin(a),Y+(y-Y)*cos(a)+(x-X)*sin(a),c,b+90*r) for x,y,c,b in pts]
  return pts,1,X+offset,Y+p*(1.5 if r%2 else .5)
 if kind.startswith('open'):
  count=int(kind[-1]);front=[(0,0)] if count==1 else [(-21,0),(21,0)]
  if count==3:front.append((-21,-42))
  pts=[(X+x,Y+y,'green',0) for x,y in front]+[(X+dx,Y+dy,'blue' if dx>0 else 'green',0) for dx in [-1*gap,gap] for dy in [0,-42]]
  return pts,count,X+offset,Y
 rows={'single':[(0,0)],'pair':[(-.5,0),(.5,0)],'line':[(0,0),(0,-1)],'L':[(-.5,0),(.5,0),(-.5,-1)],'edge':[(0,0),(-1,0),(1,0),(0,-1)],'side':[(0,0),(-1,0),(1,0)]}
 pts=[(X+x*p,Y+y*p,'green',0) for x,y in rows[kind]]
 return pts,1 if kind in ['side','edge'] else len(pts),X+offset,Y
def run(kind='single',gap=2,offset=0,depth=36,rate=1.4,turn=1,fr=.4,film=.10,yaw=0,dt=.001,save=False,debug=False,reverse=255,carry=200,push=0,sweep=0,low=False,ret=330,speed=410,focal=560,wig=0,noise=0,second=0,spin=0):
 pts,want,ax,ay=scene(kind,gap,offset)
 m,d,n=make(pts,mu=fr,film=film,dt=dt)
 q=d.qpos;u=d.qvel
 q[0]=ax/1000;q[1]=(ay+310)/1000
 start=math.pi+radians(yaw)
 q[3:7]=[cos(start/2),0,0,sin(start/2)];q[11]=radians(106)
 mj.mj_forward(m,d)
 idx=[m.body('b'+str(i)).id for i in range(n)]
 names=[m.geom(i).name for i in range(m.ngeom)]
 green=set(i for i,p in enumerate(pts) if p[2]=='green')
 frames=[];phase=0;ts=0;log=[];target=[];fault='';last=0;ref=-999;closeAngle=-1;advance=0;maxother=0;danger=0;jam=False;peak=0;touch=set();ang=0;lost=False;prev=start;heading=start;shift=0
 def local():
  return [(d.xpos[b]-d.xpos[1])@d.xmat[1].reshape(3,3)*1000 for b in idx]
 def inside():
  return [i for i,(x,y,z) in enumerate(local()) if abs(x)<58 and 0<y<109+36*math.sqrt(max(0,1-(x/58)**2))]
 def step(k):
  nonlocal phase,ts
  phase=k;ts=t;log.append([k,round(t,3)])
 dist=300;origin=ay+310;pick=-1;back=0
 seen={};trace=[];pitch=28;look=28;count=0;verified=False
 def see():
  p=radians(pitch);R=d.xmat[1].reshape(3,3)
  C=d.xpos[1]+R@np.array([0,-.051+.00606*cos(p)+.05397*sin(p),.102-.00606*sin(p)+.05397*cos(p)])
  obs={}
  for i,b in enumerate(idx):
   V=d.xpos[b]-C;V[2]+=.017 if pts[i][2]!='black' else .009
   h,j,k=V@R;z=j*cos(p)-k*sin(p)
   if z<=.04 or z>.9:continue
   px=320-focal*h/z;py=240-focal*(j*sin(p)+k*cos(p))/z
   if not (9<px<631 and 9<py<471):continue
   hit=np.array([-1],dtype=np.int32)
   mj.mj_ray(m,d,C,V,None,1,-1,hit)
   if hit[0]<0 or m.geom_bodyid[hit[0]]!=b:continue
   u0=(320-round(px/3)*3)/focal;v0=(240-round(py/3)*3)/focal
   height=.009 if pts[i][2]=='black' else .037
   scale=(C[2]-height)/(sin(p)-v0*cos(p))
   obs[i]=(C+R@np.array([u0,cos(p)+v0*sin(p),v0*cos(p)-sin(p)])*scale)[:2]*1000+noise*np.array([sin(i+t),cos(i+t)])
  return obs
 if push:
  phase=10
  if low:q[11]=0
 for j in range(int(45/dt)):
  t=d.time;elapsed=t-ts;car=d.xmat[1];a=atan2(car[3],car[0]);heading+=math.remainder(a-prev,2*math.pi);prev=a
  x,y=q[:2]*1000;g=degrees(q[11]);v=0;w=0;goal=0
  def track(h):return max(-1,min(1,5*math.remainder(h-a,2*math.pi)))
  if phase==10:
   goal=0;v=min(speed,max(0,(t-.12)*900));w=track(start+radians(wig)*sin(5*t))
   if y<ay-push or elapsed>3.25:step(11)
  elif phase==11:
   goal=0;w=max(-1.7,min(1.7,5*math.remainder(start+radians(sweep)-a,2*math.pi)))
   if elapsed>abs(sweep)/80+.18:rx=x;ry=y;step(12)
  elif phase==15:
   goal=106;v=285;w=track(start+radians(sweep))
   if math.hypot(x-rx,y-ry)>second or elapsed>1.8:step(16)
  elif phase==16:
   goal=106;w=max(-1.9,min(1.9,6*math.remainder(start+radians(sweep+spin)-a,2*math.pi)))
   if elapsed>abs(spin)/95+.2:rx=x;ry=y;sweep+=spin;second=0;step(12)
  elif phase==12:
   goal=106 if spin and not second else min(106,elapsed*168);v=-240;w=track(start+radians(sweep))
   if second and (math.hypot(x-rx,y-ry)>165 or elapsed>1.1):rx=x;ry=y;step(15)
   elif not second and (math.hypot(x-rx,y-ry)>ret or elapsed>3.6):
    mid=math.atan2(x-150,-1140-y);mid=a+math.remainder(mid-a,2*math.pi);step(13)
  elif phase==13:
   goal=106
   aim=mid+radians(min(62,-62+max(0,elapsed-1.6)*52))
   w=max(-1.65,min(1.65,6*math.remainder(aim-a,2*math.pi)))
   if j%round(.05/dt)==0:seen.update(see())
   if elapsed>4.25:
    A=np.array([x+72*sin(a),y-72*cos(a)])
    def rank(i):
     f=seen[i]-A;r=np.linalg.norm(f);f=f/r
     if r<depth+80 or r>800:return -9999
     score=120
     for k,B in seen.items():
      if k==i:continue
      V=B-seen[i];u=abs(V[0]*f[1]-V[1]*f[0]);z=V@f
      extra=18 if pts[k][2]=='orange' else 0
      score=min(score,max(u-87-extra,z-(146-depth+25)-extra,-z-r)-max(0,min(22,-z-depth)))
     return score-.035*r
    picks=[i for i in seen if i in green and rank(i)>-999]
    if not picks:fault='blind';step(9)
    else:
     pick=max(picks,key=rank);tx,ty=seen[pick];start=math.atan2(A[0]-tx,ty-A[1]);step(14)
  elif phase==14:
   goal=106;w=max(-1.8,min(1.8,6*math.remainder(start-a,2*math.pi)))
   if abs(math.remainder(start-a,2*math.pi))<.015 or elapsed>3.8:step(0)
  elif phase==0 and push:
   goal=106;dist=(tx-x)*(-sin(start))+(ty-y)*cos(start)-depth
   if j%round(.05/dt)==0:
    obs=see()
    if pick in obs:
     tx,ty=obs[pick];start=math.atan2(x+72*sin(a)-tx,ty-y+72*cos(a));last=t
   v=min(220,max(0,dist*6));w=track(start)
   if dist<1 or elapsed>4:
    if t-last>.2 or abs(dist)>6:fault='track';step(9)
    else:step(1)
  elif phase==0:
   goal=106;dist=y-ay-depth;v=min(185,max(0,dist*5),max(0,(t-.1)*1000));w=track(start)
   if dist<1 or elapsed>2.7:step(1)
  elif phase==1:
   goal=106*max(0,1-elapsed/.68);w=track(start)
   if elapsed>1.05:
    closeAngle=round(degrees(q[11]),1)
    advance=round(dist+depth if push else y-ay,1);bx=x;by=y
    target=inside()
    shift=max([math.hypot(d.xpos[b,0]*1000-pts[i][0],d.xpos[b,1]*1000-pts[i][1]) for i,b in enumerate(idx) if i not in target]+[0])
    if abs(g)>3 or abs(advance-depth)>6:fault='blocked'
    elif len(target)!=want or not set(target)<=green:fault='wrong'
    if push and target!=[pick]:fault='miss'
    if push and not fault:
     verified=pick in see()
     if not verified:fault='occluded'
    if fault:step(9)
    elif reverse:step(2)
    else:step(3)
  elif phase==2 and push:
   back=math.hypot(x-bx,y-by);v=-min(155,max(0,(reverse-back)*6));w=track(start)
   if back>=reverse-3 or elapsed>3:step(3)
  elif phase==2:
   v=-min(140,max(0,(ay+depth+reverse-y)*6));w=track(start)
   if y>ay+depth+reverse-4 or elapsed>3.2:step(3)
  elif phase==3:
   e=math.remainder(-a,2*math.pi) if push else math.pi*turn+math.pi-heading;w=max(-rate,min(rate,4*e))
   if abs(e)<.065 or elapsed>6:step(4)
  elif phase==4:
   h=math.atan2(x,max(280,-y-150));w=track(h);v=min(carry,elapsed*650+30)
   if y>=-230:step(5);ref=y;last=t
  elif phase==5:
   w=track(0);v=min(180,max(28,(35-y)*15))
   if t-last>=.16:
    if y-ref<4:jam=True
    ref=y;last=t
   if jam or y>=34.8 or elapsed>3:step(6)
  elif phase==6:
   if elapsed>.25:step(7)
  elif phase==7:
   v=-120
   if y<=-100 or elapsed>1.8:step(8)
  elif phase==8:
   if elapsed>.4:break
  elif phase==9:
   goal=min(106,elapsed*155)
   if elapsed>1:break
  if phase==5:goal=min(1,max(0,(y+160)/45))*6+min(1,max(0,(y+110)/55))*19
  if phase in (6,7,8):goal=25
  look=25 if phase in (10,11,12,13,14) else (min(53,max(20,degrees(atan2(115,dist+depth+18)))) if phase==0 else (53 if phase in (1,2) else 22))
  pitch+=max(-110*dt,min(110*dt,look-pitch))
  if save and j%round(.02/dt)==0:trace.append(round(pitch,1))
  for i in range(2):
   torque=.031*((v+(2*i-1)*91*w)/32.5-u[6+i])
   d.qfrc_applied[6+i]=max(-.056875,min(.056875,torque))
  d.qfrc_applied[10]=max(-.15,min(.15,3*(radians(goal)-q[11])-.045*u[10]+.0318*cos(q[11])))
  mj.mj_step(m,d)
  if j%round(.02/dt)==0:
   if phase in [2,3,4] and sorted(inside())!=target:lost=True
   if phase in [2,3,4]:peak=max(peak,max([d.xpos[idx[i],2]*1000 for i in target]+[0]))
   if debug and j%round(.5/dt)==0:print(phase,round(t,1),round(x),round(y),round(degrees(heading)),round(g),inside(),[v[:2].round(1).tolist() for v in local()[:3]])
   if save:frames.append([round(t,3),phase,*[round(z,7) for z in q]])
   if n>want:
    for i,b in enumerate(idx):
     if kind.startswith('grid') or i>=want:
      sh=math.hypot(d.xpos[b,0]*1000-pts[i][0],d.xpos[b,1]*1000-pts[i][1]);maxother=max(maxother,sh)
      if pts[i][2]=='blue':danger=max(danger,sh)
  if j%4==0 and 5<=phase<=8 and phase!=9:
   for c in d.contact:
    b1,b2=names[c.geom1],names[c.geom2]
    if set([b1,b2])&{'rail','wall','divider','rear'} and 'cube' not in b1+b2:touch.add(b1+' '+b2)
 edge=[];final=[]
 for i,b in enumerate(idx):
  if i not in green:continue
  p=d.xpos[b]*1000;h=np.abs(d.xmat[b].reshape(3,3)).sum(1)*20
  margin=min(p[1]-h[1]-30,p[0]-h[0]+150,140-p[0]-h[0],330-p[1]-h[1])
  if i in target:edge.append(round(float(margin),1))
  if margin>0:final.append(i)
 return dict(verified=verified,seen=len(seen),pitch=trace,pick=pick,angle=closeAngle,depthEnd=advance,maxother=round(maxother,2),danger=round(danger,2),kind=kind,want=want,close=target,shift=round(shift,1),fault=fault,lost=lost,peak=round(float(peak),2),jam=jam,touch=sorted(touch),margin=edge,final=final,ok=phase==8 and not fault and not lost and not jam and not touch and final==target and (not kind.startswith('open') or target==list(range(want))),phase=phase,t=round(t,2)),[pts,frames,log]
if __name__=='__main__':
 for k in ['single','pair','line','L','grid']:print(run(k,debug=k=='L')[0])


