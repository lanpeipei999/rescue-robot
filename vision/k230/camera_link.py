"""CanMV red first-trip adapter. Deploy with embedded/k230/k230_green_mission.py beside this file."""
from k230_detector import Detector
from k230_green_mission import CommandReader, mission_frame
def red_zone(planar):
    # Sample 4x3 pixel tiles on RGB planar preview. Require a red run with purple underneath.
    a=planar.reshape((3,480,640))
    bands=[]
    for y in range(96,480,3):
        start=None
        for x in range(0,644,4):
            red=x<640 and a[0,y,x]>=110 and a[1,y,x]<=63 and a[2,y,x]<=86
            if red and start is None:start=x
            if not red and start is not None:
                if x-start>35:bands.append((start,y,x))
                start=None
    for x,y,X in sorted(bands,key=lambda item:-item[1]):
        hits=0
        for j in range(y+1,min(480,y+78),4):
            for i in range(x,X,4):
                if 48<=a[0,j,i]<=184 and 18<=a[1,j,i]<=116 and a[2,j,i]>=92:hits+=1
            if hits>=4:
                return (0,0,0,0,4|(5120 if y>397 else 4096 if y>260 else 0),(x+X)//2-320)
    return (0,0,0,0,0,0)
class RedFirstTrip:
    def __init__(self,path):
        self.net=Detector(path)
        self.reader=CommandReader()
        self.token=0
        self.seq=0
        self.zone=False
    def process(self,planar,received):
        for cmd,token in self.reader.feed(received):
            if cmd=='RED' and token!=self.token:
                self.token=token;self.seq=0;self.zone=False
            elif cmd=='ZONE' and token==self.token:self.zone=True
            elif cmd=='STOP' and token==self.token:self.token=0
            elif cmd in ('BLUE','DIRECT','CHECK_BLUE'):self.token=0
        if not self.token:return None
        obs=red_zone(planar) if self.zone else self.net.observe(planar)
        msg=mission_frame(self.token,self.seq,obs,'ZONE' if self.zone else None)
        self.seq=(self.seq+1)%10000
        return msg
