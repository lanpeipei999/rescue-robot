"""Red-team ShopB audit. No measurements here are controller inputs."""
import math

# Fig. 6 in rig coordinates (millimetres). Include the sloped front rail.
BAYS = ((-180,480,0,360), (-180,480,-2640,-2280))
LOCKED = ("PROBE","FIND_ZONE","ESCORT")


def clearance(x,y,half,bay):
    left,right,bottom,top = bay
    return math.hypot(max(left-x-half,x-right-half,0),
                      max(bottom-y-half,y-top-half,0))


class Audit:
    def __init__(self, pts):
        self.blue = [(12+i*7,x,y) for i,(x,y,color,_) in enumerate(pts) if color=="blue"]
        self.peak = 0.
        self.min_clearance = None
        self.opponent = False

    def step(self,q):
        # Enclosing radii cover tilted cubes and the entire car including caster.
        if q[1] < -1.99 and clearance(q[0]*1000,q[1]*1000,270,BAYS[1]) == 0:
            self.opponent = True
        for addr,bx,by in self.blue:
            x,y = q[addr]*1000,q[addr+1]*1000
            self.peak = max(self.peak,math.hypot(x-bx,y-by))
            distance = min(clearance(x,y,35,bay) for bay in BAYS)
            if self.min_clearance is None or distance < self.min_clearance:
                self.min_clearance = distance


def passed(d):
    # ESCORT includes the deliberate open-frame ramp push after ZONE_NEAR.
    # The other two states must stay closed. Never allow a passenger swap.
    locked = [(ids,angle) for step,ids,angle in d["audit"] if step in LOCKED
              and (step!="ESCORT" or abs(angle)<5)]
    for step,ids,angle in d["audit"]:
        if step=="ESCORT" and abs(angle)>=5 and ids and ids!=d["delivery"]:
            return False
    return (d["final"]=="DONE" and d["reported"]==len(d["delivery"])==1
            and all(any(s==step and abs(a)<5 for s,_,a in d["audit"]) for step in LOCKED)
            and all(ids==d["delivery"] and abs(angle)<5 for ids,angle in locked)
            and not d.get("closed_violation") and d["max_closed"]==1 and not d["contact"] and not d["opponent"]
            and (d["blue_clearance"] is None or d["blue_clearance"]>150))
