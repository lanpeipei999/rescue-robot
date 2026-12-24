"""Run after python build.py --bench --deep, with a distinct output prefix."""
from run import run
import json
from pathlib import Path
cases = [
    ("Nominal", {}),
    ("YawLeft", {"yaw0":1}),
    ("YawRight", {"yaw0":-1}),
    ("GripLow", {"fr":.36}),
    ("GripHigh", {"fr":.44}),
    ("Pair", {"count":2}),
    ("Triple", {"count":3}),
    ("Spaced", {"count":3, "spacing":135}),
    ("Grid", {"count":20}),
    ("Plus3", {"yaw0":3}),
    ("Minus3", {"yaw0":-3}),
]
for count in (2,3):
    for i,(yaw,gap) in enumerate(((0,42),(0,44),(1,43),(-1,43))):
        cases.append((f"Stress{count}_{i}",dict(count=count, yaw0=yaw, spacing=gap)))

if __name__=="__main__":
    import sys
    for name,params in cases:
        if len(sys.argv)>1 and name not in sys.argv[1:]:
            continue
        run("Review"+name, **{"count":1,"overlay":name=="Nominal",**params})
        d=json.loads(Path("firmware/shopb/Review"+name+".json").read_text())
        ok=(d["final"]=="DONE" and d["reported"]==1 and len(d["delivery"])==1
            and all(ids==d["delivery"] and abs(angle)<5 for step,ids,angle in d["audit"] if step=="PROBE")
            and d["max_closed"]==1 and not d["contact"] and d["danger"]<1)
        print("RESULT",name,ok,d["final"],d["t"],d["contact"],d["delivery"],d["danger"],flush=True)
