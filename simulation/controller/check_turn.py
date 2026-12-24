"""Run after python build.py --bench, with a distinct output prefix."""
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
if __name__=="__main__":
    for name,params in cases:
        run("Turn"+name, **{"count":1,"overlay":name=="Nominal",**params})
        d=json.loads(Path("firmware/shopb/Turn"+name+".json").read_text())
        ok=(d["final"]=="DONE" and d["reported"]==1 and len(d["delivery"])==1
            and not d["contact"] and d["danger"]<1)
        print("RESULT",name,ok,d["final"],d["t"],d["contact"],d["delivery"],d["danger"],flush=True)
