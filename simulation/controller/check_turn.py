"""Run after python build.py --bench --deep, with a distinct output prefix."""
from run import run
from referee import passed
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
    success=True
    for name,params in cases:
        if len(sys.argv)>1 and name not in sys.argv[1:]:
            continue
        run("Wing"+name, **{"count":1,"overlay":name=="Nominal","overhead":name=="Grid",**params})
        d=json.loads(Path("firmware/shopb/Wing"+name+".json").read_text())
        ok=passed(d)
        success &= ok
        print("RESULT",name,ok,d["final"],d["t"],d["contact"],d["delivery"],d["danger"],flush=True)
    sys.exit(0 if success else 1)
