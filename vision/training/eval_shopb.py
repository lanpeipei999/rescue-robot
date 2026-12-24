"""Score exact visible green counts and one-to-one localization on fixed blind views."""
from pathlib import Path
from collections import defaultdict
import json, os
os.environ["YOLO_OFFLINE"]="true"
from ultralytics import YOLO
import torch
torch.set_num_threads(5)
root=Path('runs/local')
images=sorted((root/'shopb1500/images/hold').glob('*.png'))
assert len(images)==260
def overlap(a,b):
    x,y,X,Y=a
    u,v,U,V=b
    area=max(0,min(X,U)-max(x,u))*max(0,min(Y,V)-max(y,v))
    return area/((X-x)*(Y-y)+(U-u)*(V-v)-area)
def score(model):
    rows=defaultdict(lambda:[0]*6)
    for r in YOLO(model).predict([str(p) for p in images],stream=True,conf=.30,iou=.45,imgsz=224,rect=False,batch=10,verbose=False,device='cpu'):
        labels=(root/'shopb1500/labels/hold'/Path(r.path).with_suffix('.txt').name).read_text()
        gt=[]
        for line in labels.splitlines():
            cls,x,y,w,h=map(float,line.split())
            if cls==0:gt.append([x-w/2,y-h/2,x+w/2,y+h/2])
        boxes=r.boxes.xyxy.cpu().numpy()
        pred=[(box/[320,240,320,240]).tolist() for box,c in zip(boxes,r.boxes.cls.tolist()) if c==0]
        n=len(gt)
        row=rows[str(n) if n<4 else '4+']
        hit=0
        for box in pred:
            pairs=[overlap(box,g) for g in gt]
            if pairs and max(pairs)>=.5:
                gt.pop(pairs.index(max(pairs)))
                hit+=1
        for i,v in enumerate([1,len(pred)==n,hit==n==len(pred),n,hit,len(pred)]):row[i]+=v
    return dict(sorted(rows.items()))
if __name__=='__main__':
    results={}
    for name in ['mixed2','shopb1500','refine']:
        model=Path('runs/mixed2/weights/best.pt') if name=='mixed2' else root/name/'fit/weights/best.pt'
        results[name]=score(model)
        print(name,results[name],flush=True)
        (root/'scores.json').write_text(json.dumps(results,indent=2))
