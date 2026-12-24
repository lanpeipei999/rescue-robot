"""Evaluate the three raw ONNX heads with the board Python decoder."""
import sys,json
from pathlib import Path
import cv2,numpy as np
sys.path.insert(0,'../../vision/k230')
from k230_detector import decode
import os
os.environ.setdefault('SHOPB_ONNX','../../vision/k230/shopb/shopb.onnx')
from vision import session
root=Path('../../vision/training/runs/local')
samples=sorted((root/'turn/images/hold').glob('*.png'))
samples=[p for p in samples if int(p.stem[4:])>=2000]
assert len(samples)==288
groups={}
def count(p):
    frame=cv2.imdecode(np.frombuffer(p.read_bytes(),np.uint8),1)
    inp=np.full((224,224,3),114,np.uint8)
    inp[28:196]=cv2.resize(frame,(224,168))[:,:,::-1]
    heads=session.run(None,{'rgb':np.ascontiguousarray(inp.transpose(2,0,1)[None],dtype=np.float32)/255})
    return sum(box[0]==0 and box[1]>=.30 for box in decode(heads))


paired = '--relook' in sys.argv
for p in samples:
    pred=count(p)
    placed=int(p.stem[4:])%4
    if paired:
        second=count(root/'relook/rgb'/p.name)
        for key,n in [('relook',second),('max_views',max(pred,second))]:
            g=groups.setdefault(key+str(placed),dict(images=0,correct=0,false_single=0))
            g['images']+=1
            g['correct']+=int(n==placed)
            g['false_single']+=int(placed>1 and n==1)
            if n!=placed: print(key,p.name,placed,n)
    actual=sum(row.startswith('0 ') for row in (root/'turn/labels/hold'/p.with_suffix('.txt').name).read_text().splitlines())
    if (int(p.stem[4:])-2000)%4 > 1 and pred == 1:
        print('false single',p.name)
    for key,n in [('visible',actual),('placed',(int(p.stem[4:])-2000)%4)]:
        g=groups.setdefault(key+str(n),dict(images=0,correct=0,single=0,multi=0,empty=0))
        g['images']+=1
        g['correct']+=int(pred==n)
        g['empty' if pred==0 else 'single' if pred==1 else 'multi']+=1
print(groups)
(root/(Path(os.environ['SHOPB_ONNX']).stem+('_paired.json' if paired else '_turn_counts.json'))).write_text(json.dumps(groups,indent=2))
