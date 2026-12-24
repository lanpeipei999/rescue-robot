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
samples=sorted((root/'refine/images/hold').glob('*.png'))
assert len(samples)==260
groups={}
for p in samples:
    frame=cv2.imdecode(np.frombuffer(p.read_bytes(),np.uint8),1)
    inp=np.full((224,224,3),114,np.uint8)
    inp[28:196]=cv2.resize(frame,(224,168))[:,:,::-1]
    heads=session.run(None,{'rgb':np.ascontiguousarray(inp.transpose(2,0,1)[None],dtype=np.float32)/255})
    pred=sum(box[0]==0 and box[1]>=.30 for box in decode(heads))
    actual=sum(row.startswith('0 ') for row in (root/'refine/labels/hold'/p.with_suffix('.txt').name).read_text().splitlines())
    g=groups.setdefault(str(actual) if actual<=3 else '4+',dict(images=0,correct=0,single=0,multi=0,empty=0))
    g['images']+=1
    g['correct']+=int(pred==actual)
    g['empty' if pred==0 else 'single' if pred==1 else 'multi']+=1
print(groups)
(root/'onnx_counts.json').write_text(json.dumps(groups,indent=2))
