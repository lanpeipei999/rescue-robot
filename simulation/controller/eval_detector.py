import sys
sys.path.insert(0,'../../vision/k230')
from vision import *
from k230_detector import decode
from PIL import Image
from decision import evidence
import csv
results=[]
for group in ['test','val']:
 tp=fp=fn=0
 for file in sorted(P('../../vision/training/data/images',group).glob('*.png')):
  rgb=np.array(Image.open(file).convert('RGB'))
  b=np.full((224,224,3),114,np.uint8);b[28:196]=cv2.resize(rgb,(224,168))
  heads=session.run(None,{'rgb':np.ascontiguousarray(b.transpose(2,0,1)[None],dtype=np.float32)/255})
  out=decode(heads);ref=detect(rgb)
  assert len(out)==len(ref) and all(a[0]==z[0] and iou(a,z)>.95 for a,z in zip(out,ref)),file
  truth=[]
  for row in P('../../vision/training/data/labels',group,file.stem+'.txt').read_text().splitlines():
   c,x,y,w,h=map(float,row.split());truth.append((int(c),1,(x-w/2)*640,(y-h/2)*480,(x+w/2)*640,(y+h/2)*480))
  for pred in out:
   v=[iou(pred,t) if pred[0]==t[0] else 0 for t in truth]
   if v and max(v)>=.5:tp+=1;truth.pop(v.index(max(v)))
   else:fp+=1
  fn+=len(truth)
 print(group,tp,fp,fn)
assert evidence([])==(0,0,0,0,0,0)
assert evidence([(0,.9,220,150,420,340)])[4]==1
assert evidence([(0,.9,230,140,320,240),(2,.87,325,143,410,240)])[4]==65
print('decoder and decision OK')

