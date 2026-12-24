import sys,os,math
from pathlib import Path as P
sys.path.insert(0,'deps')
import numpy as np,cv2,onnxruntime as rt
cv2.setNumThreads(1)
o=rt.SessionOptions();o.intra_op_num_threads=2;o.inter_op_num_threads=1
session=rt.InferenceSession(os.getenv('SHOPB_ONNX','../../vision/k230/shopb/shopb.onnx'),o,providers=['CPUExecutionProvider'])
def detect(rgb,conf=.24):
 b=np.full((224,224,3),114,np.uint8);b[28:196]=cv2.resize(rgb,(224,168))
 heads=session.run(None,{'rgb':np.ascontiguousarray(b.transpose(2,0,1)[None],dtype=np.float32)/255})
 boxes=[]
 for t,h in zip((8,16,32),heads):
  h=h[0];sc=1/(1+np.exp(-np.clip(h[64:],-40,40)))
  for y,x in zip(*np.where(sc.max(0)>conf)):
   cls=int(sc[:,y,x].argmax());prob=float(sc[cls,y,x])
   v=h[:64,y,x].reshape(4,16);v=np.exp(v-v.max(1,keepdims=True));l,u,r,d=(v@np.arange(16))/v.sum(1)
   x0,y0,x1,y1=np.rint([(x+.5-l)*t/.35,((y+.5-u)*t-28)/.35,(x+.5+r)*t/.35,((y+.5+d)*t-28)/.35]).astype(int)
   x0,y0,x1,y1=max(0,x0),max(0,y0),min(640,x1),min(480,y1)
   if x1-x0>=8 and y1-y0>=8:boxes.append((cls,prob,int(x0),int(y0),int(x1),int(y1)))
 keep=[]
 for b in sorted(boxes,key=lambda z:-z[1]):
  if all(iou(b,m)<.42 for m in keep):keep.append(b)
 return keep
def iou(a,b):
 _,_,x,y,X,Y=a;_,_,u,v,U,V=b
 i=max(0,min(X,U)-max(x,u))*max(0,min(Y,V)-max(y,v))
 return i/max(1,(X-x)*(Y-y)+(U-u)*(V-v)-i)
def annotate(rgb,boxes):
 out=rgb.copy()
 for c,p,x,y,X,Y in boxes:
  color=[(84,250,79),(255,158,49),(28,233,255),(255,218,131)][c]
  cv2.rectangle(out,(x,y),(X,Y),color,2);cv2.putText(out,'GOCT'[c]+' %.2f'%p,(x,max(y-3,15)),0,.49,color,1,cv2.LINE_AA)
 return out
if __name__=='__main__':
 from PIL import Image
 for f in sorted(P('../../vision/training/data/images/test').glob('*'))+[P('../../vision/samples/overhead_green_001/04_opening_4x2_array.jpg'),P('../results/A.png'),P('../../vision/training/data/images/train/374_0000.png')]:
  im=np.array(Image.open(f).convert('RGB').resize((640,480)));bb=detect(im)
  print(f.stem,[(b[0],round(b[1],2)) for b in bb]);Image.fromarray(annotate(im,bb)).save(f.stem+'.png')

