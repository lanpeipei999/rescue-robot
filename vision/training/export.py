import sys,os,torch,cv2,numpy as np
sys.path.insert(0,'deps')
from ultralytics import YOLO
import onnx,onnxruntime as rt
torch.set_num_threads(3)
weights=sys.argv[1] if len(sys.argv)>1 else 'runs/mixed2/weights/best.pt'
dst=sys.argv[2] if len(sys.argv)>2 else 'rescue.onnx'
net=YOLO(weights).model.float().eval()
net.fuse()
def head(x):
 return tuple(torch.cat((h.cv2[i](z),h.cv3[i](z)),1) for i,z in enumerate(x))
h=net.model[-1];h.forward=head
x=torch.rand(1,3,224,224)
torch.onnx.export(net,x,dst,opset_version=12,dynamo=False,input_names=['rgb'],output_names=['s8','s16','s32'])
a=onnx.load(dst);onnx.checker.check_model(a)
sess=rt.InferenceSession(dst,providers=['CPUExecutionProvider'])
with torch.no_grad():print([np.abs(t.numpy()-u).max() for t,u in zip(net(x),sess.run(None,{'rgb':x.numpy()}))])
