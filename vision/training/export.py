import sys,os,torch,cv2,numpy as np
sys.path.insert(0,'deps')
from ultralytics import YOLO
import onnx,onnxruntime as rt
torch.set_num_threads(3)
net=YOLO('runs/mixed2/weights/best.pt').model.float().eval()
net.fuse()
def head(x):
 return tuple(torch.cat((h.cv2[i](z),h.cv3[i](z)),1) for i,z in enumerate(x))
h=net.model[-1];h.forward=head
x=torch.rand(1,3,224,224)
torch.onnx.export(net,x,'rescue.onnx',opset_version=12,dynamo=False,input_names=['rgb'],output_names=['s8','s16','s32'])
a=onnx.load('rescue.onnx');onnx.checker.check_model(a)
sess=rt.InferenceSession('rescue.onnx',providers=['CPUExecutionProvider'])
with torch.no_grad():print([np.abs(t.numpy()-u).max() for t,u in zip(net(x),sess.run(None,{'rgb':x.numpy()}))])
