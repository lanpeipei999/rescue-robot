"""R02N CanMV adapter. Input planar RGB uint8, 640x480. No board I/O on import."""
import math
from decision import evidence
def area_iou(a,b):
    x=max(a[2],b[2]); y=max(a[3],b[3])
    w=max(0,min(a[4],b[4])-x); h=max(0,min(a[5],b[5])-y)
    return w*h/max(1,(a[4]-a[2])*(a[5]-a[3])+(b[4]-b[2])*(b[5]-b[3])-w*h)
def decode(heads,confidence=.24):
    result=[]
    threshold=math.log(confidence/(1-confidence))
    for a in heads:
        n=a.shape[-1]
        if n not in (7,14,28) or tuple(a.shape)!=(1,68,n,n):
            raise ValueError('unexpected KPU output layout')
        stride=224//n
        for y in range(n):
            for x in range(n):
                c=max(range(4),key=lambda j:a[0,64+j,y,x])
                p=float(a[0,64+c,y,x])
                if p<threshold:continue
                dist=[]
                for side in range(4):
                    logits=[float(a[0,16*side+i,y,x]) for i in range(16)]
                    v=max(logits)
                    w=[math.exp(i-v) for i in logits]
                    dist.append(sum(i*w[i] for i in range(16))/sum(w))
                l,t,r,b=dist
                x0=max(0,round((x+.5-l)*stride/.35))
                y0=max(0,round(((y+.5-t)*stride-28)/.35))
                x1=min(640,round((x+.5+r)*stride/.35))
                y1=min(480,round(((y+.5+b)*stride-28)/.35))
                if x1-x0>=8 and y1-y0>=8:
                    result.append((c,1/(1+math.exp(-p)),x0,y0,x1,y1))
    out=[]
    for box in sorted(result,key=lambda x:-x[1]):
        if all(area_iou(box,k)<.42 for k in out):out.append(box)
    return out
class Detector:
    def __init__(self,path):
        import nncase_runtime as nn
        import ulab.numpy as np
        self.nn=nn
        self.kpu=nn.kpu()
        self.kpu.load_kmodel(path)
        self.ai=nn.ai2d()
        self.ai.set_dtype(nn.ai2d_format.NCHW_FMT,nn.ai2d_format.NCHW_FMT,np.uint8,np.uint8)
        self.ai.set_pad_param(True,[0,0,0,0,28,28,0,0],0,[114,114,114])
        self.ai.set_resize_param(True,nn.interp_method.tf_bilinear,nn.interp_mode.half_pixel)
        self.builder=self.ai.build([1,3,480,640],[1,3,224,224])
        self.input=nn.from_numpy(np.zeros((1,3,224,224),dtype=np.uint8))
    def boxes(self,planar):
        inp=self.nn.from_numpy(planar)
        self.builder.run(inp,self.input)
        self.kpu.set_input_tensor(0,self.input)
        self.kpu.run()
        outputs=[self.kpu.get_output_tensor(i) for i in range(3)]
        return decode([z.to_numpy() for z in outputs])
    def observe(self,planar):
        return evidence(self.boxes(planar))
