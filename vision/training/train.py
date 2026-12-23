from pathlib import Path as P
import os,shutil,csv
os.environ.update(YOLO_OFFLINE='true',OMP_NUM_THREADS='5',MKL_NUM_THREADS='5')
from PIL import Image
from ultralytics import YOLO
import torch
torch.set_num_threads(5)
root=P('data').resolve()
P('field.yaml').write_text('path: '+root.as_posix()+'\ntrain: images/train\nval: images/val\ntest: images/test\nnames: [green, orange, cyan, tetra]\n')
if __name__=='__main__':
 from ultralytics.engine.trainer import BaseTrainer
 BaseTrainer.read_results_csv=lambda self: {k:[float(r[k]) for r in list(csv.DictReader(open(self.csv)))] for k in next(csv.reader(open(self.csv)))}
 model=YOLO(str(P.home()/'yolov8n.pt'))
 model.train(data='field.yaml',epochs=16,imgsz=224,batch=12,workers=0,device='cpu',freeze=10,optimizer='AdamW',lr0=.002,project=str(P('runs').resolve()),name='local',exist_ok=True,plots=False,amp=False,cache='ram',mosaic=.35,close_mosaic=4,hsv_h=.006,hsv_s=.25,hsv_v=.28,scale=.3,seed=17,verbose=False)


