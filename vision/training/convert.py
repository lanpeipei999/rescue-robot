import os,sys,tempfile,shutil,random
from pathlib import Path as P
import numpy as np,cv2
d=tempfile.mkdtemp()
shutil.copytree('compiler',d,dirs_exist_ok=True)
os.environ.update(DOTNET_ROLL_FORWARD='Major',NNCASE_PLUGIN_PATH=d+'/nncase/modules/kpu')
sys.path[:0]=[d,'deps']
import nncase as n
opts=n.CompileOptions();opts.target='k230';opts.preprocess=True;opts.input_range=[0,255];opts.input_shape=[1,3,224,224];opts.input_type='uint8';opts.input_layout='NCHW';opts.output_layout='NCHW';opts.mean=[0,0,0];opts.std=[255,255,255];opts.dump_dir=d+'/dump'
c=n.Compiler(opts)
c.import_onnx(P('rescue.onnx').read_bytes(),n.ImportOptions())
q=n.PTQTensorOptions();q.samples_count=16
def sample(p):
 a=cv2.imdecode(np.frombuffer(p.read_bytes(),np.uint8),1)
 b=np.full((224,224,3),114,np.uint8);b[28:196]=cv2.resize(a,(224,168))[:,:,::-1]
 return np.ascontiguousarray(b.transpose(2,0,1)[None])
q.set_tensor_data([[sample(p) for p in random.Random(42).sample(sorted(P('data/images/train').glob('*.png')),16)]])
c.use_ptq(q);c.compile();P('rescue.kmodel').write_bytes(c.gencode_tobytes())
print('done')

