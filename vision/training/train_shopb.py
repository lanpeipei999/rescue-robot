from train import YOLO,P,torch,csv
from ultralytics.engine.trainer import BaseTrainer
import json,hashlib,shutil,sys
def run():
    BaseTrainer.read_results_csv=lambda self: {k:[float(r[k]) for r in list(csv.DictReader(open(self.csv)))] for k in next(csv.reader(open(self.csv)))}
    turn='--turn' in sys.argv
    refine='--refine' in sys.argv
    out=P('runs/local/turn' if turn else 'runs/local/refine' if refine else 'runs/local/shopb1500').resolve()
    out.mkdir(exist_ok=True,parents=True)
    sets=[]
    for split in ['train','val','test']:
        files=list(P('data/images',split).glob('*.*'))
        ids={hashlib.sha256(p.read_bytes()).digest() for p in files}
        assert not any(ids & prev for prev in sets)
        sets.append(ids)
        print(split,len(files),len(ids),flush=True)
    old='runs/mixed2/weights/best.pt'
    base=out.parent/'blender'
    train=sorted(P('data/images/train').resolve().glob('*.*'))
    for split in ['train','hold']:
        for sub in ['images','labels']:
            (out/sub/split).mkdir(exist_ok=True,parents=True)
    # Exclude the legacy close series from the turn run. New post-turn
    # samples use separate rows for the third cube, with a holdout per group.
    ids=list(range(1200))+list(range(2000,3440)) if turn else range(1500)
    for j in ids:
        if j<1200 and j%6==4: continue  # superseded by the close series
        name=f'shop{j:04d}'
        split='hold' if (j//(4 if j>=2000 else 6))%5==4 else 'train'
        src=base/'rgb'/(name+'.png')
        dst=out/'images'/split/src.name
        if not dst.exists():shutil.copyfile(src,dst)
        labels=(base/'mask'/(name+'.txt')).read_text().splitlines()
        valid=[l for l in labels if float(l.split()[3])*320>=4 and float(l.split()[4])*240>=4]
        (out/'labels'/split/(name+'.txt')).write_text(chr(10).join(valid))
        if split=='train':train.append(dst)
    extra=[p for p in train if p.name.startswith('real')]*4
    if refine or turn:
        replay=sorted(P('data/images/train').resolve().glob('*.*'))
        extra += replay*2 + [p for p in replay if sum(r.startswith('0 ') for r in (P('data/labels/train')/(p.stem+'.txt')).read_text().splitlines())>=3]*3
    (out/'dense.txt').write_text('\n'.join(str(p) for p in train+extra))
    (out/'dense.yaml').write_text(P('field.yaml').read_text().replace('images/train',(out/'dense.txt').as_posix()))
    print('training',len(train)+len(extra),flush=True)
    YOLO(str(out.parent/'shopb1500/fit/weights/best.pt') if refine else old).train(data=str(out/'dense.yaml'),epochs=5 if turn else 4 if refine else 5,imgsz=224,batch=12,workers=0,device='cpu',freeze=10,optimizer='AdamW',lr0=.00022 if turn else .00013 if refine else .00028,project=str(out),name='fit',exist_ok=True,plots=False,amp=False,cache='ram',mosaic=.05,close_mosaic=2,hsv_h=.005,hsv_s=.2,hsv_v=.32,scale=.25,seed=17,verbose=False)
    metrics={}
    for tag,path in [('old',old),('candidate',out/'fit/weights/best.pt')]:
        for split in ['val','test']:
            r=YOLO(path).val(data='field.yaml',split=split,imgsz=224,batch=8,workers=0,device='cpu',plots=False,project=str(out),name=tag+split,exist_ok=True)
            metrics[tag+'_'+split]=dict(map50=r.box.map50,map5095=r.box.map,per_class={int(c):list(map(float,r.box.class_result(i))) for i,c in enumerate(r.box.ap_class_index)})
            (out/'metrics.json').write_text(json.dumps(metrics,indent=2))
if __name__=='__main__': run()
