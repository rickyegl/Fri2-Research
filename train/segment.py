"""Train instance segmentation from a conventional YOLO segmentation directory."""
import argparse
import json
from pathlib import Path
import shutil
from homebot.grasp import FAMILY

def spec(root):
    root=Path(root).resolve()
    labels=(root/'names.txt').read_text().splitlines()
    if not labels or any(not name or name!=name.strip() for name in labels) or len(set(labels))!=len(labels):
        raise ValueError('invalid class map')
    import hashlib
    seen={}
    for split in ('train','val','test'):
        files=list((root/'images'/split).glob('*'))
        if not files: raise ValueError('missing '+split)
        for file in files:
            key=hashlib.sha256(file.read_bytes()).hexdigest()
            if seen.setdefault(key,split)!=split:
                raise ValueError('duplicate image across splits')
            lines=(root/'labels'/split/(file.stem+'.txt')).read_text().splitlines()
            for row in lines:
                k,*values=row.split()
                if not (0<=int(k)<len(labels) and len(values)>=6 and len(values)%2==0 and
                        all(0<=float(x)<=1 for x in values)):
                    raise ValueError('invalid polygon for '+file.name)
    return dict(path=str(root),names=labels,train='images/train',val='images/val',test='images/test')

def run(root,out,epochs):
    import yaml
    from ultralytics import YOLO
    data=spec(root)
    out=Path(out).resolve()
    out.mkdir(exist_ok=True,parents=True)
    cfg=out/'data.yaml'
    cfg.write_text(yaml.safe_dump(data))
    model=YOLO('yolo11n-seg.pt')
    model.train(data=str(cfg),epochs=epochs,device=0,batch=16,imgsz=512,
                seed=72,workers=2,project=str(out.parent/'runs'),name='seg')
    best=out/'best.pt'
    shutil.copyfile(model.trainer.best,best)
    m=YOLO(best)
    r=m.val(data=str(cfg),split='test',device=0,imgsz=512)
    report={'mask_map50_95':float(r.seg.map),'mask_map50':float(r.seg.map50),
            'missing_labels':sorted(set(FAMILY)-set(data['names']))}
    (out/'segment.json').write_text(json.dumps(report,indent=2))
    m.export(format='onnx',imgsz=512,batch=1,opset=13,dynamic=False,simplify=False)
    return report
if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('data')
    p.add_argument('--epochs',type=int,default=80)
    p.add_argument('--out',default='artifacts')
    args=p.parse_args()
    print(run(args.data,args.out,args.epochs))
