from pathlib import Path as P
import json,csv
out=P('../../simulation/results')
for f in sorted(out.glob('N*.json')):
 r=json.load(open(f));z=r['audit'];a=[j for j in z if j[0]=='EXTRACT'];b=[j for j in z if j[0]=='TURN_HOME'];print(f.stem,r['final'],r['danger'],a[:1],b[-1:],r['delivery'],list(dict.fromkeys(t[1] for t in list(csv.reader(open(out/('闭环'+f.stem+'.csv'),encoding='utf-8-sig')))[1:]))[-5:])
