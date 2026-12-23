from run import run
from multiprocessing import Pool
cases=[('N',18),('N1',18,58),('N2',18,62),('N3',18,60,.38),('N4',18,60,.42),('N5',18,60,.4,1),('N6',18,60,.4,-1),('N7',20)]
import random
rng=random.Random(930)
for j in range(20):cases.append(('N'+str(j+8),18+rng.uniform(-1,1),60+rng.uniform(-4,4),.4+rng.uniform(-.035,.035),rng.uniform(-1,1)))
if __name__=='__main__':
 with Pool(4) as p:p.starmap(run,cases)


