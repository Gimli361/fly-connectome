# k × hız × yön taraması → sonuc_tarama_<parca>.csv
import sys, itertools, pandas as pd
from drone_kacis import deneme
parca, toplam = int(sys.argv[1]), int(sys.argv[2])
izgara = list(itertools.product([1, 3, 6, 12], [5, 10, 20], [-60, 0, 60]))[parca::toplam]
import os
f = f'sonuc_tarama_{parca}.csv'
satir = pd.read_csv(f).to_dict('records') if os.path.exists(f) else []
yapildi = {(r['k'], r['hiz'], r['phi']) for r in satir}
for k, v, phi in izgara:
    if (k, v, phi) in yapildi: continue
    satir.append(deneme(phi=phi, hiz=v, k=k)); print(satir[-1], flush=True)
    pd.DataFrame(satir).to_csv(f'sonuc_tarama_{parca}.csv', index=False)
