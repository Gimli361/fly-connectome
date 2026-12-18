# Genişleme eşiği ayarı: kritik senaryolarda (yan 10 m/s çarpışma, uzaklaşan, 2 m ıskalama)
import sys, os, pandas as pd
from drone_kacis import deneme
parca, toplam = int(sys.argv[1]), int(sys.argv[2])
ayarlar = [(10, 0.0), (3, 0.0), (3, 0.02), (0, 0.02)]
sen = [dict(senaryo='A', hiz=10, phi=f) for f in [-60, 60]] + [dict(senaryo='C', hiz=5, phi=f, uzaklas=True) for f in [0, 60]] \
    + [dict(senaryo='B2m', hiz=10, phi=f, kacirma=2.0) for f in [0, 60]]
izgara = [(a, s) for a in ayarlar for s in sen][parca::toplam]
f = f'ayar_{parca}.csv'; satir = pd.read_csv(f).to_dict('records') if os.path.exists(f) else []
for (e, tau), g in izgara[len(satir):]:
    g = dict(g); sn = g.pop('senaryo')
    r = deneme(k=12, algilama='kamera', genisleme=True, esik_gen=e, tau_thd=tau, **g); r['senaryo'] = sn; satir.append(r)
    print(e, tau, sn, r['phi'], r['komut'], r['kalan_ms'], r['carpti'], flush=True); pd.DataFrame(satir).to_csv(f, index=False)
