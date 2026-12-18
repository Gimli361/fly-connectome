# Kamera girişiyle: (A) çarpışma rotası, (B) ıskalayan cisim, (C) uzaklaşan cisim → sonuc_kamera_<parca>.csv
import sys, os, pandas as pd
from drone_kacis import deneme
parca, toplam = int(sys.argv[1]), int(sys.argv[2]); GEN = len(sys.argv) > 3; EK = '_genisleme' if GEN else ''
izgara = [dict(senaryo='A_carpisma', k=12, hiz=v, phi=f) for v in [5, 10] for f in [-60, 0, 60]]
izgara += [dict(senaryo='B_iskalama', k=k, hiz=10, phi=f, kacirma=m) for k in [6, 12] for f in [0, 60] for m in [0.5, 1.0, 2.0]]
izgara += [dict(senaryo='C_uzaklasan', k=k, hiz=5, phi=f, uzaklas=True) for k in [6, 12] for f in [0, 60]]
izgara = izgara[parca::toplam]
f = f'sonuc_kamera{EK}_{parca}.csv'; satir = pd.read_csv(f).to_dict('records') if os.path.exists(f) else []
for g in izgara[len(satir):]:
    sen = g.pop('senaryo'); r = deneme(algilama='kamera', genisleme=GEN, **g); r['senaryo'] = sen; satir.append(r)
    print(sen, r['k'], r['hiz'], r['phi'], r['kacirma'], r['komut'], r['carpti'], flush=True)
    pd.DataFrame(satir).to_csv(f, index=False)
