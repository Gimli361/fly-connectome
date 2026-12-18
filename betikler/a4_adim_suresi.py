# Aşama 4: Beyin.adim (5 ms ağ zamanı) duvar saati süresi — numpy ve cython hedefleri
# Çalıştır: ~/nokanat-venv/bin/python betikler/a4_adim_suresi.py
import sys, time
from pathlib import Path
import numpy as np

KOK = Path(__file__).resolve().parents[1]; sys.path.insert(0, str(KOK))
from brian2 import prefs
from nokanat import Beyin


def olc(hedef, n=200):
    prefs.codegen.target = hedef
    t0 = time.perf_counter(); b = Beyin(tohum=1); t_kur = time.perf_counter() - t0
    # soldan 60°, 10 m/s yaklaşma (karar çıkana kadar gerçekçi yük)
    D0 = 0.1/np.tan(np.radians(1.0)); sure = []
    for i in range(n):
        uz = max(D0 - 10*0.005*i, 0.3)
        th = np.degrees(2*np.arcsin(0.1/uz))
        t = time.perf_counter(); b.adim(th, az=60, el=0); sure.append(time.perf_counter() - t)
    s = np.array(sure[5:])*1000
    return dict(hedef=hedef, kurulum_s=t_kur, ort_ms=s.mean(), medyan_ms=np.median(s), p95_ms=np.percentile(s, 95),
                gercek_zaman_orani=5/np.median(s), komut=b.komut)


if __name__ == '__main__':
    for h in sys.argv[1:] or ['numpy', 'cython']:
        r = olc(h); print({k: round(v, 3) if isinstance(v, float) else v for k, v in r.items()})
