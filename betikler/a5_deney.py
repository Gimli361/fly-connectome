# Aşama 5 deneyleri — tek çalıştırıcı. Tamamlanan denemeler atlanır, her denemeden sonra CSV'ye yazılır.
# Önce (WSL): bash betikler/px4_baslat.sh
# Çalıştır:   ~/nokanat-venv/bin/python betikler/a5_deney.py a [N]    (a | b | f; N: bu çalıştırmada en fazla N deneme)
#   a: k taraması (1, 3, 6, 12) × (5, 10, 20 m/s) × (−60°, 0°, +60°), geometrik algılama
#   b: gerçek ağ ve karıştırılmış ağlar (her biri 3 tohum), kamera algılaması
#   f: gerçek ağ, 5 Poisson tohumu, kamera algılaması
import sys, time
from pathlib import Path
import numpy as np, pandas as pd

KOK = Path(__file__).resolve().parents[1]; sys.path.insert(0, str(KOK))
from nokanat.gz_arayuz import Gazebo
from nokanat.px4_mavlink import PX4Mavlink, CEVIK, VARSAYILAN
from nokanat.kapali_dongu import deneme
from nokanat.karisik import ag

STANDART = dict(kacis='dik+yukari', ivme_ff=12.0)            # Aşama 4 sonucu: çevik PX4 + birleşik kaçış
SENARYO_B = ([dict(senaryo='çarpışma', hiz=v, phi=f) for v in [5, 10] for f in [-60, 0, 60]] +
             [dict(senaryo='uzaklaşan', hiz=5, phi=f, uzaklas=True) for f in [0, 60]])

DENEYLER = {
    'a': dict(dosya='a5a_k_taramasi.csv', algilama='geometri',
              izgara=[dict(k=k, hiz=v, phi=f) for k in [1, 3, 6, 12] for v in [5, 10, 20] for f in [-60, 0, 60]]),
    'b': dict(dosya='a5b_karisik_ag.csv', algilama='kamera',
              izgara=[dict(kosul=c, ag_tohum=t, **s) for c, t in [('Gerçek', 0)] + [(c, t) for c in ['Tümü karışık', 'DN girişleri karışık'] for t in [1, 2, 3]]
                      for s in SENARYO_B]),
    'f': dict(dosya='a5f_coklu_tohum.csv', algilama='kamera',
              izgara=[dict(tohum=t, **s) for t in [1, 2, 3, 4, 5] for s in SENARYO_B]),
}
ANAHTAR = ['k', 'hiz', 'phi', 'kosul', 'ag_tohum', 'tohum', 'uzaklas', 'senaryo']


def anahtar(p):
    return '|'.join(f'{a}={p.get(a, "")}' for a in ANAHTAR)


def eve_don(g, px4, ev, yaw, zaman_asimi=120):
    """Serbest akan simülasyonda başlangıç hover noktasına dön (konum setpoint'i)."""
    g.duraklat(False); t0 = time.monotonic()
    while time.monotonic() - t0 < zaman_asimi:
        px4.oku(); px4.kalp(); px4.konum_sp(ev, yaw)
        if np.linalg.norm(px4.konum - ev) < 0.15: return
        time.sleep(0.05)
    raise TimeoutError('başlangıç noktasına dönülemedi')


def main(ad, en_fazla=None):
    D = DENEYLER[ad]; yol = KOK/'sonuclar'/D['dosya']
    satirlar = pd.read_csv(yol).to_dict('records') if yol.exists() else []
    bitti = {r['anahtar'] for r in satirlar}
    kalan = [p for p in D['izgara'] if anahtar(p) not in bitti]
    if en_fazla: kalan = kalan[:en_fazla]                         # Gazebo bellek sızıntısı: parti parti çalıştır
    print(f'deney {ad}: {len(D["izgara"])} deneme, {len(bitti)} tamam, {len(kalan)} kaldı')
    if not kalan: return

    g = Gazebo(); g.bekle(lambda: g.drone() is not None and g.saat is not None, 30); g.duraklat(False)
    px4 = PX4Mavlink(); px4.baglan(); ev = px4.kalk(2.0); yaw = px4.yaw
    px4.parametre_ayarla(CEVIK)
    try:
        for i, p in enumerate(kalan):
            key = anahtar(p)
            p = dict(p); sn = p.pop('senaryo', None); kosul = p.pop('kosul', None); at = p.pop('ag_tohum', None)
            px4.oku()
            if px4.konum[2] > -1.0:                                   # yere indiyse yeniden kalk
                print('drone alçakta, yeniden kalkış'); ev = px4.kalk(2.0)
            eve_don(g, px4, ev, yaw)
            ek = dict(STANDART); ek.update(algilama=D['algilama'], k=p.pop('k', 12))
            if kosul is not None: ek['bag'] = ag(kosul, at)
            kayit = KOK/'kayit'/f'a5{ad}'/(key.replace('|', '_').replace('=', '').replace(' ', '') + '.csv')
            t0 = time.monotonic()
            r = deneme(g, px4, kayit_yolu=kayit, **ek, **p)
            r.update(anahtar=key, senaryo=sn, kosul=kosul, ag_tohum=at, sure_toplam_s=round(time.monotonic() - t0, 1))
            satirlar.append(r); pd.DataFrame(satirlar).to_csv(yol, index=False)
            print(f"[{i + 1}/{len(kalan)}] {key}: {r['komut']}  kalan {r['kalan_ms'] if r['kalan_ms'] is None else round(r['kalan_ms'])} ms  "
                  f"{'ÇARPIŞMA' if r['carpti'] else 'kaçtı/geçti'}  en yakın {r['en_yakin_m']:.2f} m  ({r['sure_toplam_s']} s)", flush=True)
    finally:
        try: px4.parametre_ayarla(VARSAYILAN)
        except Exception as e: print('uyarı: parametreler geri alınamadı:', e)
        g.duraklat(False); px4.inis(); time.sleep(1); px4.kapat()


if __name__ == '__main__':
    main(sys.argv[1] if len(sys.argv) > 1 else 'a', int(sys.argv[2]) if len(sys.argv) > 2 else None)
