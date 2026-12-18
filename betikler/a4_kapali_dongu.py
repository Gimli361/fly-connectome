# Aşama 4 kabul: k = 12, 10 m/s, soldan 60° → "SAĞA KAÇ", karar anı pybullet'ten (≈308 ms kala) en fazla ±50 ms farklı.
# Önce (WSL): bash betikler/px4_baslat.sh
# Çalıştır:   ~/nokanat-venv/bin/python betikler/a4_kapali_dongu.py [algilama:profil:kacis:ivme_ff ...]
#   algilama: geometri | kamera     profil: varsayilan | cevik     kacis: yan | dik     ivme_ff: m/s² (0 = yok)
#   isteğe bağlı 5. alan: tehdit hızı m/s (varsayılan 10)
#   örnek:    geometri:cevik:dik:12 kamera:cevik:dik:12
import sys, time
from pathlib import Path
import pandas as pd

KOK = Path(__file__).resolve().parents[1]; sys.path.insert(0, str(KOK))
from nokanat.gz_arayuz import Gazebo
from nokanat.px4_mavlink import PX4Mavlink, CEVIK, VARSAYILAN
from nokanat.kapali_dongu import deneme

PYBULLET_KALAN_MS = 307.9   # drone/sonuc_karisik_ag.csv, gerçek ağ, soldan 60°, 10 m/s, k=12
PYBULLET_KALAN_MS_5 = 710.8  # drone/sonuc_karisik_ag.csv, gerçek ağ, soldan 60°, 5 m/s, k=12
PROFIL = {'varsayilan': VARSAYILAN, 'cevik': CEVIK}


def main(ayarlar):
    g = Gazebo(); g.bekle(lambda: g.drone() is not None and g.saat is not None, 30)
    g.duraklat(False)
    px4 = PX4Mavlink(); print('PX4 bağlanıyor...'); px4.baglan(); print('bağlandı')
    hedef = px4.kalk(2.0); print(f'kalktı: {-px4.konum[2]:.2f} m'); px4.bekle_konumda(hedef, 3.0)
    sonuc = []
    try:
        for a in ayarlar:
            p = a.split(':'); alg, profil, kacis, ff = p[:4]; ff = float(ff); hiz = float(p[4]) if len(p) > 4 else 10.0
            px4.parametre_ayarla(PROFIL[profil])
            px4.bekle_konumda(px4.konum, 2.0)                      # yeni ayarlarla otursun
            ad = f'a4_sol60_v{hiz:g}_k12_{alg}_{profil}_{kacis}_ff{ff:g}'
            print(f'\n--- {ad} ---')
            r = deneme(g, px4, phi=60, hiz=hiz, k=12, algilama=alg, tohum=1, kacis=kacis, ivme_ff=ff,
                       kayit_yolu=KOK/'kayit'/f'{ad}.csv')
            r.update(deneme=ad, profil=profil); sonuc.append(r)
            ref = PYBULLET_KALAN_MS if hiz == 10 else PYBULLET_KALAN_MS_5
            fark = None if r['kalan_ms'] is None else r['kalan_ms'] - ref
            print(f"karar: {r['komut']}  kalan = {r['kalan_ms'] or 0:.1f} ms (fark {fark if fark is None else round(fark, 1)} ms)  "
                  f"→ {'ÇARPIŞMA' if r['carpti'] else 'KAÇTI'}  en yakın {r['en_yakin_m']:.2f} m  "
                  f"(ön besleme {r['ff_sure_ms'] if r['ff_sure_ms'] is None else round(r['ff_sure_ms'])} ms)")
            ok = r['komut'] == 'SAG' and fark is not None and abs(fark) <= 50 and not r['carpti']
            print('KABUL (karar + zaman + kaçış):', 'GEÇTİ' if ok else 'KALDI')
            px4.bekle_konumda(px4.konum, 2.0)
    finally:
        try: px4.parametre_ayarla(VARSAYILAN); print('PX4 parametreleri varsayılana döndü')
        except Exception as e: print('uyarı: parametreler geri alınamadı:', e)
        if sonuc:
            yol = KOK/'sonuclar'/'a4_kapali_dongu.csv'; d = pd.DataFrame(sonuc)
            if yol.exists(): d = pd.concat([pd.read_csv(yol), d])
            d.to_csv(yol, index=False); print(f'\n→ {yol.relative_to(KOK)}')
        g.duraklat(False); px4.inis(); print('iniş komutu verildi'); time.sleep(1); px4.kapat()


if __name__ == '__main__':
    main(sys.argv[1:] or ['geometri:varsayilan:dik:0', 'geometri:cevik:yan:12', 'geometri:cevik:dik:12'])
