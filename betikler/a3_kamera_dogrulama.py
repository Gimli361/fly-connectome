# Aşama 3 kabul: drone dururken tehdit 3 m önde/yanda; kameradan θ ve yön, gerçek değerle karşılaştırılır.
# Ölçüt: 3 m, soldan 60° → |Δθ| ≤ 1°, yön farkı ≤ 3°.
# Önce (WSL): bash betikler/px4_baslat.sh   Sonra: ~/nokanat-venv/bin/python betikler/a3_kamera_dogrulama.py
import sys, time, zlib, struct
from pathlib import Path
import numpy as np, pandas as pd

KOK = Path(__file__).resolve().parents[1]; sys.path.insert(0, str(KOK))
from nokanat.gz_arayuz import Gazebo, KAMERALAR
from nokanat.algilama import kamera_olc, geometrik_olc, yon_farki, GOZ


def png_yaz(yol, img):
    """Küçük PNG yazıcı (ek paket gerekmesin)."""
    h, w, _ = img.shape; ham = b''.join(b'\x00' + img[i].tobytes() for i in range(h))
    def blok(t, d): return struct.pack('>I', len(d)) + t + d + struct.pack('>I', zlib.crc32(t + d) & 0xffffffff)
    Path(yol).write_bytes(b'\x89PNG\r\n\x1a\n' + blok(b'IHDR', struct.pack('>IIBBBBB', w, h, 8, 2, 0, 0, 0))
                          + blok(b'IDAT', zlib.compress(ham, 9)) + blok(b'IEND', b''))


def olc(g, hedef=None, bekle_s=0.10):
    """Tehdidi koy (None = sakla), görüntüler yenilenince geometrik ve kamera ölçümü yap."""
    if hedef is None: g.tehdit_sakla()
    else: g.tehdit_hiz([0, 0, 0]); g.tehdit_konumla(hedef)
    t_koy = g.bekle(lambda: g.saat)
    goruntu = g.bekle(lambda: g.goruntuler(en_erken=t_koy + bekle_s))
    kon, R = g.drone()
    return goruntu, kon, R


def main():
    yontem = sys.argv[1] if len(sys.argv) > 1 else 'kapsama'   # kapsama | esik
    print('yöntem:', yontem)
    g = Gazebo()
    print('Gazebo bekleniyor...'); g.bekle(lambda: g.drone() is not None and g.kare_zamani() is not None, 30)

    # kamera hızı ve gerçek zaman oranı
    s0 = dict(g.kare_sayisi); t0s, t0w = g.saat, time.monotonic(); time.sleep(2.0)
    ds, dw = g.saat - t0s, time.monotonic() - t0w
    hz = {k: (g.kare_sayisi[k] - s0[k])/ds for k in KAMERALAR}
    print(f'gerçek zaman oranı {ds/dw:.2f}, kamera hızı (sim Hz): ' + ', '.join(f'{k} {v:.0f}' for k, v in hz.items()))

    satirlar = []
    # yanlış alarm: tehdit yokken
    goruntu, kon, R = olc(g, None)
    th, az, el, n = kamera_olc(goruntu, yontem)
    print(f'tehdit yok: θ_kam = {th:.2f}°, koyu piksel {n}')
    satirlar.append(dict(phi=np.nan, uzaklik=np.nan, th_ger=0.0, th_kam=th, az_ger=np.nan, az_kam=az, el_ger=np.nan, el_kam=el,
                         d_th=th, d_yon=np.nan, koyu_piksel=n))
    png_yaz(KOK/'sonuclar'/'a3_kameralar_bos.png', np.concatenate([goruntu[k] for k in KAMERALAR], 1))

    for uz in [2.0, 3.0, 5.0]:
        for phi in [-120, -60, -30, 0, 30, 60, 120]:
            a = np.radians(phi); yon = R @ np.array([np.cos(a), np.sin(a), 0.0])
            hedef = kon + R @ GOZ + yon*uz
            goruntu, kon2, R2 = olc(g, hedef)
            tg = g.tehdit()
            thg, azg, elg, uzg = geometrik_olc(kon2, R2, tg)
            thk, azk, elk, n = kamera_olc(goruntu, yontem)
            dyon = yon_farki(azg, elg, azk, elk) if n else np.nan
            satirlar.append(dict(phi=phi, uzaklik=round(uzg, 3), th_ger=thg, th_kam=thk, az_ger=azg, az_kam=azk, el_ger=elg, el_kam=elk,
                                 d_th=thk - thg, d_yon=dyon, koyu_piksel=n))
            print(f'{uz:.0f} m, φ = {phi:+4d}°: θ ger {thg:5.2f}° kam {thk:5.2f}° (Δ {thk - thg:+.2f}), '
                  f'az ger {azg:+7.2f}° kam {azk:+7.2f}°, el ger {elg:+5.2f}° kam {elk:+5.2f}°, yön farkı {dyon:.2f}°, {n} px')
            if uz == 3.0 and phi == 60:
                png_yaz(KOK/'sonuclar'/'a3_kameralar_sol60_3m.png', np.concatenate([goruntu[k] for k in KAMERALAR], 1))
    g.tehdit_sakla()

    d = pd.DataFrame(satirlar); d['yontem'] = yontem
    yol = KOK/'sonuclar'/f'a3_kamera_dogrulama{"" if yontem == "esik" else "_" + yontem}.csv'; d.to_csv(yol, index=False)
    k = d[(d.phi == 60) & (d.uzaklik.round(1) == 3.0)].iloc[0]
    ok = abs(k.d_th) <= 1 and k.d_yon <= 3
    print(f'\nKABUL (3 m, soldan 60°): Δθ = {k.d_th:+.2f}° (≤ 1), yön farkı = {k.d_yon:.2f}° (≤ 3) → {"GEÇTİ" if ok else "KALDI"}')
    print(f'{len(d)} satır → {yol.relative_to(KOK)}')


if __name__ == '__main__':
    main()
