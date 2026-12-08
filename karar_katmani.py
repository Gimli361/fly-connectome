# Karar katmanı: inen nöronların spike'larından drone komutu üretir.
#   1) Tetik  : iki GF'den (DNp01) birinde "ilk patlama" (20 ms içinde 2 spike) -> kaçış başlar
#   2) Yön    : tetik anına kadar olan son 40 ms'de (+10 ms) sol/sağ DNp03 spike farkı
#               d = (n_sol - n_sag) / (n_sol + n_sag)
#               d > +ESIK  -> tehdit solda  -> SAĞA KAÇ
#               d < -ESIK  -> tehdit sağda  -> SOLA KAÇ
#               aksi halde -> tehdit önde   -> FREN / YÜKSEL
#   Karşılaştırma için aynı kural yön okuması GF'den yapılarak da çalıştırılır (DNp03'süz sistem).
# Kullanım: python karar_katmani.py   (spikes_gercek.pkl, spikes_baglanti.pkl, spikes_agirlik.pkl gerekir)

import pickle
import numpy as np
import pandas as pd

T_C = 1000
ESIK = 0.3
PENCERE_ONCE, PENCERE_SONRA = 40, 10


def ilk_patlama(t, n=2, pen=20):
    for i in range(len(t) - n + 1):
        if t[i + n - 1] - t[i] <= pen:
            return t[i + n - 1]
    return np.inf


def karar(sp, yon_noronu='DNp03'):
    t_tetik = min(ilk_patlama(sp['DNp01 left']), ilk_patlama(sp['DNp01 right']))
    if np.isinf(t_tetik):
        return 'GÖREV', np.nan, np.nan
    a, b = t_tetik - PENCERE_ONCE, t_tetik + PENCERE_SONRA
    ns = ((sp[f'{yon_noronu} left'] >= a) & (sp[f'{yon_noronu} left'] <= b)).sum()
    ng = ((sp[f'{yon_noronu} right'] >= a) & (sp[f'{yon_noronu} right'] <= b)).sum()
    if ns + ng == 0:
        return 'FREN/YÜKSEL', t_tetik, 0.0
    d = (ns - ng) / (ns + ng)
    if d > ESIK:
        return 'SAĞA KAÇ', t_tetik, d
    if d < -ESIK:
        return 'SOLA KAÇ', t_tetik, d
    return 'FREN/YÜKSEL', t_tetik, d


def beklenen(r_v, phi):
    if r_v < 1:
        return 'GÖREV'
    if phi < 0:
        return 'SAĞA KAÇ'
    if phi > 0:
        return 'SOLA KAÇ'
    return 'FREN/YÜKSEL'


def theta(r_v, t):
    return np.degrees(2 * np.arctan(r_v / max(T_C - t, 1e-3)))


if __name__ == '__main__':
    satirlar = []
    for ag in ['gercek', 'baglanti', 'agirlik']:
        for k in pickle.load(open(f'spikes_{ag}.pkl', 'rb')):
            for yon in ['DNp03', 'DNp01']:
                komut, t, d = karar(k['spikes'], yon)
                satirlar.append(dict(ag=ag, yon_noronu=yon, r_v=k['r_v'], phi=k['phi'], tekrar=k['tekrar'],
                                     komut=komut, beklenen=beklenen(k['r_v'], k['phi']), d=d,
                                     kalan_ms=T_C - t if not np.isnan(t) else np.nan,
                                     theta=theta(k['r_v'], t) if not np.isnan(t) else np.nan))
    df = pd.DataFrame(satirlar)
    df['dogru'] = df.komut == df.beklenen
    df.to_csv('karar_sonuclari.csv', index=False)

    c = df[df.r_v > 1]
    print('=== Doğru komut oranı (%), yön okuması DNp03 / DNp01 ===')
    print((c.groupby(['ag', 'yon_noronu', 'phi']).dogru.mean() * 100).round(0).unstack('phi').to_string())
    print('\n=== Cisim yokken yanlış alarm ===')
    y = df[df.r_v < 1]
    print(y.groupby(['ag', 'yon_noronu']).komut.apply(lambda s: (s != 'GÖREV').sum()).to_string())
    print('\n=== Kararda çarpışmaya kalan süre (ms), DNp03 okuması ===')
    print(c[c.yon_noronu == 'DNp03'].pivot_table(index='ag', columns='r_v', values='kalan_ms').round(0).to_string())
    print('\n=== Komut dağılımı, gerçek ağ, DNp03 okuması ===')
    g = c[(c.ag == 'gercek') & (c.yon_noronu == 'DNp03')]
    print(g.groupby('phi').komut.value_counts().unstack(fill_value=0).to_string())
