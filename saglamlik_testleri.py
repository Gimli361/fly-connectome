# Sağlamlık testleri: sonuçlar konnektom farklılıklarına karşı değişiyor mu?
#   Test 1: LPLC2→DNp01 ağırlığı ×1 ve ×2 ile ablasyon (316 nöronluk ağ)
#   Test 2: LPLC2→DNp01 ×1 ve ×2 ile gerçekçi looming girişi (316 nöronluk ağ)
#   Test 3: aynalanmış sağ DNp03 bağlantıları ×0.7 / ×1.0 / ×1.4 (659 nöronluk v2 ağı)
#
# Gerekli dosyalar (aynı klasörde):
#   alt_devre_noronlar.csv, alt_devre_baglantilar.csv          (Aşama 1 ağı)
#   alt_devre_v2_noronlar.csv, alt_devre_v2_baglantilar.csv    (genişletilmiş ağ)
# Kullanım: python saglamlik_testleri.py [tekrar_sayisi]   (varsayılan 20)

import sys
import numpy as np
import pandas as pd
from brian2 import *

prefs.codegen.target = 'numpy'
BrianLogger.log_level_error()

N_TEKRAR = int(sys.argv[1]) if len(sys.argv) > 1 else 20

# --- Model parametreleri (Shiu et al. 2024) ---
V_REST, V_RESET, V_TH = -52*mV, -52*mV, -45*mV
TAU_MEM, TAU_SYN = 20*ms, 5*ms
T_REFRAKTER, GECIKME = 2.2*ms, 1.8*ms
W_SYN = 0.275
GIRIS_GUCU = 6*mV


def ag_yukle(onek):
    nor = pd.read_csv(f'{onek}_noronlar.csv').reset_index(drop=True)
    bag = pd.read_csv(f'{onek}_baglantilar.csv')
    idx = {r: i for i, r in enumerate(nor.root_id)}
    pre = bag.pre_root_id.map(idx).values
    post = bag.post_root_id.map(idx).values
    w = bag.syn_count.values * W_SYN * np.where(bag.nt_type.isin(['GABA', 'GLUT']), -1, 1)
    return nor, bag, pre, post, w


def ag_kur(N, pre, post, agirlik):
    G = NeuronGroup(N, '''dv/dt = (g - (v - V_REST)) / TAU_MEM : volt (unless refractory)
                          dg/dt = -g / TAU_SYN : volt''',
                    threshold='v > V_TH', reset='v = V_RESET',
                    refractory=T_REFRAKTER, method='euler')
    G.v = V_REST
    S = Synapses(G, G, 'w : volt', on_pre='g_post += w', delay=GECIKME)
    S.connect(i=pre, j=post)
    S.w = agirlik * mV
    return G, S


def yon_olcutu(t_sol, t_sag, pencere=40):
    """İlk ateşleyen taraf, d = (n_sol - n_sag)/(n_sol + n_sag), ilk spike zamanı."""
    if len(t_sol) + len(t_sag) == 0:
        return 'yok', np.nan, np.nan
    a = t_sol[0] if len(t_sol) else np.inf
    b = t_sag[0] if len(t_sag) else np.inf
    t0 = min(a, b)
    ns = ((t_sol >= t0) & (t_sol < t0 + pencere)).sum()
    ng = ((t_sag >= t0) & (t_sag < t0 + pencere)).sum()
    return ('sol' if a < b else 'sağ'), (ns - ng) / (ns + ng), t0


# =====================================================================
# TEST 1 — Ablasyon, LPLC2→DNp01 ×1 ve ×2
# =====================================================================
def test1():
    nor, bag, pre0, post0, w_orj = ag_yukle('alt_devre')
    N = len(nor)
    giris = np.where(nor.primary_type.isin(['LPLC2', 'LC4']))[0]
    dn_idx = np.where(nor.primary_type == 'DNp01')[0]
    dn_giris = (bag.post == 'DNp01').values
    lc4_dn = ((bag.pre == 'LC4') & (bag.post == 'DNp01')).values
    lplc2_dn = ((bag.pre == 'LPLC2') & (bag.post == 'DNp01')).values

    def takas(w0, maske, rng):
        # hedef bağlantıların ağırlıkları, DNp01'e gitmeyen rastgele bağlantılarınkiyle yer değiştirir
        w = w0.copy()
        hedef = np.where(maske)[0]
        diger = rng.choice(np.where(~dn_giris)[0], size=len(hedef), replace=False)
        w[hedef], w[diger] = w0[diger], w0[hedef]
        return pre0, post0, w

    def ag_olustur(kosul, w0, rng):
        if kosul == 'Gerçek':
            return pre0, post0, w0
        if kosul == 'Tümü karışık':
            return pre0, rng.permutation(post0), w0
        if kosul == 'LC4→DNp01 takas':
            return takas(w0, lc4_dn, rng)
        if kosul == 'LPLC2→DNp01 takas':
            return takas(w0, lplc2_dn, rng)
        if kosul == 'DNp01 girişleri iç karışık':
            w = w0.copy(); w[dn_giris] = rng.permutation(w0[dn_giris])
            return pre0, post0, w
        if kosul == 'DNp01 girişleri korunmuş':
            post = post0.copy(); post[~dn_giris] = rng.permutation(post0[~dn_giris])
            return pre0, post, w0

    def simule_et(pre, post, w, hiz, tohum):
        start_scope(); seed(tohum)
        G, S = ag_kur(N, pre, post, w)
        P = PoissonGroup(len(giris), rates=hiz*Hz)
        Si = Synapses(P, G, on_pre='v_post += GIRIS_GUCU')
        Si.connect(i=np.arange(len(giris)), j=giris)
        sm = SpikeMonitor(G)
        run(500*ms)
        hz = np.array(sm.count[:])[dn_idx].mean() / 0.5
        t = sm.t[np.isin(sm.i, dn_idx)] / ms
        return hz, (t.min() if len(t) else np.nan)

    KOSULLAR = ['Gerçek', 'Tümü karışık', 'LC4→DNp01 takas', 'LPLC2→DNp01 takas',
                'DNp01 girişleri iç karışık', 'DNp01 girişleri korunmuş']
    satirlar = []
    for carpan in [1, 2]:
        w0 = w_orj.copy(); w0[lplc2_dn] *= carpan
        rng = np.random.default_rng(42)
        for hiz in [10, 30]:
            for kosul in KOSULLAR:
                r = [simule_et(*ag_olustur(kosul, w0, rng), hiz, 1000*hiz + t) for t in range(N_TEKRAR)]
                hz = [a for a, _ in r]; ts = np.array([b for _, b in r])
                satirlar.append(dict(lplc2_carpani=carpan, giris_hz=hiz, kosul=kosul,
                                     dnp01_hz=round(np.mean(hz), 1),
                                     ilk_spike_ms=round(np.nanmean(ts), 0) if (~np.isnan(ts)).any() else np.nan,
                                     yanit_veren=int((~np.isnan(ts)).sum())))
        print(f'Test 1: LPLC2 ×{carpan} bitti')
    df = pd.DataFrame(satirlar)
    df.to_csv('test1_ablasyon_lplc2.csv', index=False)
    return df


# =====================================================================
# TEST 2 — Gerçekçi looming, LPLC2→DNp01 ×1 ve ×2
# =====================================================================
LAMBDA_0, LAMBDA_MAX, THETA_0, SIGMA, K_LC4, T_C = 2, 100, 40, 8, 0.03, 1000


def looming(r_v, t_ms):
    kalan = np.maximum(T_C - t_ms, 1e-3)
    theta = np.degrees(2 * np.arctan(r_v / kalan))
    theta_dot = np.degrees(2 * r_v / (kalan**2 + r_v**2)) * 1000
    return theta, theta_dot


def test2():
    nor, bag, pre0, post0, w_orj = ag_yukle('alt_devre')
    N = len(nor)
    tip, taraf = nor.primary_type.values, nor.side.values
    giris = np.where(np.isin(tip, ['LPLC2', 'LC4']))[0]
    g_tip, g_taraf = tip[giris], taraf[giris]
    dn_sol = np.where((tip == 'DNp01') & (taraf == 'left'))[0][0]
    dn_sag = np.where((tip == 'DNp01') & (taraf == 'right'))[0][0]
    lplc2_dn = ((bag.pre == 'LPLC2') & (bag.post == 'DNp01')).values
    zaman = np.arange(0, T_C, 1.0)

    def giris_hizlari(r_v, phi):
        theta, theta_dot = looming(r_v, zaman)
        p_sag = np.clip((phi + theta / 2) / np.maximum(theta, 1e-6), 0, 1)
        p_sol = 1 - p_sag
        lplc2 = LAMBDA_MAX * np.exp(-(theta - THETA_0)**2 / (2 * SIGMA**2))
        lc4 = np.minimum(LAMBDA_MAX, K_LC4 * theta_dot)
        H = np.empty((len(zaman), len(giris)))
        for j, (tp, tr) in enumerate(zip(g_tip, g_taraf)):
            p = p_sol if tr == 'left' else p_sag
            H[:, j] = LAMBDA_0 + p * (lplc2 if tp == 'LPLC2' else lc4)
        return H

    def simule_et(r_v, phi, tohum, w):
        start_scope(); seed(tohum)
        oran = TimedArray(giris_hizlari(r_v, phi) * Hz, dt=1*ms)
        G, S = ag_kur(N, pre0, post0, w)
        P = PoissonGroup(len(giris), rates='oran(t, i)')
        Si = Synapses(P, G, on_pre='v_post += GIRIS_GUCU')
        Si.connect(i=np.arange(len(giris)), j=giris)
        sm = SpikeMonitor(G)
        run(T_C*ms)
        return np.array(sm.t[sm.i == dn_sol] / ms), np.array(sm.t[sm.i == dn_sag] / ms)

    satirlar = []
    for carpan in [1, 2]:
        w = w_orj.copy(); w[lplc2_dn] *= carpan
        for rv in [10, 20, 40, 80]:
            for phi in [-30, 0, 30]:
                for k in range(N_TEKRAR):
                    ilk, d, t0 = yon_olcutu(*simule_et(rv, phi, 1000 + k, w))
                    theta = float(looming(rv, np.array([t0]))[0][0]) if ilk != 'yok' else np.nan
                    satirlar.append(dict(lplc2_carpani=carpan, r_v=rv, phi=phi, tekrar=k, ilk_taraf=ilk,
                                         d=d, kalan_ms=T_C - t0, theta_ilk=theta))
        print(f'Test 2: LPLC2 ×{carpan} bitti')
    df = pd.DataFrame(satirlar)
    df.to_csv('test2_looming_lplc2.csv', index=False)
    return df


# =====================================================================
# TEST 3 — Aynalanmış sağ DNp03 bağlantıları ×0.7 / ×1.0 / ×1.4
# =====================================================================
def test3():
    nor, bag, pre0, post0, w_orj = ag_yukle('alt_devre_v2')
    N = len(nor)
    tip, yan = nor.primary_type.values, nor.side.values
    G_TIP = ['LC4', 'LPLC2', 'LPLC1', 'LPLC4', 'LC22']
    giris_sol = np.where(np.isin(tip, G_TIP) & (yan == 'left'))[0]
    giris_sag = np.where(np.isin(tip, G_TIP) & (yan == 'right'))[0]
    d3_sol = np.where((tip == 'DNp03') & (yan == 'left'))[0][0]
    d3_sag = np.where((tip == 'DNp03') & (yan == 'right'))[0][0]
    ayna = bag.aynalandi.values.astype(bool)

    def simule_et(hs, hg, tohum, w):
        start_scope(); seed(tohum)
        G, S = ag_kur(N, pre0, post0, w)
        gi = np.concatenate([giris_sol, giris_sag])
        hz = np.concatenate([np.full(len(giris_sol), hs), np.full(len(giris_sag), hg)])
        P = PoissonGroup(len(gi), rates=hz*Hz)
        Si = Synapses(P, G, on_pre='v_post += GIRIS_GUCU')
        Si.connect(i=np.arange(len(gi)), j=gi)
        sm = SpikeMonitor(G)
        run(300*ms)
        return np.array(sm.t[sm.i == d3_sol] / ms), np.array(sm.t[sm.i == d3_sag] / ms)

    satirlar = []
    for carpan in [0.7, 1.0, 1.4]:
        w = w_orj.copy(); w[ayna] *= carpan
        for hs, hg in [(5, 5), (5, 30), (30, 5), (5, 60), (60, 5), (60, 60)]:
            for k in range(N_TEKRAR):
                ilk, d, t0 = yon_olcutu(*simule_et(hs, hg, 100 + k, w))
                satirlar.append(dict(sag_dnp03_carpani=carpan, sol_hz=hs, sag_hz=hg, tekrar=k,
                                     ilk_taraf=ilk, d=d, ilk_spike_ms=t0))
        print(f'Test 3: ×{carpan} bitti')
    df = pd.DataFrame(satirlar)
    df.to_csv('test3_dnp03_olcek.csv', index=False)
    return df


if __name__ == '__main__':
    t1 = test1()
    print('\n=== TEST 1: Ablasyon (DNp01 hızı, spike/sn) ===')
    print(t1.pivot_table(index='kosul', columns=['giris_hz', 'lplc2_carpani'], values='dnp01_hz').to_string())

    t2 = test2()
    print('\n=== TEST 2: Gerçekçi looming (ilk GF spike anında θ, derece) ===')
    print(t2.pivot_table(index='r_v', columns=['lplc2_carpani', 'phi'], values='theta_ilk').round(1).to_string())
    print(t2.groupby(['lplc2_carpani', 'phi']).ilk_taraf.value_counts().unstack(fill_value=0).to_string())

    t3 = test3()
    print('\n=== TEST 3: Sağ DNp03 ölçeği (önce ateşleyen DNp03) ===')
    print(t3.groupby(['sag_dnp03_carpani', 'sol_hz', 'sag_hz']).ilk_taraf.value_counts()
            .unstack(fill_value=0).to_string())
