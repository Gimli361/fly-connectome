# Karar katmanı: DNp01 tetik + DNp03 yön indeksi → kaçış komutu
import numpy as np

SAG, SOL, FREN_YUKSEL, GOREV = 'SAG', 'SOL', 'FREN_YUKSEL', 'GOREV'
ESKI_AD = {SAG: 'SAĞA KAÇ', SOL: 'SOLA KAÇ', FREN_YUKSEL: 'FREN/YÜKSEL', GOREV: None}  # pybullet adları


def ilk_patlama(t, n=2, pen=20):
    """İlk n spike'ın pen ms içinde geldiği an (ms); yoksa inf."""
    t = np.sort(t)
    for i in range(len(t) - n + 1):
        if t[i + n - 1] - t[i] <= pen: return t[i + n - 1]
    return np.inf


def yon_indeksi(t_sol, t_sag, tt, once=40, sonra=10):
    """d = (nL − nR)/(nL + nR), DNp03 spike'ları [tt−40, tt+10] ms penceresinde."""
    a_, b_ = tt - once, tt + sonra
    ns = ((t_sol >= a_) & (t_sol <= b_)).sum(); ng = ((t_sag >= a_) & (t_sag <= b_)).sum()
    return ((ns - ng)/(ns + ng) if ns + ng else 0.0), ns, ng


def komut_sec(d, esik=0.3):
    return SAG if d > esik else SOL if d < -esik else FREN_YUKSEL


def karar_ver(sp):
    """sp: {'DNp01 left': ms dizisi, ...}. Tetik yoksa None, varsa dict(komut, t_tetik, d)."""
    tt = min(ilk_patlama(sp['DNp01 left']), ilk_patlama(sp['DNp01 right']))
    if not np.isfinite(tt): return None
    d, ns, ng = yon_indeksi(sp['DNp03 left'], sp['DNp03 right'], tt)
    return dict(komut=komut_sec(d), t_tetik=tt, d=d, n_sol=int(ns), n_sag=int(ng))
