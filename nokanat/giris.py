# Retinotopik giriş: θ, θ̇, yön → gözcü nöron Poisson hızları
import numpy as np
from .devre import G_TIP, G_YAN, G_AZ, G_EL

LAMBDA_0, LAMBDA_MAX, THETA_0, SIGMA, K_LC4, SIG_RF = 2, 100, 40, 8, 0.03, 20


def acisal_uzaklik(a1, e1, a2, e2):
    a1, e1, a2, e2 = map(np.radians, (a1, e1, a2, e2))
    return np.degrees(np.arccos(np.clip(np.sin(e1)*np.sin(e2) + np.cos(e1)*np.cos(e2)*np.cos(a1 - a2), -1, 1)))


def noron_hizlari(theta, theta_dot, az, el, genisleme=False, esik_gen=10):
    """θ, θ̇ (derece, derece/s) ve yön (az: + = sol) → gözcü nöron hızları (Hz).
    genisleme=True: LPLC2 yalnızca büyüyen cisme yanıt verir (Klapoetke ve ark. 2017)."""
    boy = LAMBDA_MAX*np.exp(-(theta - THETA_0)**2/(2*SIGMA**2))
    if genisleme: boy *= 1/(1 + np.exp(-(theta_dot - esik_gen)/3))   # θ̇ < esik_gen → sessiz
    hiz = min(LAMBDA_MAX, K_LC4*max(theta_dot, 0)); karma = 0.5*boy + 0.5*hiz
    az_goz = np.where(G_YAN == 'left', az, -az)
    w = np.exp(-np.maximum(acisal_uzaklik(az_goz, el, G_AZ, G_EL) - theta/2, 0)**2/(2*SIG_RF**2))
    tep = np.array([{'LC4': hiz, 'LPLC2': boy}.get(t, karma) for t in G_TIP])
    return LAMBDA_0 + w*tep


def olcekle(theta, k):
    """Açı ölçekleme: θ_giriş = 2·atan(k·tan(θ/2)); k=1 sinekteki ayar."""
    return np.degrees(2*np.arctan(k*np.tan(np.radians(theta/2))))


class GirisIsleyici:
    """Ham θ dizisinden ölçeklenmiş θ ve yumuşatılmış θ̇ üretir (durum korur).
    foto_tau: fotoreseptör yumuşatması (kamera modunda 0.010 s), tau_thd: θ̇ yumuşatması."""

    def __init__(self, k=12, tau_thd=0.02, foto_tau=0.0):
        self.k, self.tau_thd, self.foto_tau = k, tau_thd, foto_tau
        self.suz = self.onceki = self.thd_s = None

    def __call__(self, theta, dt):
        th_in = olcekle(theta, self.k)
        if self.foto_tau > 0:
            self.suz = th_in if self.suz is None else self.suz + (th_in - self.suz)*dt/self.foto_tau
            th_in = self.suz
        thd_ham = 0 if self.onceki is None else (th_in - self.onceki)/dt
        self.onceki = th_in
        if self.tau_thd > 0:
            self.thd_s = thd_ham if self.thd_s is None else self.thd_s + (thd_ham - self.thd_s)*dt/self.tau_thd
            thd = self.thd_s
        else:
            thd = thd_ham
        return th_in, thd
