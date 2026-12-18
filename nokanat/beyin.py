# FlyWire kaçış devresi (659 nöron, LIF, Brian2) — simülatörden bağımsız beyin
import numpy as np
from brian2 import (NeuronGroup, Synapses, PoissonGroup, SpikeMonitor, Network, network_operation,
                    mV, ms, Hz, second, seed, prefs, BrianLogger)
from .devre import BAG, N, IDX, GIRIS, DN
from .giris import LAMBDA_0, GirisIsleyici, noron_hizlari, olcekle
from .karar import karar_ver, GOREV

prefs.codegen.target = 'numpy'; BrianLogger.log_level_error()   # numpy: pybullet sürümüyle birebir

# LIF parametreleri (biyoloji — değiştirme)
V_REST, V_RESET, V_TH = -52*mV, -52*mV, -45*mV
TAU_MEM, TAU_SYN, T_REF, GECIKME = 20*ms, 5*ms, 2.2*ms, 1.8*ms
W_SYN, GIRIS_GUCU = 0.275, 6*mV
NS = dict(V_REST=V_REST, V_RESET=V_RESET, V_TH=V_TH, TAU_MEM=TAU_MEM, TAU_SYN=TAU_SYN, GIRIS_GUCU=GIRIS_GUCU)


def ag_kur(bag=BAG, tohum=1):
    seed(tohum)
    G = NeuronGroup(N, '''dv/dt = (g - (v - V_REST)) / TAU_MEM : volt (unless refractory)
                          dg/dt = -g / TAU_SYN : volt''', threshold='v > V_TH', reset='v = V_RESET',
                    refractory=T_REF, method='euler'); G.v = V_REST
    S = Synapses(G, G, 'w : volt', on_pre='g_post += w', delay=GECIKME)
    S.connect(i=bag.pre_root_id.map(IDX).values, j=bag.post_root_id.map(IDX).values)
    S.w = bag.syn_count.values*W_SYN*np.where(bag.nt_type.isin(['GABA', 'GLUT']), -1, 1)*mV
    P = PoissonGroup(len(GIRIS), rates=LAMBDA_0*Hz)
    Si = Synapses(P, G, on_pre='v_post += GIRIS_GUCU'); Si.connect(i=np.arange(len(GIRIS)), j=GIRIS)
    sm = SpikeMonitor(G)
    return Network(G, S, P, Si, sm), P, sm


class Beyin:
    """Durum koruyan beyin. Her adımda θ (derece), yön (az: + = sol, el) alır; ilk karardan sonra komut sabit kalır.
    Son ayarlar: k=12, genisleme=True, esik_gen=3, tau_thd=0.02."""

    def __init__(self, bag=BAG, tohum=1, k=12, genisleme=True, esik_gen=3, tau_thd=0.02,
                 foto_tau=0.0, dt=0.005, isinma=0.1):
        self.k, self.genisleme, self.esik_gen, self.dt = k, genisleme, esik_gen, dt
        self.giris = GirisIsleyici(k, tau_thd, foto_tau)
        self.net, self.P, self.sm = ag_kur(bag, tohum)
        self.net.run(isinma*second, namespace=NS)   # ağ ısınsın
        self.t0 = float(self.net.t/ms)               # ısınma sonu (ms, ağ zamanı)
        self.t = 0.0                                 # deneme zamanı (s)
        self.karar = None; self.t_karar = None

    @property
    def komut(self):
        return self.karar['komut'] if self.karar else GOREV

    def adim(self, theta, theta_dot=None, az=0.0, el=0.0, dt=None):
        """theta: ham açısal boyut (derece). theta_dot verilmezse ölçeklenmiş θ'dan türetilir ve yumuşatılır;
        verilirse doğrudan ölçeklenmiş θ̇ olarak kullanılır. Dönen: komut (SAG/SOL/FREN_YUKSEL/GOREV)."""
        dt = dt or self.dt
        if theta_dot is None: th_in, thd = self.giris(theta, dt)
        else: th_in, thd = olcekle(theta, self.k), theta_dot
        return self.adim_ham(th_in, thd, az, el, dt)

    def adim_ham(self, th_in, thd, az, el, dt=None):
        """Ölçeklenmiş θ ve θ̇ ile tek adım (5 ms)."""
        dt = dt or self.dt
        self.P.rates = noron_hizlari(th_in, thd, az, el, self.genisleme, self.esik_gen)*Hz
        self.net.run(dt*second, namespace=NS)
        self._karar_guncelle()   # t_karar = adımın başı (pybullet sürümündeki t_komut)
        self.t += dt
        return self.komut

    def calistir(self, kaynak, sure_max=5.0):
        """Hızlı kapalı döngü: ağ tek bir run() içinde akar, her dt'de kaynak(beyin) çağrılır.
        kaynak (θ, az, el) döndürür ya da None (dur). Karar, kaynak çağrılmadan önce güncellenir
        (beyin.karar / beyin.komut). Sonuç, adim() döngüsüyle birebir aynıdır; run() başına
        hazırlık maliyeti (~100 ms) yalnız bir kez ödenir."""
        dt = self.dt; durum = {'ilk': True, 'durdu': False}

        @network_operation(dt=dt*second, when='start')
        def _adim(t):
            if durum['durdu']: return
            if durum['ilk']: durum['ilk'] = False
            else: self._karar_guncelle(); self.t += dt      # önceki adımın sonu
            g = kaynak(self)
            if g is None: durum['durdu'] = True; self.net.stop(); return
            th_in, thd = self.giris(g[0], dt)
            self.P.rates = noron_hizlari(th_in, thd, g[1], g[2], self.genisleme, self.esik_gen)*Hz

        self.net.add(_adim)
        try: self.net.run(sure_max*second, namespace=NS)
        finally: self.net.remove(_adim)
        if not durum['durdu']: self._karar_guncelle(); self.t += dt   # süre bitti: son adımın kararı
        return self.komut

    def _karar_guncelle(self):
        if self.karar is None:
            self.karar = karar_ver(self.spike_zamanlari())
            if self.karar: self.t_karar = self.t

    def spike_zamanlari(self):
        """DN spike zamanları (ms, ağ zamanı)."""
        return {kk: np.array(self.sm.t[self.sm.i == j]/ms) for kk, j in DN.items()}

    def spike_sayilari(self):
        """Isınmadan sonraki DN spike sayıları."""
        return {kk: len(self.sm.t[(self.sm.i == j) & (self.sm.t/ms > self.t0)]) for kk, j in DN.items()}
