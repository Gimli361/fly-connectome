# Beyin modülü testi: simülatörsüz, sabit drone, geometrik θ(t)
# 1) soldan 60° → SAG, sağdan 60° → SOL
# 2) aynı tohumda orijinal drone/drone_kacis.deneme() ile birebir (pybullet yerine sahte, sabit drone)
import importlib.util, os, sys, types
from pathlib import Path
import numpy as np
import pytest

KOK = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(KOK))
from nokanat import Beyin, SAG, SOL
from nokanat.karar import ESKI_AD

AYAR = dict(k=12, genisleme=True, esik_gen=3, tau_thd=0.02)   # son ayarlar


def surucu(beyin, phi, hiz, r=0.10, R=0.15, theta_bas=2.0, Z0=1.5, DT=0.005):
    """drone_kacis.deneme ile aynı geometri; drone merkezde sabit, yaw = 0."""
    yon = np.array([np.cos(np.radians(phi)), np.sin(np.radians(phi)), 0])
    D0 = r/np.tan(np.radians(theta_bas/2)); poz = np.array([0, 0, Z0], dtype=float)
    bas, hizv = poz + yon*D0, -yon*hiz
    T = D0/hiz + 0.5; t = 0.0; kalan = None; carpti = False
    while t < T:
        top = bas + hizv*t; rel = top - poz; uz = np.linalg.norm(rel)
        if uz < r + R: carpti = True; break
        th = np.degrees(2*np.arcsin(min(r/max(uz, r), 1)))
        c, s = np.cos(-0.0), np.sin(-0.0)
        yerel = np.array([c*rel[0] - s*rel[1], s*rel[0] + c*rel[1], rel[2]])
        az = np.degrees(np.arctan2(yerel[1], yerel[0])); el = np.degrees(np.arcsin(yerel[2]/uz))
        th_in, thd = beyin.giris(th, DT)                       # giriş durumu orijinaldeki sırayla güncellenir
        if (top - poz) @ hizv > 0 and uz > 1.0: break
        once = beyin.karar
        beyin.adim_ham(th_in, thd, az, el, DT)
        if once is None and beyin.karar: kalan = (uz - r - R)/hiz
        t += DT
    return dict(komut=beyin.komut, t_komut=beyin.t_karar, kalan_ms=None if kalan is None else kalan*1000,
                carpti=carpti, **{f'n_{k}': v for k, v in beyin.spike_sayilari().items()})


def surucu_hizli(beyin, phi, hiz, r=0.10, R=0.15, theta_bas=2.0, Z0=1.5, DT=0.005):
    """surucu() ile aynı senaryo, Beyin.calistir (tek run + geri çağırma) ile."""
    yon = np.array([np.cos(np.radians(phi)), np.sin(np.radians(phi)), 0])
    D0 = r/np.tan(np.radians(theta_bas/2)); poz = np.array([0, 0, Z0], dtype=float)
    bas, hizv = poz + yon*D0, -yon*hiz
    d = dict(t=0.0, kalan=None, carpti=False, son_uz=None)

    def kaynak(b):
        if b.karar is not None and d['kalan'] is None: d['kalan'] = (d['son_uz'] - r - R)/hiz
        t = d['t']; top = bas + hizv*t; rel = top - poz; uz = np.linalg.norm(rel)
        if t >= D0/hiz + 0.5 - 1e-12: return None
        if uz < r + R: d['carpti'] = True; return None
        th = np.degrees(2*np.arcsin(min(r/max(uz, r), 1)))
        az = np.degrees(np.arctan2(rel[1], rel[0])); el = np.degrees(np.arcsin(rel[2]/uz))
        if (top - poz) @ hizv > 0 and uz > 1.0: return None
        d['son_uz'] = uz; d['t'] += DT
        return th, az, el

    beyin.calistir(kaynak, sure_max=5.0)
    return dict(komut=beyin.komut, t_komut=beyin.t_karar, kalan_ms=None if d['kalan'] is None else d['kalan']*1000,
                carpti=d['carpti'], **{f'n_{k}': v for k, v in beyin.spike_sayilari().items()})


def test_hizli_dongu_birebir():
    yavas = surucu(Beyin(tohum=1, **AYAR), phi=60, hiz=10)
    hizli = surucu_hizli(Beyin(tohum=1, **AYAR), phi=60, hiz=10)
    print('adim    :', yavas); print('calistir:', hizli)
    for k in ['komut', 't_komut', 'kalan_ms', 'carpti']:
        assert hizli[k] == yavas[k], k
    for k in yavas:   # durma anında en fazla 0,1 ms fazladan adım atılabilir
        if k.startswith('n_'): assert abs(hizli[k] - yavas[k]) <= 1, k


def _orijinal_yukle():
    """drone/drone_kacis.py'yi pybullet/gym yerine sahte modüllerle yükle (drone sabit)."""
    class Env:
        def __init__(self, initial_xyzs, **_):
            self.o = np.zeros((1, 20)); self.o[0, :3] = initial_xyzs[0]; self.o[0, 6] = 1
        def getPyBulletClient(self): return 0
        def reset(self): return self.o.copy(), {}
        def step(self, a): return self.o.copy(), 0, False, False, {}
        def close(self): pass
    class PID:
        def __init__(self, **_): pass
        def computeControlFromState(self, *a): return np.zeros(4), None, None
    pb = types.ModuleType('pybullet'); pb.GEOM_SPHERE = 2
    pb.createVisualShape = pb.createMultiBody = lambda *a, **k: 0
    pb.resetBasePositionAndOrientation = lambda *a, **k: None
    m = {n: types.ModuleType(n) for n in ['gym_pybullet_drones', 'gym_pybullet_drones.envs',
         'gym_pybullet_drones.envs.CtrlAviary', 'gym_pybullet_drones.control',
         'gym_pybullet_drones.control.DSLPIDControl', 'gym_pybullet_drones.utils', 'gym_pybullet_drones.utils.enums']}
    m['gym_pybullet_drones.envs.CtrlAviary'].CtrlAviary = Env
    m['gym_pybullet_drones.control.DSLPIDControl'].DSLPIDControl = PID
    m['gym_pybullet_drones.utils.enums'].DroneModel = types.SimpleNamespace(CF2X='cf2x')
    sys.modules.update(m); sys.modules['pybullet'] = pb
    eski = os.getcwd(); os.chdir(KOK / 'drone')   # CSV'ler göreli yoldan okunuyor
    try:
        spec = importlib.util.spec_from_file_location('drone_kacis_orijinal', KOK / 'drone' / 'drone_kacis.py')
        mod = importlib.util.module_from_spec(spec); spec.loader.exec_module(mod)
    finally:
        os.chdir(eski)
    return mod


@pytest.mark.parametrize('phi,beklenen', [(60, SAG), (-60, SOL)])
def test_yon(phi, beklenen):
    r = surucu(Beyin(tohum=1, **AYAR), phi=phi, hiz=10)
    print(r)
    assert r['komut'] == beklenen
    assert not r['carpti'] or r['kalan_ms'] > 0


def test_orijinalle_birebir():
    orj = _orijinal_yukle().deneme(phi=60, hiz=10, tohum=1, **AYAR)
    yeni = surucu(Beyin(tohum=1, **AYAR), phi=60, hiz=10)
    print('orijinal:', orj); print('yeni    :', yeni)
    assert ESKI_AD[yeni['komut']] == orj['komut']
    assert yeni['t_komut'] == orj['t_komut']
    assert yeni['kalan_ms'] == orj['kalan_ms']
    for k in yeni:
        if k.startswith('n_'): assert yeni[k] == orj[k], k
