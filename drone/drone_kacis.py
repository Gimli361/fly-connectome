# Drone kaçış deneyi: FlyWire ağı (659 nöron, Brian2) + gym-pybullet-drones (Crazyflie fiziği)
# Drone havada asılı durur, bir küre ona doğru gelir. Kürenin açısal boyutu (θ) ve yönü
# retinotopik olarak ağa verilir; karar katmanı (GF tetik + DNp03 yön) drone'a kaçış hedefi verir.
# k: açı ölçeği (θ_giriş = 2·atan(k·tan(θ/2))) — k=1 sinekteki ayar.
import numpy as np, pandas as pd, pybullet as p
from brian2 import *
from gym_pybullet_drones.envs.CtrlAviary import CtrlAviary
from gym_pybullet_drones.control.DSLPIDControl import DSLPIDControl
from gym_pybullet_drones.utils.enums import DroneModel
prefs.codegen.target = 'numpy'; BrianLogger.log_level_error()

# ---------- Ağ (Aşama 2B, v2 + retinotopi) ----------
V_REST, V_RESET, V_TH = -52*mV, -52*mV, -45*mV
TAU_MEM, TAU_SYN, T_REF, GECIKME = 20*ms, 5*ms, 2.2*ms, 1.8*ms
W_SYN, GIRIS_GUCU = 0.275, 6*mV
LAMBDA_0, LAMBDA_MAX, THETA_0, SIGMA, K_LC4, SIG_RF = 2, 100, 40, 8, 0.03, 20
G_T, D_T = ['LC4', 'LPLC2', 'LPLC1', 'LPLC4', 'LC22'], ['DNp01', 'DNp03', 'DNp07']
nor = pd.read_csv('alt_devre_v2_noronlar.csv'); BAG = pd.read_csv('alt_devre_v2_baglantilar.csv')
aa = pd.read_csv('alici_alan.csv').set_index('root_id')
N = len(nor); idx = {r: i for i, r in enumerate(nor.root_id)}; tip, yan = nor.primary_type.values, nor.side.values
giris = np.where(np.isin(tip, G_T))[0]; g_tip, g_yan = tip[giris], yan[giris]
g_az = aa.loc[nor.root_id.values[giris], 'azimut'].values; g_el = aa.loc[nor.root_id.values[giris], 'yukseklik'].values
dn = {f'{t} {s}': np.where((tip == t) & (yan == s))[0][0] for t in D_T for s in ['left', 'right']}

def ag_kur(bag, tohum):
    seed(tohum)
    G = NeuronGroup(N, '''dv/dt = (g - (v - V_REST)) / TAU_MEM : volt (unless refractory)
                          dg/dt = -g / TAU_SYN : volt''', threshold='v > V_TH', reset='v = V_RESET',
                    refractory=T_REF, method='euler'); G.v = V_REST
    S = Synapses(G, G, 'w : volt', on_pre='g_post += w', delay=GECIKME)
    S.connect(i=bag.pre_root_id.map(idx).values, j=bag.post_root_id.map(idx).values)
    S.w = bag.syn_count.values*W_SYN*np.where(bag.nt_type.isin(['GABA', 'GLUT']), -1, 1)*mV
    P = PoissonGroup(len(giris), rates=LAMBDA_0*Hz)
    Si = Synapses(P, G, on_pre='v_post += GIRIS_GUCU'); Si.connect(i=np.arange(len(giris)), j=giris)
    sm = SpikeMonitor(G)
    return Network(G, S, P, Si, sm), P, sm

def acisal_uzaklik(a1, e1, a2, e2):
    a1, e1, a2, e2 = map(np.radians, (a1, e1, a2, e2))
    return np.degrees(np.arccos(np.clip(np.sin(e1)*np.sin(e2) + np.cos(e1)*np.cos(e2)*np.cos(a1 - a2), -1, 1)))

def noron_hizlari(theta, theta_dot, az, el, genisleme=False, esik_gen=10):
    """θ, θ̇ (derece, derece/s) ve yön (az: + = sol) → gözcü nöron hızları (Hz).
    genisleme=True: LPLC2 yalnızca büyüyen (genişleyen) cisme yanıt verir (Klapoetke ve ark. 2017)."""
    boy = LAMBDA_MAX*np.exp(-(theta - THETA_0)**2/(2*SIGMA**2))
    if genisleme: boy *= 1/(1 + np.exp(-(theta_dot - esik_gen)/3))   # θ̇ < esik_gen → sessiz
    hiz = min(LAMBDA_MAX, K_LC4*max(theta_dot, 0)); karma = 0.5*boy + 0.5*hiz
    az_goz = np.where(g_yan == 'left', az, -az)
    w = np.exp(-np.maximum(acisal_uzaklik(az_goz, el, g_az, g_el) - theta/2, 0)**2/(2*SIG_RF**2))
    tep = np.array([{'LC4': hiz, 'LPLC2': boy}.get(t, karma) for t in g_tip])
    return LAMBDA_0 + w*tep

def ilk_patlama(t, n=2, pen=20):
    t = np.sort(t)
    for i in range(len(t) - n + 1):
        if t[i + n - 1] - t[i] <= pen: return t[i + n - 1]
    return np.inf

# ---------- Tek deneme ----------
def deneme(phi=0, hiz=10, k=1, r_cisim=0.10, R_drone=0.15, theta_bas=2.0, bag=BAG, tohum=1,
           kacis_m=3.0, video=None, algilama='geometri', kacirma=0.0, uzaklas=False, sure=None, genisleme=False, esik_gen=10, tau_thd=0.0):
    """phi: cismin geliş yönü (derece, + = drone'un solu), hiz: m/s.
    algilama: 'geometri' (gerçek konumdan) veya 'kamera' (3 sanal kamera pikselinden).
    kacirma: cismin drone'u ıskalama mesafesi (m, 0 = tam çarpışma rotası).
    uzaklas: True ise cisim drone'un yanından (1 m) başlayıp uzaklaşır."""
    DT = 0.005; Z0 = 1.5
    env = CtrlAviary(drone_model=DroneModel.CF2X, num_drones=1, initial_xyzs=np.array([[0, 0, Z0]]),
                     pyb_freq=1000, ctrl_freq=int(1/DT), gui=False, record=False)
    pid = DSLPIDControl(drone_model=DroneModel.CF2X); cli = env.getPyBulletClient()
    obs, _ = env.reset()
    for _ in range(int(1.0/DT)):                                 # 1 s havada otursun
        a, _, _ = pid.computeControlFromState(DT, obs[0], np.array([0, 0, Z0])); obs, *_ = env.step(a[None])
    yon = np.array([np.cos(np.radians(phi)), np.sin(np.radians(phi)), 0])
    D0 = r_cisim/np.tan(np.radians(theta_bas/2)); merkez = np.array([0, 0, Z0])
    yanal = np.array([-yon[1], yon[0], 0])                        # geliş yönüne dik (yatay)
    if uzaklas: bas, hizv = merkez + yon*1.0, yon*hiz
    else:       bas, hizv = merkez + yon*D0 + yanal*kacirma, -yon*hiz
    vis = p.createVisualShape(p.GEOM_SPHERE, radius=r_cisim, rgbaColor=[0, 0, 0, 1], physicsClientId=cli)
    top = p.createMultiBody(0, -1, vis, basePosition=bas.tolist(), physicsClientId=cli)
    net, P, sm = ag_kur(bag, tohum); net.run(100*ms)              # ağ ısınsın
    t0 = float(net.t/ms)
    hedef = merkez.copy(); komut = None; t_komut = None; kalan_komut = None; carpti = False
    onceki = None; suz = None; en_yakin = 1e9; kareler = []; t = 0.0; goruntu = None
    T = sure or (1.0 if uzaklas else D0/hiz + 0.5)
    if algilama == 'kamera': import kamera
    while t < T:
        poz = obs[0][0:3]; top_poz = bas + hizv*t
        p.resetBasePositionAndOrientation(top, top_poz.tolist(), [0, 0, 0, 1], physicsClientId=cli)
        rel = top_poz - poz; uz = np.linalg.norm(rel); en_yakin = min(en_yakin, uz)
        if uz < r_cisim + R_drone: carpti = True; break
        if algilama == 'kamera':
            th, az, el, goruntu = kamera.bak(cli, poz, obs[0][3:7])
        else:
            th = np.degrees(2*np.arcsin(min(r_cisim/max(uz, r_cisim), 1)))
            yaw = obs[0][9]; c, s = np.cos(-yaw), np.sin(-yaw)
            yerel = np.array([c*rel[0] - s*rel[1], s*rel[0] + c*rel[1], rel[2]])
            az = np.degrees(np.arctan2(yerel[1], yerel[0])); el = np.degrees(np.arcsin(yerel[2]/uz))
        yaw = obs[0][9]
        th_in = np.degrees(2*np.arctan(k*np.tan(np.radians(th/2))))   # ölçekleme
        if algilama == 'kamera':                                      # fotoreseptör benzeri yumuşatma (τ = 10 ms)
            suz = th_in if suz is None else suz + (th_in - suz)*DT/0.010; th_in = suz
        thd_ham = 0 if onceki is None else (th_in - onceki)/DT; onceki = th_in
        if tau_thd > 0:                                               # θ̇ ölçümünü yumuşat
            thd_s = thd_ham if 'thd_s' not in dir() else thd_s + (thd_ham - thd_s)*DT/tau_thd; thd = thd_s
        else: thd = thd_ham
        if not uzaklas and (top_poz - poz) @ hizv > 0 and uz > 1.0: break   # cisim geçip gitti
        P.rates = noron_hizlari(th_in, thd, az, el, genisleme, esik_gen)*Hz; net.run(DT*second)
        if komut is None:
            sp = {kk: np.array(sm.t[sm.i == j]/ms) for kk, j in dn.items()}
            tt = min(ilk_patlama(sp['DNp01 left']), ilk_patlama(sp['DNp01 right']))
            if np.isfinite(tt):
                a_, b_ = tt - 40, tt + 10
                ns = ((sp['DNp03 left'] >= a_) & (sp['DNp03 left'] <= b_)).sum(); ng = ((sp['DNp03 right'] >= a_) & (sp['DNp03 right'] <= b_)).sum()
                d = (ns - ng)/(ns + ng) if ns + ng else 0.0
                komut = 'SAĞA KAÇ' if d > 0.3 else 'SOLA KAÇ' if d < -0.3 else 'FREN/YÜKSEL'
                t_komut = t; kalan_komut = (uz - r_cisim - R_drone)/hiz
                sag = np.array([np.sin(yaw), -np.cos(yaw), 0])        # drone'un sağı
                hedef = poz + {'SAĞA KAÇ': sag*kacis_m, 'SOLA KAÇ': -sag*kacis_m, 'FREN/YÜKSEL': np.array([0, 0, kacis_m])}[komut]
        a, _, _ = pid.computeControlFromState(DT, obs[0], hedef); obs, *_ = env.step(a[None])
        if video is not None: kareler.append((t, poz.copy(), top_poz.copy(), komut, goruntu if int(round(t/DT)) % 2 == 0 else None))
        t += DT
    sp = {kk: len(sm.t[(sm.i == j) & (sm.t/ms > t0)]) for kk, j in dn.items()}
    env.close()
    if video is not None and kareler:
        spt = {kk: np.array(sm.t[sm.i == j]/ms) - t0 for kk, j in dn.items()}
        video_yaz(video, kareler, spt, dict(k=k, hiz=hiz, phi=phi, r=r_cisim, R=R_drone, carpti=carpti, alg=algilama))
    return dict(phi=phi, hiz=hiz, k=k, algilama=algilama, genisleme=genisleme, esik_gen=esik_gen, tau_thd=tau_thd, kacirma=kacirma, uzaklas=uzaklas, komut=komut, t_komut=t_komut, kalan_ms=None if kalan_komut is None else kalan_komut*1000,
                carpti=carpti, en_yakin_m=en_yakin, **{f'n_{kk}': v for kk, v in sp.items()})

def video_yaz(ad, kayit, spt, bilgi, olcek=60, adim=2):
    """Üstten görünüm (2D) + DN spike şeridi. 1 m = olcek piksel, 10× yavaş."""
    from PIL import Image, ImageDraw, ImageFont
    import imageio.v2 as iio
    fn = '/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf'
    try: F, Fb = ImageFont.truetype(fn, 15), ImageFont.truetype(fn.replace('Sans', 'Sans-Bold'), 20)
    except OSError: F = Fb = ImageFont.load_default()
    W, H, HS = 720, 480, 150; cx, cy = W//2, H//2
    KS = 90 if bilgi.get('alg') == 'kamera' else 0; son_g = None
    xy = lambda q: (cx - q[1]*olcek, cy - q[0]*olcek)            # +x yukarı (drone'un önü), +y sola
    renk = {'DNp01': (200, 30, 30), 'DNp03': (30, 80, 200), 'DNp07': (90, 90, 90)}
    iz = []; kareler = []; T = kayit[-1][0]*1000
    for n, (t, poz, top, komut, g) in enumerate(kayit):
        iz.append(xy(poz)); son_g = g if g is not None else son_g
        if n % adim and n != len(kayit) - 1: continue
        im = Image.new('RGB', (W, H + HS + KS), 'white'); d = ImageDraw.Draw(im)
        for g in range(-6, 7):
            d.line([xy((g, -7)), xy((g, 7))], fill=(235, 235, 235)); d.line([xy((-5, g)), xy((5, g))], fill=(235, 235, 235))
        if len(iz) > 1: d.line(iz, fill=(120, 170, 255), width=2)
        px, py = xy(poz); R = bilgi['R']*olcek; d.ellipse([px-R, py-R, px+R, py+R], outline=(30, 80, 200), width=3)
        d.line([px-R, py-R, px+R, py+R], fill=(30, 80, 200), width=2); d.line([px-R, py+R, px+R, py-R], fill=(30, 80, 200), width=2)
        bx, by = xy(top); r = bilgi['r']*olcek; d.ellipse([bx-r, by-r, bx+r, by+r], fill='black')
        d.text((10, 8), f"t = {t*1000:4.0f} ms   (10× yavaş)   cisim {bilgi['hiz']} m/s, {bilgi['phi']:+.0f}°   k = {bilgi['k']}", font=F, fill='black')
        son = n == len(kayit) - 1
        yazi = f'Karar: {komut}' if komut else 'Karar: GÖREV (bekle)'
        d.text((10, 30), yazi, font=Fb, fill=(0, 140, 60) if komut else (110, 110, 110))
        if son: d.text((10, 56), 'ÇARPIŞMA!' if bilgi['carpti'] else 'KAÇTI ✓', font=Fb, fill=(200, 0, 0) if bilgi['carpti'] else (0, 140, 60))
        d.line([0, H, W, H], fill=(200, 200, 200))
        for m, kk in enumerate([f'{a} {b}' for a in ['DNp01', 'DNp03', 'DNp07'] for b in ['left', 'right']]):
            yy = H + 12 + m*22; d.text((8, yy - 2), kk.replace('left', 'sol').replace('right', 'sağ'), font=F, fill=renk[kk[:5]])
            d.line([120, yy + 8, W - 10, yy + 8], fill=(235, 235, 235))
            for ts in spt[kk][(spt[kk] >= 0) & (spt[kk] <= t*1000)]:
                x = 120 + ts/T*(W - 130); d.line([x, yy, x, yy + 16], fill=renk[kk[:5]], width=2)
        x = 120 + t*1000/T*(W - 130); d.line([x, H + 5, x, H + HS - 5], fill=(200, 0, 0))
        if KS and son_g is not None:
            serit = Image.fromarray(np.concatenate([son_g[0], son_g[1], son_g[2]], 1)).resize((W, KS))
            im.paste(serit, (0, H + HS)); d.text((6, H + HS + 2), 'drone kameraları: sol | ön | sağ', font=F, fill=(200, 0, 0))
        kareler.append(np.array(im))
    kareler += [kareler[-1]]*25
    iio.mimsave(ad, kareler, fps=10, macro_block_size=1)

if __name__ == '__main__':
    import sys, time
    t1 = time.time(); r = deneme(phi=float(sys.argv[1]), hiz=float(sys.argv[2]), k=float(sys.argv[3]))
    print(r, f'{time.time()-t1:.1f}s')
