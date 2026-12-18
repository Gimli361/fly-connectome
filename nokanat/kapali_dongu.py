# Kapalı döngü denemesi: Gazebo (duraklatılmış, 5 ms adım) → algılama → Beyin → PX4 hız komutu
# Senaryo pybullet sürümüyle (drone/drone_kacis.deneme) aynı: φ, hız, ıskalama, uzaklaşan cisim.
import csv, time
from pathlib import Path
import numpy as np
from .beyin import Beyin
from .devre import BAG
from .algilama import kamera_olc, geometrik_olc
from .karar import GOREV, SAG, SOL, FREN_YUKSEL
from .px4_mavlink import kacis_yonu, enu_ned

DT = 0.005
MERKEZ = np.array([0.0, 0.0, 0.24])   # base_link, model çerçevesinde (x500_base pozu)


def deneme(g, px4, phi=60, hiz=10, k=12, algilama='geometri', tohum=1, bag=BAG, kacirma=0.0, uzaklas=False,
           r=0.10, R_drone=0.15, theta_bas=2.0, genisleme=True, esik_gen=3, tau_thd=0.02, kayit_yolu=None, sure=None,
           kacis='yan', ivme_ff=0.0, ivme_ff_z=6.0, yanal_hiz=4.0, yukselis=3.0, kural=None):
    """g: Gazebo, px4: PX4Mavlink (drone havada, offboard'da). Dönen: özet dict.
    phi: geliş yönü (derece, + = drone'un solu); kacirma: ıskalama (m); uzaklas: cisim yandan başlayıp uzaklaşır.
    kacis: 'yan' (gövdenin tam sağı/solu) | 'dik' (tehdidin görüş doğrultusuna dik, beynin seçtiği tarafa);
           '+yukari' eki (ör. 'dik+yukari'): aynı anda yukarı itki (yukselis m/s, ivme_ff_z m/s²).
    ivme_ff: kaçışın başında ivme ön beslemesi (m/s², 0 = yok); hedef hızın %80'ine ulaşınca kapanır.
    kural: None = beyin karar verir; sayı = basit kural "ham θ > kural (derece) ise tehditten uzağa kaç"
           (az > 15° → SAG, az < −15° → SOL, arası → FREN_YUKSEL). Beyin yine çalışır, spike'ları kaydedilir."""
    beyin = Beyin(bag=bag, tohum=tohum, k=k, genisleme=genisleme, esik_gen=esik_gen, tau_thd=tau_thd,
                  foto_tau=0.010 if algilama == 'kamera' else 0.0)

    # --- hazırlık: drone dursun (sim saatiyle), dünyayı durdur, tehdidi başlangıca koy ---
    px4.oku(); hover_ned = px4.konum.copy(); yaw0 = px4.yaw
    durulmus = otur(g, px4, hover_ned, yaw0) is not None
    g.duraklat()
    kon, Rd = g.drone(); merkez = kon + Rd @ MERKEZ
    psi = np.arctan2(Rd[1, 0], Rd[0, 0])                                    # drone yaw (ENU)
    a = np.radians(phi) + psi
    yon = np.array([np.cos(a), np.sin(a), 0.0]); yanal = np.array([-yon[1], yon[0], 0.0])
    D0 = r/np.tan(np.radians(theta_bas/2))
    if uzaklas: bas, hizv = merkez + yon*1.0, yon*hiz
    else:       bas, hizv = merkez + yon*D0 + yanal*kacirma, -yon*hiz
    g.tehdit_hiz([0, 0, 0]); g.tehdit_konumla(bas)
    px4.konum_sp(hover_ned, yaw0); g.adimla(5); g.hizala()
    g.tehdit_hiz(hizv); time.sleep(0.1)                                     # hız komutu bir sonraki adımda geçerli
    t_sim0 = g.saat
    T = sure or (1.0 if uzaklas else D0/hiz + 0.5)

    d = dict(t=0.0, adim=0, komut=None, t_komut=None, kalan=None, son_uz=None, carpti=False, en_yakin=1e9,
             sp=('konum', hover_ned), duvar=[], gecti=False, son_az=None, yon=None, v_hedef=0.0, ff=False,
             v_yon=0.0, onceki_mz=None, t_ff_bitti=None, son_th=None)
    satirlar = []

    def kaynak(b):
        t_duvar = time.perf_counter()
        if d['adim'] > 0: g.adimla(5)                                       # 5 ms ilerle (PX4 de)
        d['adim'] += 1
        # karar: beyin ya da (kural verilmişse) basit eşik kuralı; ikisi de bir önceki adımın ölçümüne dayanır
        yeni = None
        if d['komut'] is None:
            if kural is None and b.karar is not None:
                yeni, t_k = b.komut, b.t_karar
            elif kural is not None and d['son_th'] is not None and d['son_th'] > kural:
                yeni = SAG if d['son_az'] > 15 else SOL if d['son_az'] < -15 else FREN_YUKSEL
                t_k = d['t'] - DT
        if yeni is not None:
            d['komut'] = yeni; d['t_komut'] = t_k; d['kalan'] = (d['son_uz'] - r - R_drone)/hiz
            mod, yukari = (kacis.split('+')[0], '+yukari' in kacis)
            yatay = kacis_yonu(yeni, Rd, d['son_az'], mod)
            if yeni == FREN_YUKSEL:
                v_vek, a_vek = yatay*yukselis, yatay*ivme_ff
            else:   # yatay kaçış; '+yukari' ile aynı anda yukarı itki (yatış beklemeden başlar)
                up = np.array([0.0, 0.0, 1.0])
                v_vek = yatay*yanal_hiz + (up*yukselis if yukari else 0)
                a_vek = yatay*ivme_ff + (up*ivme_ff_z if yukari else 0)
            d['v_vek'], d['a_vek'] = v_vek, a_vek
            d['yon'] = v_vek/np.linalg.norm(v_vek); d['v_hedef'] = float(np.linalg.norm(v_vek))
            d['ff'] = ivme_ff > 0; d['sp'] = ('kacis', None)
        if d['sp'][0] == 'konum':
            px4.konum_sp(hover_ned, yaw0)
        else:   # kaçış: hız + (hedef hızın %80'ine kadar) ivme ön beslemesi
            if d['ff'] and d['v_yon'] >= 0.8*d['v_hedef']: d['ff'] = False; d['t_ff_bitti'] = d['t']
            a = enu_ned(d['a_vek']) if d['ff'] else np.zeros(3)
            px4.hiz_sp(enu_ned(d['v_vek']), yaw0, a)
        if d['adim'] % 100 == 0: px4.kalp(0); px4.oku()
        # gerçek konumlar
        kon, R = g.drone(); tp = g.tehdit(); mz = kon + R @ MERKEZ
        uz = np.linalg.norm(tp - mz); d['en_yakin'] = min(d['en_yakin'], uz)
        if d['onceki_mz'] is not None and d['yon'] is not None: d['v_yon'] = float((mz - d['onceki_mz'])/DT @ d['yon'])
        d['onceki_mz'] = mz
        t = d['t']
        if uz < r + R_drone: d['carpti'] = True; return None
        if t >= T - 1e-9: return None
        if not uzaklas and (tp - mz) @ hizv > 0 and uz > 1.0: d['gecti'] = True; return None
        # algılama
        if algilama == 'kamera':
            th, az, el, _ = kamera_olc(g.kare_bekle())
        else:
            th, az, el, _ = geometrik_olc(kon, R, tp, r)
        # kayıt (10 ms)
        if kayit_yolu is not None and d['adim'] % 2 == 1:
            sp = b.spike_zamanlari(); rpy = _rpy(R)
            satirlar.append(dict(t=round(t, 4), dx=mz[0], dy=mz[1], dz=mz[2], roll=rpy[0], pitch=rpy[1], yaw=rpy[2],   # d*: ağırlık merkezi
                                 tx=tp[0], ty=tp[1], tz=tp[2], uzaklik=uz, theta=th, az=az, el=el, komut=d['komut'] or GOREV,
                                 **{f'n_{kk}': int((v > b.t0).sum()) for kk, v in sp.items()}))
        d['son_uz'] = uz; d['son_az'] = az; d['son_th'] = th; d['t'] += DT
        d['duvar'].append(time.perf_counter() - t_duvar)
        return th, az, el

    t_bas = time.perf_counter()
    beyin.calistir(kaynak, sure_max=T + 1.0)
    sure_duvar = time.perf_counter() - t_bas
    # karar son adımda çıktıysa da kaydet
    if beyin.karar is not None and d['komut'] is None:
        d['komut'] = beyin.komut; d['t_komut'] = beyin.t_karar; d['kalan'] = (d['son_uz'] - r - R_drone)/hiz

    # --- kapanış: tehdidi sakla, drone'u bulunduğu yerde tut, dünyayı serbest bırak ---
    g.tehdit_sakla(); g.adimla(5)
    px4.oku(); px4.konum_sp(px4.konum, yaw0)
    g.duraklat(False)
    px4.bekle_konumda(px4.konum, 1.0, yaw0)

    if kayit_yolu is not None and satirlar:
        kayit_yolu = Path(kayit_yolu); kayit_yolu.parent.mkdir(parents=True, exist_ok=True)
        with open(kayit_yolu, 'w', newline='', encoding='utf-8') as f:
            w = csv.DictWriter(f, fieldnames=list(satirlar[0])); w.writeheader(); w.writerows(satirlar)

    duvar = np.array(d['duvar'])*1000
    return dict(phi=phi, hiz=hiz, k=k, algilama=algilama, tohum=tohum, kacirma=kacirma, uzaklas=uzaklas,
                kacis=kacis, ivme_ff=ivme_ff, yanal_hiz=yanal_hiz, kural=kural, durulmus=durulmus,
                ff_sure_ms=None if d['t_ff_bitti'] is None or d['t_komut'] is None else (d['t_ff_bitti'] - d['t_komut'])*1000,
                komut=d['komut'], t_komut=d['t_komut'], kalan_ms=None if d['kalan'] is None else d['kalan']*1000,
                carpti=d['carpti'], en_yakin_m=d['en_yakin'], adim_sayisi=len(duvar),
                adim_duvar_ms_medyan=float(np.median(duvar)) if len(duvar) else None, sure_duvar_s=sure_duvar,
                **{f'n_{kk}': v for kk, v in beyin.spike_sayilari().items()})


def otur(g, px4, hover_ned, yaw, sure=1.0, v_esik=0.05, aci_esik=1.0, zaman_asimi=60.0):
    """Konum setpoint'i gönderirken, drone `sure` s (sim) boyunca hız < v_esik ve |roll|,|pitch| < aci_esik olana dek bekle."""
    g.duraklat(False); t0 = time.monotonic(); onceki = None; sakin_bas = None
    while time.monotonic() - t0 < zaman_asimi:
        px4.oku(); px4.kalp(); px4.konum_sp(hover_ned, yaw)
        kon, R = g.drone(); ts = g.saat; mz = kon + R @ MERKEZ; rpy = _rpy(R)
        if onceki is not None and ts > onceki[0]:
            v = np.linalg.norm(mz - onceki[1])/(ts - onceki[0])
            if v < v_esik and abs(rpy[0]) < aci_esik and abs(rpy[1]) < aci_esik:
                sakin_bas = sakin_bas or ts
                if ts - sakin_bas >= sure: return ts
            else: sakin_bas = None
        onceki = (ts, mz); time.sleep(0.05)
    print(f'uyarı: drone {zaman_asimi:.0f} s içinde durulmadı, deneme yine de başlıyor', flush=True)
    return None


def _rpy(R):
    """Dönme matrisi → (roll, pitch, yaw) derece."""
    return (np.degrees(np.arctan2(R[2, 1], R[2, 2])), np.degrees(-np.arcsin(np.clip(R[2, 0], -1, 1))),
            np.degrees(np.arctan2(R[1, 0], R[0, 0])))
