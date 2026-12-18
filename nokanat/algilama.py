# Algılama: tehdidin açısal boyutu θ ve yönü (az: + = sol, el: + = yukarı), gövde ekseninde
# geometrik: gerçek konumlardan (karşılaştırma için); kamera: 3 kameranın koyu pikselleri, katı açı yöntemi (drone/kamera.py)
import numpy as np

W, H, VFOV = 160, 120, 75.0                                        # piksel, dikey görüş açısı (derece)
HFOV = 2*np.degrees(np.arctan(np.tan(np.radians(VFOV/2))*W/H))      # ≈ 91,3° (SDF: 1.59363 rad)
KAM_YAW = {'sol': 90.0, 'on': 0.0, 'sag': -90.0}                     # gövdeye göre
GOZ = np.array([0.0, 0.0, 0.64])                                    # kameraların model çerçevesindeki yeri (m, FLU):
                                                                    # base_link model orijininden 0,24 m yukarıda + direk 0,40 m
ESIK = 60                                                           # bu değerden koyu piksel = cisim

# Her pikselin gövde ekseninde ışın yönü ve katı açısı (bir kez)
_tx, _ty = np.tan(np.radians(HFOV/2)), np.tan(np.radians(VFOV/2))
_u = ((np.arange(W) + 0.5)/W*2 - 1)*_tx; _v = (1 - (np.arange(H) + 0.5)/H*2)*_ty
_U, _V = np.meshgrid(_u, _v)                                        # U: sağa, V: yukarı
_norm = np.sqrt(1 + _U**2 + _V**2)
OMEGA = (2*_tx/W)*(2*_ty/H)/_norm**3                               # piksel katı açısı (sr)
ISIN, MASKE = {}, {}
for _ad, _yaw in KAM_YAW.items():
    a = np.radians(_yaw); ileri = np.array([np.cos(a), np.sin(a), 0]); sol = np.array([-np.sin(a), np.cos(a), 0])
    r = (ileri[None, None] - sol[None, None]*_U[..., None] + np.array([0, 0, 1])[None, None]*_V[..., None])/_norm[..., None]
    ISIN[_ad] = r
    az = np.degrees(np.arctan2(r[..., 1], r[..., 0]))
    MASKE[_ad] = np.abs((az - _yaw + 180) % 360 - 180) <= 45       # çakışan bölge tek kameraya


def _yerel_max(a, p):
    """p×p kayan pencere maksimumu (ayrılabilir: önce satır, sonra sütun)."""
    h = p//2; sw = np.lib.stride_tricks.sliding_window_view
    a = sw(np.pad(a, ((0, 0), (h, h)), mode='edge'), p, axis=1).max(-1)
    return sw(np.pad(a, ((h, h), (0, 0)), mode='edge'), p, axis=0).max(-1)


def piksel_agirligi(gri, yontem='kapsama', esik=ESIK, pencere=41, kapi=0.6):
    """Her pikselin cisme ait olma ağırlığı (0–1).
    esik: gri < esik → 1 (kenardaki yarı dolu pikseller sayılmaz → θ küçük çıkar).
    kapsama: yerel arka plana (pencere içi en parlak) göre karanlık oranı; kenar pikselleri kısmen sayılır.
    Büyük karanlık bölgeler (gölge, zemin) kendi yerel arka planlarıyla kıyaslandığından sayılmaz."""
    if yontem == 'esik': return (gri < esik).astype(float)
    bg = np.maximum(_yerel_max(gri, pencere), 1.0)
    w = np.clip(1 - gri/bg, 0, 1)
    w[gri >= kapi*bg] = 0
    return w


def kamera_olc(goruntuler, yontem='kapsama', esik=ESIK):
    """{ad: HxWx3} → (θ derece, az, el, cisim piksel sayısı). Cisim yoksa θ = 0."""
    toplam_om, yon, n = 0.0, np.zeros(3), 0
    for ad, img in goruntuler.items():
        w = piksel_agirligi(img.mean(-1), yontem, esik)*MASKE[ad]
        if w.any():
            om = OMEGA*w; toplam_om += om.sum(); yon += (ISIN[ad]*om[..., None]).sum((0, 1)); n += int((w > 0).sum())
    if toplam_om == 0: return 0.0, 0.0, 0.0, 0
    theta = 2*np.degrees(np.arccos(max(1 - toplam_om/(2*np.pi), -1)))   # Ω = 2π(1 − cos(θ/2))
    yon /= np.linalg.norm(yon)
    return theta, np.degrees(np.arctan2(yon[1], yon[0])), np.degrees(np.arcsin(yon[2])), n


def geometrik_olc(drone_konum, drone_R, tehdit_konum, r=0.10, goz=GOZ):
    """Gerçek konumlardan, kameraların bulunduğu noktadan bakış. Dönen: (θ, az, el, uzaklık)."""
    rel = drone_R.T @ (np.asarray(tehdit_konum) - (drone_konum + drone_R @ goz))   # gövde ekseni
    uz = np.linalg.norm(rel)
    th = np.degrees(2*np.arcsin(min(r/max(uz, r), 1)))
    return th, np.degrees(np.arctan2(rel[1], rel[0])), np.degrees(np.arcsin(rel[2]/uz)), uz


def yon_farki(az1, el1, az2, el2):
    """İki yön arasındaki açı (derece)."""
    a1, e1, a2, e2 = map(np.radians, (az1, el1, az2, el2))
    return np.degrees(np.arccos(np.clip(np.sin(e1)*np.sin(e2) + np.cos(e1)*np.cos(e2)*np.cos(a1 - a2), -1, 1)))
