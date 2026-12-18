# Drone'un "gözü": 3 sanal kamera (sol, ön, sağ; toplam ±135° yatay görüş).
# Siyah piksellerden cismin açısal boyutu (θ) ve yönü (azimut, yükseklik) ölçülür.
import numpy as np, pybullet as p

W, H, VFOV = 160, 120, 75.0                      # piksel, dikey görüş açısı (derece)
HFOV = 2*np.degrees(np.arctan(np.tan(np.radians(VFOV/2))*W/H))   # ≈ 91°
KAM_YAW = [90.0, 0.0, -90.0]                      # sol, ön, sağ (gövdeye göre)
ESIK = 60                                         # bu değerden koyu piksel = cisim

# Her pikselin gövde koordinatındaki ışın yönü ve kapladığı katı açı (bir kez hesaplanır)
tx, ty = np.tan(np.radians(HFOV/2)), np.tan(np.radians(VFOV/2))
u = ((np.arange(W) + 0.5)/W*2 - 1)*tx; v = (1 - (np.arange(H) + 0.5)/H*2)*ty
U, V = np.meshgrid(u, v)                           # U: sağa, V: yukarı
norm = np.sqrt(1 + U**2 + V**2)
OMEGA = (2*tx/W)*(2*ty/H)/norm**3                  # piksel katı açısı (sr)
ISIN, MASKE = [], []
for yaw in KAM_YAW:
    a = np.radians(yaw); ileri = np.array([np.cos(a), np.sin(a), 0]); sol = np.array([-np.sin(a), np.cos(a), 0])
    r = (ileri[None, None]*1 - sol[None, None]*U[..., None] + np.array([0, 0, 1])[None, None]*V[..., None])/norm[..., None]
    ISIN.append(r)
    az = np.degrees(np.arctan2(r[..., 1], r[..., 0]))
    MASKE.append(np.abs((az - yaw + 180) % 360 - 180) <= 45)   # çakışan bölgeyi tek kameraya ver

PROJ = p.computeProjectionMatrixFOV(VFOV, W/H, 0.03, 50)

def bak(cli, poz, quat):
    """Kameraları çek, cismi ölç. Döndürür: (theta_derece, azimut, yükseklik, görüntüler)."""
    R = np.array(p.getMatrixFromQuaternion(quat)).reshape(3, 3)
    toplam_om, yon, goruntu = 0.0, np.zeros(3), []
    for yaw, isin, maske in zip(KAM_YAW, ISIN, MASKE):
        a = np.radians(yaw); ileri = R @ np.array([np.cos(a), np.sin(a), 0]); yukari = R @ np.array([0, 0, 1])
        goz = poz + ileri*0.06
        vm = p.computeViewMatrix(goz.tolist(), (goz + ileri).tolist(), yukari.tolist(), physicsClientId=cli)
        img = np.reshape(p.getCameraImage(W, H, vm, PROJ, renderer=p.ER_TINY_RENDERER, physicsClientId=cli)[2], (H, W, 4))[..., :3]
        goruntu.append(img.astype(np.uint8))
        koyu = (img.mean(-1) < ESIK) & maske
        if koyu.any():
            om = OMEGA[koyu]; toplam_om += om.sum(); yon += (isin[koyu]*om[:, None]).sum(0)
    if toplam_om == 0: return 0.0, 0.0, 0.0, goruntu
    theta = 2*np.degrees(np.arccos(max(1 - toplam_om/(2*np.pi), -1)))   # Ω = 2π(1 − cos(θ/2))
    yon /= np.linalg.norm(yon)
    return theta, np.degrees(np.arctan2(yon[1], yon[0])), np.degrees(np.arcsin(yon[2])), goruntu
