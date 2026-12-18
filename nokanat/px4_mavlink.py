# PX4 bağlantısı (pymavlink, senkron). Kapalı döngü için: Gazebo duraklatılıp 5 ms'lik adımlarla ilerlerken
# PX4 de (lockstep) bekler; MAVSDK'nın duvar saati bağlantı zaman aşımı burada sorun çıkarır, pymavlink'te yok.
import os, time
os.environ.setdefault('MAVLINK20', '1')
import numpy as np
from pymavlink import mavutil
from .karar import SAG, SOL, FREN_YUKSEL

M = mavutil.mavlink
MASKE_KONUM = 2552   # yalnız konum + yaw
MASKE_HIZ = 2503     # yalnız hız + yaw
MASKE_HIZ_IVME = 2055  # hız + ivme ön beslemesi + yaw
PX4_OFFBOARD = 6

# Çevik profil (yalnız arayüz: biyolojiye dokunmaz). x500 itme/ağırlık ≈ 1,75 → irtifa korunarak en fazla ~55° yatış.
CEVIK = {'MPC_TILTMAX_AIR': 60.0,     # varsayılan 45°
         'MC_ROLLRATE_MAX': 720.0,    # varsayılan 220°/s
         'MC_PITCHRATE_MAX': 720.0,   # varsayılan 220°/s
         'MC_ROLL_P': 9.0,            # varsayılan 4 (açı hatası → açısal hız; τ 0,25 s → 0,11 s)
         'MC_PITCH_P': 9.0}           # varsayılan 4
VARSAYILAN = {'MPC_TILTMAX_AIR': 45.0, 'MC_ROLLRATE_MAX': 220.0, 'MC_PITCHRATE_MAX': 220.0, 'MC_ROLL_P': 4.0, 'MC_PITCH_P': 4.0,
              'MPC_XY_VEL_P_ACC': 1.8}


def enu_ned(v):
    """Gazebo dünya ENU → PX4 yerel NED."""
    return np.array([v[1], v[0], -v[2]])


class PX4Mavlink:
    def __init__(self, adres='udpin:0.0.0.0:14540'):
        self.adres = adres; self.m = None
        self.konum = self.hiz = None; self.yaw = 0.0          # NED, radyan
        self.mod = None; self.silahli = False; self._son_kalp = 0.0

    # ---------- bağlantı ----------
    def baglan(self, zaman_asimi=60):
        self.m = mavutil.mavlink_connection(self.adres, source_system=245, source_component=190)
        hb = self.m.wait_heartbeat(timeout=zaman_asimi)
        if hb is None: raise TimeoutError('PX4 heartbeat gelmedi')
        for mid in (M.MAVLINK_MSG_ID_LOCAL_POSITION_NED, M.MAVLINK_MSG_ID_ATTITUDE):
            self.komut(M.MAV_CMD_SET_MESSAGE_INTERVAL, mid, 20000, bekle=False)   # 50 Hz
        t0 = time.monotonic()
        while self.konum is None:
            self.oku(); self.kalp(); time.sleep(0.01)
            if time.monotonic() - t0 > zaman_asimi: raise TimeoutError('konum gelmedi')

    def oku(self):
        """Bekleyen mesajları işle (bloklamaz)."""
        while True:
            msg = self.m.recv_match(blocking=False)
            if msg is None: return
            t = msg.get_type()
            if t == 'LOCAL_POSITION_NED':
                self.konum = np.array([msg.x, msg.y, msg.z]); self.hiz = np.array([msg.vx, msg.vy, msg.vz])
            elif t == 'ATTITUDE':
                self.yaw = msg.yaw
            elif t == 'HEARTBEAT' and msg.get_srcSystem() == self.m.target_system and msg.type != M.MAV_TYPE_GCS:
                self.mod = (msg.custom_mode >> 16) & 0xFF; self.silahli = bool(msg.base_mode & M.MAV_MODE_FLAG_SAFETY_ARMED)

    def kalp(self, aralik=0.5):
        """GCS heartbeat (duvar saatiyle en fazla `aralik` s'de bir)."""
        if time.monotonic() - self._son_kalp >= aralik:
            self.m.mav.heartbeat_send(M.MAV_TYPE_GCS, M.MAV_AUTOPILOT_INVALID, 0, 0, 0); self._son_kalp = time.monotonic()

    def komut(self, cmd, p1=0, p2=0, p3=0, p4=0, p5=0, p6=0, p7=0, bekle=True, zaman_asimi=5.0):
        self.m.mav.command_long_send(self.m.target_system, self.m.target_component, cmd, 0, p1, p2, p3, p4, p5, p6, p7)
        if not bekle: return None
        t0 = time.monotonic()
        while time.monotonic() - t0 < zaman_asimi:
            ack = self.m.recv_match(type='COMMAND_ACK', blocking=True, timeout=0.1)
            if ack is not None and ack.command == cmd: return ack.result
        return None

    # ---------- setpoint ----------
    def konum_sp(self, ned, yaw=None):
        self.m.mav.set_position_target_local_ned_send(0, self.m.target_system, self.m.target_component, M.MAV_FRAME_LOCAL_NED,
                                                      MASKE_KONUM, *map(float, ned), 0, 0, 0, 0, 0, 0, float(self.yaw if yaw is None else yaw), 0)

    def hiz_sp(self, v_ned, yaw=None, ivme_ned=None):
        """Hız setpoint'i; ivme_ned verilirse ivme ön beslemesi (PX4 hız kontrolcüsünün çıktısına eklenir)."""
        maske, a = (MASKE_HIZ, (0, 0, 0)) if ivme_ned is None else (MASKE_HIZ_IVME, tuple(map(float, ivme_ned)))
        self.m.mav.set_position_target_local_ned_send(0, self.m.target_system, self.m.target_component, M.MAV_FRAME_LOCAL_NED,
                                                      maske, 0, 0, 0, *map(float, v_ned), *a, float(self.yaw if yaw is None else yaw), 0)

    # ---------- parametreler ----------
    def parametre(self, ad, zaman_asimi=3.0):
        self.m.mav.param_request_read_send(self.m.target_system, self.m.target_component, ad.encode(), -1)
        return self._param_bekle(ad, zaman_asimi)

    def parametre_ayarla(self, degerler, zaman_asimi=3.0):
        """{ad: değer} ayarla (float parametreler). Dönen: eski değerler."""
        eski = {}
        for ad, v in degerler.items():
            eski[ad] = self.parametre(ad)
            self.m.mav.param_set_send(self.m.target_system, self.m.target_component, ad.encode(), float(v), M.MAV_PARAM_TYPE_REAL32)
            yeni = self._param_bekle(ad, zaman_asimi)
            if yeni is None or abs(yeni - v) > 1e-3: raise RuntimeError(f'{ad} ayarlanamadı ({yeni})')
        return eski

    def _param_bekle(self, ad, zaman_asimi):
        t0 = time.monotonic()
        while time.monotonic() - t0 < zaman_asimi:
            p = self.m.recv_match(type='PARAM_VALUE', blocking=True, timeout=0.1)
            if p is not None and p.param_id.rstrip('\x00') == ad: return p.param_value
        return None

    # ---------- uçuş ----------
    def kalk(self, irtifa=2.0, zaman_asimi=120):
        """Offboard konum setpoint'iyle kalkış (serbest akan simülasyonda)."""
        assert 1.5 <= irtifa <= 2.5
        self.oku(); hedef = np.array([self.konum[0], self.konum[1], -irtifa]); yaw = self.yaw
        t0 = time.monotonic(); son = 0.0
        while time.monotonic() - t0 < zaman_asimi:
            self.oku(); self.kalp(); self.konum_sp(hedef, yaw)
            if time.monotonic() - son > 1.0 and time.monotonic() - t0 > 1.0:   # önce setpoint akışı, sonra mod + arm
                son = time.monotonic()
                if self.mod != PX4_OFFBOARD: self.komut(M.MAV_CMD_DO_SET_MODE, M.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, PX4_OFFBOARD, bekle=False)
                elif not self.silahli: self.komut(M.MAV_CMD_COMPONENT_ARM_DISARM, 1, bekle=False)
            if self.silahli and abs(self.konum[2] - hedef[2]) < 0.1 and np.linalg.norm(self.hiz) < 0.2:
                return hedef
            time.sleep(0.02)
        raise TimeoutError(f'kalkış tamamlanmadı (mod={self.mod}, silahlı={self.silahli}, konum={self.konum})')

    def bekle_konumda(self, hedef, sure, yaw=None):
        """Duvar saatiyle `sure` s boyunca konum setpoint'i gönder."""
        t0 = time.monotonic()
        while time.monotonic() - t0 < sure:
            self.oku(); self.kalp(); self.konum_sp(hedef, yaw); time.sleep(0.02)

    def inis(self):
        self.komut(M.MAV_CMD_NAV_LAND, bekle=False)

    def kapat(self):
        if self.m is not None: self.m.close()


def kacis_hizi(komut, drone_R, yanal=4.0, yukari=3.0):
    """Kaçış komutu → NED hız (tam yana). drone_R: Gazebo gövde→dünya (FLU→ENU)."""
    return enu_ned(kacis_yonu(komut, drone_R, mod='yan')*(yukari if komut == FREN_YUKSEL else yanal))


def kacis_yonu(komut, drone_R, az=None, mod='dik'):
    """Kaçış yönü (ENU birim vektör).
    yan: gövdenin tam sağı/solu. dik: tehdidin görüş doğrultusuna (az, + = sol) dik, beynin seçtiği tarafa
    (SAG → gövdenin sağına düşen dik, SOL → soluna düşen). FREN_YUKSEL: yukarı."""
    if komut == FREN_YUKSEL: return np.array([0.0, 0.0, 1.0])
    if mod.startswith('dik') and az is not None:
        a = np.radians(az); adaylar = [a - np.pi/2, a + np.pi/2]
        b = min(adaylar, key=lambda x: np.sin(x)) if komut == SAG else max(adaylar, key=lambda x: np.sin(x))
        govde = np.array([np.cos(b), np.sin(b), 0.0])
    else:
        govde = np.array([0.0, -1.0 if komut == SAG else 1.0, 0.0])
    psi = np.arctan2(drone_R[1, 0], drone_R[0, 0]); c, s = np.cos(psi), np.sin(psi)
    return np.array([c*govde[0] - s*govde[1], s*govde[0] + c*govde[1], 0.0])
