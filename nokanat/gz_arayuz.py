# Gazebo (gz-transport13) arayüzü: kamera görüntüleri, gerçek konumlar, simülasyon saati, tehdit hareketi
import os
os.environ.setdefault('PROTOCOL_BUFFERS_PYTHON_IMPLEMENTATION', 'python')   # gz-msgs10 (protobuf 3) + MAVSDK (protobuf 7)
import threading, time
import numpy as np
from gz.transport13 import Node
from gz.msgs10.image_pb2 import Image
from gz.msgs10.pose_pb2 import Pose
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.twist_pb2 import Twist
from gz.msgs10.clock_pb2 import Clock

KAMERALAR = ['sol', 'on', 'sag']


def _zaman(st):
    return st.sec + st.nsec*1e-9


def quat_R(w, x, y, z):
    """Birim kuaterniyon → dönme matrisi (gövde → dünya)."""
    return np.array([[1 - 2*(y*y + z*z), 2*(x*y - w*z), 2*(x*z + w*y)],
                     [2*(x*y + w*z), 1 - 2*(x*x + z*z), 2*(y*z - w*x)],
                     [2*(x*z - w*y), 2*(y*z + w*x), 1 - 2*(x*x + y*y)]])


class Gazebo:
    """Dünya ENU (x doğu, y kuzey, z yukarı); gövde FLU (x ileri, y sol, z yukarı)."""

    def __init__(self, dunya='nokanat', drone='x500_nokanat_0', tehdit='tehdit'):
        self.dunya, self.drone_ad, self.tehdit_ad = dunya, drone, tehdit
        self.node = Node(); self.kilit = threading.Lock()
        self.kare = {}          # ad → (sim zamanı, HxWx3 uint8)
        self.kare_sayisi = {k: 0 for k in KAMERALAR}
        self.pozlar = {}        # model adı → (konum, R)
        self.saat = None        # simülasyon zamanı (s)
        for k in KAMERALAR:
            self.node.subscribe(Image, f'/nokanat/kamera/{k}', self._kamera_cb(k))
        self.node.subscribe(Pose_V, f'/world/{dunya}/dynamic_pose/info', self._poz_cb)
        self.node.subscribe(Clock, f'/world/{dunya}/clock', self._saat_cb)
        self.tehdit_pub = self.node.advertise('/nokanat/tehdit/cmd_vel', Twist)

    # ---------- abonelikler ----------
    def _kamera_cb(self, ad):
        def cb(m):
            img = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step)[:, :m.width*3].reshape(m.height, m.width, 3)
            with self.kilit:
                self.kare[ad] = (_zaman(m.header.stamp), img); self.kare_sayisi[ad] += 1
        return cb

    def _poz_cb(self, m):
        p = {}
        for q in m.pose:
            if q.name in (self.drone_ad, self.tehdit_ad):
                o = q.orientation
                p[q.name] = (np.array([q.position.x, q.position.y, q.position.z]), quat_R(o.w, o.x, o.y, o.z))
        with self.kilit: self.pozlar.update(p)

    def _saat_cb(self, m):
        self.saat = _zaman(m.sim)

    # ---------- okuma ----------
    def drone(self):
        """(konum, R) — gerçek (ground truth)."""
        return self.pozlar.get(self.drone_ad)

    def tehdit(self):
        p = self.pozlar.get(self.tehdit_ad)
        return None if p is None else p[0]

    def goruntuler(self, en_erken=None):
        """Üç kameranın son kareleri {ad: img}; en_erken verilirse tüm kareler o sim zamanından yeni olmalı, değilse None."""
        with self.kilit:
            if len(self.kare) < 3: return None
            if en_erken is not None and min(t for t, _ in self.kare.values()) < en_erken: return None
            return {k: self.kare[k][1] for k in KAMERALAR}

    def kare_zamani(self):
        with self.kilit:
            return min(t for t, _ in self.kare.values()) if len(self.kare) == 3 else None

    def bekle(self, kosul, zaman_asimi=10.0, adim=0.002):
        t0 = time.monotonic()
        while time.monotonic() - t0 < zaman_asimi:
            r = kosul()
            if r is not None and r is not False: return r
            time.sleep(adim)
        raise TimeoutError('Gazebo verisi gelmedi (PX4 + nokanat dünyası açık mı?)')

    # ---------- tehdit ----------
    def tehdit_konumla(self, xyz):
        """Tehdidi dünya konumuna ışınla (hız komutunu sıfırlamaz)."""
        p = Pose(); p.name = self.tehdit_ad
        p.position.x, p.position.y, p.position.z = map(float, xyz); p.orientation.w = 1.0
        ok, cevap = self.node.request(f'/world/{self.dunya}/set_pose', p, Pose, Boolean, 1000)
        if not (ok and cevap.data): raise RuntimeError('set_pose başarısız')

    def tehdit_hiz(self, v):
        """Tehdide dünya ekseninde sabit hız (m/s) — yönelimi birim olduğu için gövde = dünya."""
        t = Twist(); t.linear.x, t.linear.y, t.linear.z = map(float, v)
        self.tehdit_pub.publish(t)

    def tehdit_sakla(self):
        self.tehdit_hiz([0, 0, 0]); self.tehdit_konumla([0, 0, -5])
