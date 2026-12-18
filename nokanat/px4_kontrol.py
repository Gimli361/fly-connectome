# PX4 bağlantısı (MAVSDK-Python 3.x): bağlan, kalk, offboard, görev hızı, kaçış komutu → hız setpoint'i
import asyncio, csv, time
from pathlib import Path
import numpy as np
from mavsdk import System
from mavsdk.offboard import OffboardError, VelocityBodyYawspeed, PositionNedYaw
from .karar import SAG, SOL, FREN_YUKSEL, GOREV


class PX4Kontrol:
    """Hız komutları gövde ekseninde (ileri, sağ, aşağı). Konum NED (kuzey, doğu, aşağı), PX4 kestirimi."""

    def __init__(self, adres='udpin://0.0.0.0:14540', yanal_hiz=4.0, yukselis=3.0, kayit_hz=50):
        self.adres, self.yanal_hiz, self.yukselis, self.kayit_hz = adres, yanal_hiz, yukselis, kayit_hz
        self.drone = System()
        self.konum = self.hiz = None; self.roll = self.pitch = self.yaw = 0.0
        self.komut, self.ileri = GOREV, 0.0
        self.kayit = []; self.t_bas = time.monotonic(); self._gorevler = []
        self.kacis_bas = None; self.kacis_yaw = 0.0

    def zaman(self):
        return time.monotonic() - self.t_bas

    # ---------- bağlantı ve telemetri ----------
    async def baglan(self, zaman_asimi=60):
        await self.drone.connect(system_address=self.adres)
        async def bekle():
            async for d in self.drone.core.connection_state():
                if d.is_connected: break
            async for h in self.drone.telemetry.health():
                if h.is_global_position_ok and h.is_home_position_ok and h.is_local_position_ok: break
        await asyncio.wait_for(bekle(), zaman_asimi)
        for f in (self.drone.telemetry.set_rate_position_velocity_ned, self.drone.telemetry.set_rate_attitude_euler):
            try: await f(self.kayit_hz)
            except Exception as e: print('uyarı: telemetri hızı ayarlanamadı:', e)
        self._gorevler = [asyncio.create_task(self._aci_dinle()), asyncio.create_task(self._konum_dinle())]
        while self.konum is None: await asyncio.sleep(0.01)

    async def _aci_dinle(self):
        async for a in self.drone.telemetry.attitude_euler():
            self.roll, self.pitch, self.yaw = a.roll_deg, a.pitch_deg, a.yaw_deg

    async def _konum_dinle(self):
        async for pv in self.drone.telemetry.position_velocity_ned():
            p, v = pv.position, pv.velocity
            self.konum = np.array([p.north_m, p.east_m, p.down_m])
            self.hiz = np.array([v.north_m_s, v.east_m_s, v.down_m_s])
            self.kayit.append(dict(t=round(self.zaman(), 4), n=p.north_m, e=p.east_m, d=p.down_m,
                                   vn=v.north_m_s, ve=v.east_m_s, vd=v.down_m_s,
                                   roll=self.roll, pitch=self.pitch, yaw=self.yaw, komut=self.komut))

    # ---------- uçuş ----------
    async def kalk(self, irtifa=2.0, zaman_asimi=30):
        assert 1.5 <= irtifa <= 2.5, 'irtifa 1,5–2,5 m olmalı'
        await self.drone.action.set_takeoff_altitude(irtifa)
        await self.drone.action.arm()
        await self.drone.action.takeoff()
        t0 = self.zaman()
        while -self.konum[2] < 0.95*irtifa:
            if self.zaman() - t0 > zaman_asimi: raise TimeoutError('kalkış tamamlanmadı')
            await asyncio.sleep(0.05)
        await asyncio.sleep(1.0)   # otursun

    async def offboard_basla(self):
        await self._hiz_gonder()   # önce setpoint akışı, sonra mod geçişi
        try: await self.drone.offboard.start()
        except OffboardError as e: raise RuntimeError(f'offboard başlamadı: {e._result.result}')

    async def _hiz_gonder(self):
        sag, asagi = {SAG: (self.yanal_hiz, 0.0), SOL: (-self.yanal_hiz, 0.0),
                      FREN_YUKSEL: (0.0, -self.yukselis)}.get(self.komut, (0.0, 0.0))
        ileri = 0.0 if self.komut == FREN_YUKSEL else self.ileri
        await self.drone.offboard.set_velocity_body(VelocityBodyYawspeed(ileri, sag, asagi, 0.0))

    async def gorev(self, ileri=0.0):
        """Görev: ileri sabit hız (m/s); 0 = havada bekle."""
        self.komut, self.ileri = GOREV, ileri
        await self._hiz_gonder()

    async def kacis(self, komut):
        """Karar → hız: SAG/SOL ±yanal_hiz gövde y, FREN_YUKSEL ileri 0 + yukarı."""
        self.komut = komut; self.kacis_bas = self.konum.copy(); self.kacis_yaw = self.yaw
        await self._hiz_gonder()

    def kacis_yonu(self):
        """Kaçış başındaki yaw'a göre komut yönü (NED birim vektör)."""
        y = np.radians(self.kacis_yaw)
        sag = np.array([-np.sin(y), np.cos(y), 0.0])   # NED'de gövdenin sağı
        return {SAG: sag, SOL: -sag, FREN_YUKSEL: np.array([0.0, 0.0, -1.0])}.get(self.komut, np.zeros(3))

    def kacis_mesafesi(self):
        """Kaçış başından beri komut yönünde alınan yol (m)."""
        if self.kacis_bas is None: return 0.0
        return float((self.konum - self.kacis_bas) @ self.kacis_yonu())

    async def kacis_tamamla(self, mesafe=3.0, zaman_asimi=5.0, a_fren=3.0):
        """Komut yönünde `mesafe` gidip orada dur. Fren mesafesi (v²/2a) kalınca hedef noktaya
        konum setpoint'i verilir, PX4 orada durdurur. Dönen: hedefe ulaşıldı mı."""
        yon = self.kacis_yonu(); hedef = self.kacis_bas + yon*mesafe; t0 = self.zaman()
        while self.zaman() - t0 < zaman_asimi:
            v = max(float(self.hiz @ yon), 0.0)
            if self.kacis_mesafesi() >= mesafe - v*v/(2*a_fren): break
            await asyncio.sleep(0.01)
        await self.drone.offboard.set_position_ned(PositionNedYaw(*map(float, hedef), float(self.kacis_yaw)))
        while np.linalg.norm(self.hiz) > 0.2 and self.zaman() - t0 < zaman_asimi + 5:
            await asyncio.sleep(0.02)
        return self.kacis_mesafesi() >= 0.9*mesafe

    async def inis(self, zaman_asimi=30):
        try: await self.drone.offboard.stop()
        except OffboardError: pass
        await self.drone.action.land()
        async def bekle():
            async for havada in self.drone.telemetry.in_air():
                if not havada: break
        try: await asyncio.wait_for(bekle(), zaman_asimi)
        except asyncio.TimeoutError: print('uyarı: iniş zaman aşımı')

    def csv_yaz(self, yol):
        yol = Path(yol); yol.parent.mkdir(parents=True, exist_ok=True)
        with open(yol, 'w', newline='', encoding='utf-8') as f:
            w = csv.DictWriter(f, fieldnames=list(self.kayit[0])); w.writeheader(); w.writerows(self.kayit)

    async def kapat(self):
        for g in self._gorevler: g.cancel()
        await asyncio.gather(*self._gorevler, return_exceptions=True)
        self.drone._stop_mavsdk_server()   # yoksa süreç kapanmıyor
