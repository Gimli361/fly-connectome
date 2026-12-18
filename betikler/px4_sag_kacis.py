# Aşama 2b kabul: kalk → 2 s bekle → elle SAG → 3 m sağa kaç → konum CSV
# Önce WSL'de PX4 açık olmalı: cd ~/PX4-Autopilot && make px4_sitl gz_x500
# Çalıştır: ~/nokanat-venv/bin/python betikler/px4_sag_kacis.py
import asyncio, sys
from pathlib import Path
import numpy as np

KOK = Path(__file__).resolve().parents[1]; sys.path.insert(0, str(KOK))
from nokanat.px4_kontrol import PX4Kontrol
from nokanat.karar import SAG


async def main():
    k = PX4Kontrol()
    print('bağlanıyor...'); await k.baglan(); print('bağlandı')
    try:
        await k.kalk(2.0); print(f'kalktı, irtifa {-k.konum[2]:.2f} m')
        await k.offboard_basla(); await k.gorev(0.0); print('offboard, havada bekliyor')
        await asyncio.sleep(2.0)
        bas = k.konum.copy(); t0 = k.zaman()
        await k.kacis(SAG); print('komut: SAG')
        ok = await k.kacis_tamamla(3.0)
        print(f'3 m sağa: {"tamam" if ok else "YETİŞMEDİ"} ({k.zaman() - t0:.2f} s)')
        await asyncio.sleep(2.0)   # dursun, sapmayı gör
        fark = k.konum - bas; y = np.radians(k.kacis_yaw)
        print(f'son konum farkı: sağa {fark @ np.array([-np.sin(y), np.cos(y), 0]):.2f} m, '
              f'ileri {fark @ np.array([np.cos(y), np.sin(y), 0]):.2f} m, irtifa değişimi {-fark[2]:+.2f} m')
    finally:
        await k.inis(); print('indi')
        k.csv_yaz(KOK / 'sonuclar' / 'px4_sag_kacis.csv'); print(f'{len(k.kayit)} satır → sonuclar/px4_sag_kacis.csv')
        await k.kapat()


if __name__ == '__main__':
    asyncio.run(main())
