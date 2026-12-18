# NöroKanat — İlerleme Notları

## Aşama 0 — Ön koşullar ✅ (2026-12-18)

- C: boş alan: ~50,9 GB (temizlik sonrası)
- NVIDIA sürücüsü: 621.24, RTX 3060 Laptop (6 GB)
- WSL: `Ubuntu-22.04` VERSION 2 (varsayılan dağıtım hâlâ `docker-desktop`; komutlarda `-d Ubuntu-22.04` kullan)
- `nvidia-smi` WSL içinden çalışıyor
- OpenGL: `D3D12 (NVIDIA GeForce RTX 3060 Laptop GPU)` → WSLg GPU hızlandırması aktif

## Aşama 1 — PX4 + Gazebo ✅ (2026-12-18)

- PX4-Autopilot 1.18.0~beta1, `~/PX4-Autopilot` (WSL), Gazebo Harmonic
- `make px4_sitl gz_x500` GUI ile açılıyor (headless gerekmedi)
- `commander takeoff` → 2,5 m kalkış, `commander land` → iniş OK
- Sorun: "No connection to the GCS" kalkışı engelledi.
  Çözüm (QGC olmadan): `param set NAV_DLL_ACT 0`, `param set COM_DL_LOSS_T 60`.
  Aşama 2'de MAVSDK bağlanınca GCS sayılacak.

## Aşama 2a — Beyin modülü ✅ (2026-12-18)

- `nokanat/`: `devre.py` (CSV yükleme), `giris.py` (retinotopi, ölçekleme, `GirisIsleyici`),
  `karar.py` (tetik, d, SAG/SOL/FREN_YUKSEL/GOREV), `beyin.py` (`ag_kur`, `Beyin.adim`), `veri/`
- `tests/test_beyin.py` (3 test, ~76 s, Windows Python 3.12 + Brian2 2.10.1):
  - φ = +60° → SAG, φ = −60° → SOL (k=12, 10 m/s, sabit drone)
  - Orijinal `drone/drone_kacis.deneme()` (pybullet yerine sabit drone) ile aynı tohumda birebir:
    karar SAĞ, t_komut = 235 ms, kalan = 312,9 ms, DN spike sayıları aynı
    (pybullet'te hover salınımıyla ≈308 ms)
- Not: Brian2 `numpy` hedefi kullanılıyor (birebirlik için). `cython` hızlandırması Aşama 4'te ayrıca denenecek.

## Aşama 2b — PX4 bağlantısı ✅ (2026-12-18)

- WSL ortamı: `~/nokanat-venv` (Python 3.10, Brian2 2.9.0, MAVSDK 3.17.4).
  `mavsdk` 4.x yeni yerel API getiriyor → `mavsdk<4` sabitlendi.
- `nokanat/px4_kontrol.py`: `PX4Kontrol` — bağlan, kalk (1,5–2,5 m), offboard, `gorev(ileri)`,
  `kacis(SAG/SOL/FREN_YUKSEL)` → gövde hız setpoint'i (±4 m/s yanal, +3 m/s yukarı),
  `kacis_tamamla(3 m)` (fren mesafesinde konum setpoint'ine geçer), 50 Hz konum kaydı → CSV.
- `betikler/px4_sag_kacis.py` → `sonuclar/px4_sag_kacis.csv` (1098 satır, ~47 Hz):
  - kalkış 1,93 m, SAG sonrası 2 m yanala 1,16 s, maks yanal hız 3,5 m/s
  - maks yanal 4,05 m (≈1 m aşma), sonra 3 m hedefe dönüyor; 2 s sonra 2,82 m; irtifa ±0,1 m
- Sorunlar: (1) ilk denemede hız=0 ile durunca 6,1 m'ye kaydı → konum setpoint'iyle durdurma;
  (2) betik bitince süreç kapanmıyordu → `kapat()` MAVSDK sunucusunu durduruyor.
- Çalıştırma (WSL): `cd /mnt/c/Users/mahmu/fly-connectome && ~/nokanat-venv/bin/python betikler/px4_sag_kacis.py`

## Aşama 3 — Tehdit ve kameralar ✅ (2026-12-18)

- Başlatma (WSL): `bash betikler/px4_baslat.sh` → `nokanat` dünyası + `x500_nokanat_0`
  (model/dünya PX4'e sembolik bağla eklenir, PX4 kaynağı değişmez; `PX4_SYS_AUTOSTART=4001`).
- `gz/worlds/nokanat.sdf`: default + `tehdit` küresi (r = 0,10 m, siyah, gölgesiz, çarpışmasız, yerçekimsiz).
  Hareket: `set_pose` ile konumla + `VelocityControl` (`/nokanat/tehdit/cmd_vel`) ile sabit hız.
  Test: 10 m/s komut → ölçülen 10,000 m/s, y/z sapma 0, gecikme ≈ 1 fizik adımı (4 ms).
- `gz/models/x500_nokanat`: x500 + 3 kamera (sol/ön/sağ, 160×120, HFOV 1,59363 rad = 91,3°, VFOV 75°, 200 Hz),
  gövdenin 0,40 m üstünde (pervaneler görüşe girmesin). Model çerçevesinde göz yüksekliği 0,64 m
  (x500_base `base_link` +0,24 m — ilk denemede bu atlandı, yükseklikte sistematik 0,24 m hata verdi).
- Python: gz-msgs10 (protobuf 3) ile MAVSDK (protobuf 7) aynı süreçte → `PROTOCOL_BUFFERS_PYTHON_IMPLEMENTATION=python`
  (`nokanat/__init__.py` ayarlıyor). Venv'e yalnız sistem `gz` paketi bağlandı (`~/.gz_py`, `gz_sistem.pth`).
- `nokanat/gz_arayuz.py` (`Gazebo`: kameralar, gerçek pozlar, sim saati, tehdit), `nokanat/algilama.py`
  (`kamera_olc` — kamera.py katı açı yöntemi; `geometrik_olc`).
- Kabul: `betikler/a3_kamera_dogrulama.py` → `sonuclar/a3_kamera_dogrulama.csv`
  - 3 m, soldan 60°: Δθ = −0,42° (≤ 1°), yön farkı 0,00° (≤ 3°) → **GEÇTİ**
  - 2/3/5 m × 7 açı: azimut hatası ≤ 0,19°, yükseklik ≤ 0,01°; θ sistematik olarak 0,4–0,7° küçük
    (eşik 60 kenardaki yarı dolu pikselleri saymıyor). Tehdit yokken koyu piksel 0 (yanlış alarm yok).
- **Aşama 4 için notlar:**
  - Gerçek zaman oranı 0,22 (3 kamera × 200 Hz render). Lockstep olduğu için doğruluk etkilenmez, yalnız yavaş.
  - θ'daki −0,5° yanlılık k = 12 ile büyür → karar zamanını kaydırabilir; eşik ~90'a çekilebilir ya da düzeltme eklenebilir.
  - Kuş/drone tehdit modeli (Gazebo Fuel) henüz eklenmedi; küre ile devam.
