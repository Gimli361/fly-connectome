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

## Aşama 4 — Kapalı döngü (2026-12-18) — karar ✅, kaçış ❌

### Gerçek zamanlı çalışabilirlik (WSL2, i7 mobil, Brian2 2.9 numpy)

| Döngü | 5 ms ağ zamanı başına duvar saati | Gerçek zaman oranı |
|---|---|---|
| `Beyin.adim` (her 5 ms ayrı `run()`) | 113 ms (p95 140) | 0,044 |
| aynı, cython hedefi | 256 ms | 0,019 |
| tek `run(200 ms)` (alt sınır) | 8,7 ms | 0,57 |
| **`Beyin.calistir`** (tek `run` + 5 ms'de bir `network_operation`) | 13,7 ms | 0,37 |
| kapalı döngü, geometrik algılama (Gazebo adımlama + PX4 dahil) | 13,5 ms | 0,37 |
| kapalı döngü, kamera algılaması (3 kamera render + kapsama) | 34–42 ms | 0,12–0,15 |

Bulgu: Brian2'de her `run()` çağrısının ~100 ms hazırlık maliyeti var; ağın kendisi gerçek zamanın ~0,5 katında.
`calistir` ile 8× hızlanma; sonuç `adim` döngüsüyle bit bit aynı (`tests/test_beyin.py::test_hizli_dongu_birebir`).
Gerçek zamana yetişmediği için Gazebo duraklatılıp 5 ms'lik adımlarla ilerletiliyor (PX4 lockstep ile bekliyor).

### Mimari

- `gz/worlds/nokanat.sdf`: fizik adımı 4 ms → 1 ms (5 ms beyin adımı ve 200 Hz kameralar tam bölünsün).
- `nokanat/gz_arayuz.py`: `duraklat`, `adimla(n)` (WorldControl multi_step), `hizala` (kameralarla 5 ms ızgarası), `kare_bekle`.
- `nokanat/px4_mavlink.py`: PX4 kontrolü pymavlink ile. MAVSDK'nın duvar saati bağlantı zaman aşımı (3 s heartbeat)
  duraklatılan simülasyonda sorun çıkarır; pymavlink senkron, zaman aşımı yok. Offboard konum ile kalkış, hız setpoint'i
  ile kaçış (NED, Gazebo ENU'dan dönüştürülür).
- `nokanat/kapali_dongu.py`: `deneme(g, px4, phi, hiz, k, algilama, ...)` — pybullet `deneme()` ile aynı senaryo
  parametreleri; çarpışma: ağırlık merkezi–tehdit < 0,25 m. Özet + `kayit/<deneme>.csv` (10 ms: ağırlık merkezi,
  roll/pitch/yaw, tehdit, θ/az/el, komut, DN spike sayıları).
- `nokanat/algilama.py`: `kapsama` yöntemi (yerel arka plana göre karanlık oranı, kenar pikselleri kısmen sayılır).
  θ yanlılığı −0,5° → −0,3°; 3 m soldan 60°: Δθ −0,27°, yön 0,01°; tehdit yokken 0 piksel.

### Kabul: k = 12, 10 m/s, soldan 60° (`betikler/a4_kapali_dongu.py` → `sonuclar/a4_kapali_dongu.csv`)

| Algılama | Karar | Kalan (pybullet 307,9 ms) | Fark | Çarpışma | En yakın |
|---|---|---|---|---|---|
| geometrik | SAG | 302,0 ms | −5,9 ms ✅ | evet | 0,22 m |
| kamera (eşik) | SAG | 258,6 ms | −49,3 ms ✅ | evet | 0,22 m |
| kamera (kapsama) | SAG | 263,6 ms | −44,3 ms ✅ | evet | 0,22 m |

- Karar ve zamanlaması ölçütü sağlıyor. **Ama drone kaçamıyor.**
- Neden: x500 (2 kg) varsayılan PX4 ayarlarıyla kararın ardından 270 ms'de ancak ~20° yatıyor; ağırlık merkezi
  yalnızca ~3 cm yer değiştiriyor. Ayrıca 60°'den gelen tehditte tam "sağa" gitmek tehdit yolundan sin 30° = 0,5
  oranında uzaklaştırıyor → 0,25 m pay için 0,5 m yanal gerekir (0,3 s'de ~11 m/s², fiziksel olarak imkânsız).
  pybullet'teki Crazyflie bu senaryodan yalnızca 0,27 m ile (2 cm payla) kurtulmuştu.
- Not: Gazebo model orijini ağırlık merkezinin 0,24 m altında; yatınca orijin ters yöne savruluyor
  (ilk kayıtta drone sola gidiyormuş gibi göründü). Kayıt artık ağırlık merkezini yazıyor.
- Kamera ile geometrik arasındaki ~40 ms fark: θ'nın hâlâ ~%7 küçük ölçülmesi (k = 12 ile ~20 ms) + 10 ms
  fotoreseptör yumuşatması. Aşama 5c'de ele alınacak.

### Kaçışı hızlandırma denemeleri (arayüz katmanı; biyoloji aynı)

- **Çevik PX4 profili** (`px4_mavlink.CEVIK`): MPC_TILTMAX_AIR 45→60°, MC_ROLLRATE/PITCHRATE_MAX 220→720°/s,
  MC_ROLL_P/MC_PITCH_P 4→9. Her denemeden sonra varsayılana dönülür.
- **Dik kaçış** (`kacis='dik'`): beynin seçtiği tarafa, tehdidin görüş doğrultusuna dik yön (az ± 90°).
  60°'den gelen tehditte tam yana gitmeye göre tehdit yolundan 2 kat hızlı uzaklaşır.
- **İvme ön beslemesi** (`ivme_ff`, 12 m/s²): hedef hızın %80'ine ulaşana dek.
- Drone her denemeden önce sim saatiyle durulana dek bekletiliyor (`otur`: 1 s boyunca v < 3 cm/s, |açı| < 0,5°).
  İlk denemelerde "2 s bekle" duvar saatiyle 0,44 s sim'e denk geliyordu → drone salınırken başlıyordu.

| Tehdit | Algılama | PX4 | Kaçış | Kalan | Sonuç | En yakın |
|---|---|---|---|---|---|---|
| 10 m/s | geometrik | varsayılan | yan | 302,0 ms | çarpışma | 0,22 m |
| 10 m/s | geometrik | varsayılan | dik | 263,0 ms | çarpışma | 0,24 m |
| 10 m/s | geometrik | çevik | yan + ff | 262,8 ms | çarpışma | 0,23 m |
| 10 m/s | geometrik | çevik | dik + ff | 307,9 ms | çarpışma | 0,22 m |
| 5 m/s | geometrik | varsayılan | yan | 655,8 ms | **kaçtı** | 0,55 m |
| 5 m/s | geometrik | çevik | dik + ff | 671,1 ms | **kaçtı** | **1,14 m** |

**Bulgular**
- Kaçış hattı uçtan uca çalışıyor: 5 m/s'de drone kaçıyor, çevik + dik ile güvenli mesafe 2 kat.
- 10 m/s'de ~300 ms uyarıyla x500 (2 kg) kaçamıyor. Kayıt (çevik, dik): karardan ~30 ms sonra yatış başlıyor,
  0,1 s'de 19°, 0,2 s'de 45°; çarpışma anında (270 ms) ağırlık merkezi yalnız 0,115 m yol almış (gereken ~0,25 m).
  Darboğaz PX4'ün açısal hız döngüsü (~35 rad/s² açısal ivme; fiziksel sınır ~116 rad/s²). Rate döngüsü kazançları
  daha da artırılabilir ama kararsızlık riski var. İdeal anlık 55° yatışla 0,27 s'de 0,5 m mümkün olurdu.
- **Karar zamanı dağılımı:** aynı tohum ve senaryoda karar 263 ile 308 ms kala arasında değişiyor (iki küme). Drone'un
  başlangıç durumundaki milimetrik farklar retinotopik girişi değiştiriyor, Poisson spike'ları ayrışıyor. Tek deneme
  yerine çoklu deneme/tohum istatistiği gerekli (Aşama 5f).
- **Birleşik kaçış** (`kacis='dik+yukari'`: dik yatay + aynı anda 3 m/s yukarı, ön besleme 12 / 6 m/s²):
  10 m/s geometrik → kalan 303 ms, en yakın **0,25 m** (sınırın tam üstü, çarpışma sayıldı); kamera → 0,23 m.
  0,3 s'de 0,19 m yükseldi ama PX4 dikey itkiye öncelik verdiği için yatış ~15°'de kaldı (yatay 0,06 m).
- **Sonuç (tek senaryo):** 10 m/s, k = 12 (~300 ms uyarı) x500 için sınırda. Kaçış hattı 5 m/s'de çalışıyor. 10 m/s ve
  üstü için çözüm daha erken karar (büyük k) → Aşama 5a'da taranacak. Aşama 5'te standart kaçış: çevik + `dik+yukari`.

## Aşama 5 — Deneyler (2026-12-19)

Tek çalıştırıcı: `betikler/a5_deney.py` (kaldığı yerden sürer). Gazebo sunucusunda ~100 MB/dk bellek sızıntısı var
(deney yokken ve kamera abonesi yokken de; ~30 dk'da kilitleniyor). Çözüm: `betikler/a5_calistir.sh` simülatörü
görüntüsüz başlatır, her 10 denemede yeniden başlatır. Standart: çevik PX4 + `dik+yukari` kaçış, ivme ön beslemesi 12 m/s².

### 5a — k taraması (geometrik algılama, tohum 1, 36 deneme) → `sonuclar/a5a_k_taramasi.csv`

Hücre: karar / çarpmaya kalan ms / sonuç (✓ kaçtı, ✗ çarpışma). Sütunlar: geliş yönü −60° (sağdan), 0°, +60° (soldan).

| k | 5 m/s | 10 m/s | 20 m/s |
|---|---|---|---|
| 1 | karar yok ✗ ✗ ✗ | karar yok ✗ ✗ ✗ | karar yok ✗ ✗ ✗ |
| 3 | SOL 104 ✗, FREN 113 ✗, yok ✗ | yok ✗ ✗ ✗ | yok, FREN 4 ✗, yok ✗ |
| 6 | SOL 278 ✗ (0,24 m), FREN 303 ✓, SAG 308 ✓ | ~110 ✗ ✗ ✗ | 24–54 ✗, yok ✗ |
| 12 | SOL 727 ✓, FREN 730 ✓, SAG 671 ✓ | SOL 338 ✓, FREN 343 ✓, SAG 263 ✗ | 134–174 ✗ ✗ ✗ |

- **Verilen kararların hepsi doğru yönde** (25/25): sağdan gelene SOL, önden gelene FREN_YUKSEL, soldan gelene SAG.
- k küçükken nöronlar 10 cm'lik cismi yeterince büyük görmüyor → karar yok ya da çok geç. Ölçekleme şart.
- Kaçış ≈ uyarı süresi ≥ ~300 ms gerektiriyor: k = 12'de 5 m/s'de 3/3, 10 m/s'de 2/3, 20 m/s'de 0/3.
  10 m/s soldan 60°'de karar yine "geç küme"ye (263 ms) düştü → çarptı; aynı senaryo Aşama 4'te 303–308 ms de verdi.

### Kaldığımız yer (2026-12-19)

- 5a tamam. 5b (karıştırılmış ağlar, kamera, 56 deneme) başlatıldı ve yarıda durduruldu; kısmi sonuç yerelde
  `sonuclar/a5b_karisik_ag.csv`, `bash betikler/a5_calistir.sh b` kaldığı yerden sürdürür.
- Sıradaki: 5b → 5f (çoklu tohum, `a5_calistir.sh f`) → 5e (basit kural: `deneme(..., kural=θ_eşik)` hazır,
  henüz denenmedi) → 5c (kamera θ yanlılığı) → 5d (duvar), 5g (rüzgar).
- Açık sorun: Gazebo sunucusu bellek sızıntısı (~100 MB/dk) — kaynağı bulunmadı, parti betiğiyle aşılıyor.
