# NöroKanat — Windows'ta PX4 + Gazebo ile Gerçekçi Simülasyon Planı

> Bu dosya Claude Code için yazıldı. Repo kökünde (`fly-connectome/`) dursun; Claude Code her oturumda önce bu dosyayı okusun ve aşamaları sırayla, her aşamanın **Kabul ölçütü** sağlanmadan bir sonrakine geçmeden uygulasın.

## 0. Bağlam (Claude Code için)

**Proje:** Meyve sineğinin FlyWire konnektomundan alınan 659 nöronluk kaçış devresi (Brian2, LIF), bir drone'u yaklaşan tehditten kaçırıyor.

- **Gözcü nöronlar:** LC4, LPLC2, LPLC1, LPLC4, LC22
- **Karar nöronları:** DNp01 (tetik), DNp03 (yön), DNp07 (önden gelen)

**Şu an çalışan sürüm:** `drone/` klasöründe, gym-pybullet-drones (Crazyflie) üzerinde.

| Dosya | Ne yapıyor |
|---|---|
| `drone/drone_kacis.py` | Ağ (`ag_kur`), retinotopik giriş (`noron_hizlari`), karar katmanı (`ilk_patlama`, d formülü), deneme döngüsü (`deneme`) |
| `drone/kamera.py` | 3 sanal kamera, pikselden θ / azimut / yükseklik |
| `drone/alt_devre_v2_noronlar.csv`, `alt_devre_v2_baglantilar.csv`, `alici_alan.csv` | Devre ve alıcı alanlar |
| `drone/karisik_ag.py`, `tarama*.py`, `ayar.py` | Deneyler |

**Son ayarlar:**
- k = 12
- `genisleme=True`, `esik_gen=3`, `tau_thd=0.02`
- Karar kuralı:
  - Tetik: DNp01'de 20 ms içinde 2 spike.
  - Yön: d = (nL − nR)/(nL + nR); d > 0,3 → sağa, d < −0,3 → sola, arası → fren/yüksel.

**Hedef:** Aynı beyni, gerçek otopilot yazılımı (PX4) ile uçan, Gazebo'da gerçekçi bir ortamda kameradan gören bir drone'a bağlamak. Sunum videoları ayrıca Blender ile render edilecek.

**Makine:**
- Windows 10/11, RTX 3060 mobil (6 GB VRAM), 16 GB RAM.
- Linux tarafı WSL2 + Ubuntu 22.04'te çalışacak.

### Kurallar

- **Biyoloji değişmez.** Nöronlar, bağlantılar ve LIF parametreleri aynı kalır. Değişiklik yalnızca arayüz katmanında (kamera, ölçekleme, karar → komut) yapılır.
- **Kod stili:**
  - Kod Python, yorumlar Türkçe ve kısa.
  - Çıktılar `.csv`.
  - Notebook istenirse anlamlı hücrelere bölünür, ara çıktılar gösterilir.
- **Kullanıcıya bırakılacaklar:**
  - Yönetici yetkisi isteyen komutları (ör. `wsl --install`) Claude Code çalıştırmaz; kullanıcıya hazır komut olarak verir.
  - Büyük indirmelerden önce boyutu söyler ve onay ister.
- **Repo:**
  - Büyük dosyalar (`.mp4`, `.blend`, log klasörleri, PX4 kaynak kodu) repoya eklenmez; `.gitignore`'a yazılır.
  - PX4 kaynağı repo dışında durur: `~/PX4-Autopilot` (WSL içinde).
- **İlerleme:** Her aşama sonunda kısa bir ilerleme notu `docs/ilerleme.md` dosyasına eklenir.

---

## Aşama 0 — Ön koşullar (kullanıcı yapar)

1. **Disk:** C: sürücüsünde en az **35 GB** boş alan olmalı. Kontrol için PowerShell'de: `Get-PSDrive C`
2. **NVIDIA sürücüsü:** Güncel olmalı (WSL'de grafik hızlandırma için).
3. **WSL2 + Ubuntu 22.04:** PowerShell'i **yönetici olarak** açıp:
   ```
   wsl --install -d Ubuntu-22.04
   ```
   Bilgisayarı yeniden başlat, Ubuntu kullanıcı adı ve şifresini oluştur.
4. **Kontrol:** Ubuntu terminalinde `nvidia-smi` çalışmalı (GPU WSL'den görünüyor demektir) ve `glxinfo -B | grep "OpenGL renderer"` çıktısında NVIDIA/D3D12 görünmeli. `glxinfo` yoksa önce `sudo apt install mesa-utils` ile kurulur.

**Kabul ölçütü:** `wsl -l -v` çıktısında Ubuntu-22.04 VERSION 2, ve `nvidia-smi` çalışıyor.

---

## Aşama 1 — PX4 + Gazebo kurulumu ve ilk uçuş (WSL içinde)

```bash
cd ~
git clone https://github.com/PX4/PX4-Autopilot.git --recursive
bash ./PX4-Autopilot/Tools/setup/ubuntu.sh        # Gazebo Harmonic dahil kurar; sonra WSL'i yeniden başlat
cd ~/PX4-Autopilot && make px4_sitl gz_x500       # PX4 SITL + Gazebo + x500 quadcopter
```

- PX4 konsolunda `commander takeoff` yazınca drone kalkmalı.
- **Gazebo penceresi WSLg'de açılmazsa:** görüntüsüz çalıştırılır (`HEADLESS=1 make px4_sitl gz_x500`). Görsel kısım Aşama 6'da Blender'dan gelir.
- **QGroundControl gerekmez.** Bağlantıyı Python yapacak.

**Kabul ölçütü:** `make px4_sitl gz_x500` hatasız açılıyor, `commander takeoff` ile drone 2,5 m'ye kalkıyor.

---

## Aşama 2 — Python köprüsü: beyin modülünü ayır ve PX4'e bağla

### 2a. Beyin modülü

`nokanat/` paketi oluştur; `drone/drone_kacis.py`'deki simülatörden bağımsız kısımları buraya taşı (kopyala, eskisini bozma):

| Dosya | İçerik |
|---|---|
| `nokanat/beyin.py` | `ag_kur(bag, tohum)`; tek adım çalıştırma `adim(theta, theta_dot, az, el, dt=5 ms)`; durumunu koruyan bir `Beyin` sınıfı |
| `nokanat/giris.py` | `noron_hizlari(...)` (retinotopi, k ölçekleme, genişleme kapısı, θ ve θ̇ yumuşatma) |
| `nokanat/karar.py` | `ilk_patlama`, yön indeksi d, komut üretimi (`SAG`, `SOL`, `FREN_YUKSEL`, `GOREV`) |
| `nokanat/veri/` | Üç CSV dosyası |

Simülatörden bağımsız bir test yaz (`tests/test_beyin.py`): sabit bir θ(t) dizisiyle soldan 60° yaklaşma verildiğinde karar `SAG` çıkmalı. Değerler pybullet sürümündekiyle aynı olmalı (aynı seed'de birebir).

### 2b. PX4 bağlantısı

- **Kütüphane:** MAVSDK-Python (`pip install mavsdk`), WSL içindeki Python 3.10+ sanal ortamında. Brian2 de aynı ortama kurulur.
- **`nokanat/px4_kontrol.py`:**
  - bağlan,
  - kalk (1,5–2,5 m),
  - offboard moda geç,
  - görev hızı ayarla: ileri sabit hız ya da havada bekle,
  - kaçış komutunu hız setpoint'ine çevir:
    - SAG / SOL: gövdeye göre ±y yönünde azami yanal hız (ör. 4 m/s);
    - FREN_YUKSEL: ileri hız 0, yukarı +3 m/s.

**Kabul ölçütü:** Bir betik drone'u kaldırıyor, 2 s sonra elle verilen `SAG` komutuyla 3 m sağa kaçırıyor ve konumu CSV'ye yazıyor.

---

## Aşama 3 — Tehdit ve kameralar (Gazebo)

### 3a. Tehdit

- Gazebo dünyasına bir tehdit modeli eklenir:
  - önce küre (r = 0,10 m, siyah),
  - sonra kuş veya ikinci drone modeli (Gazebo Fuel'den hazır model).
- Tehdit kinematik hareket eder: her adımda `gz service .../set_pose` veya gz-transport Python bağlantısıyla konumu güncellenir.
- Senaryo parametreleri pybullet sürümündekiyle aynıdır:
  - geliş açısı φ,
  - hız (5 / 10 / 20 m/s),
  - ıskalama mesafesi,
  - uzaklaşan cisim.

### 3b. Kameralar

- x500 modeline (kopyasını `models/x500_nokanat` olarak oluştur) 3 kamera eklenir: sol, ön, sağ. Her biri yaklaşık 91° yatay görüş, 160×120 piksel, gövdeye sabit.
- Görüntüler gz-transport Python bağlamalarıyla okunur: `python3-gz-transport13`, `python3-gz-msgs10`.

### 3c. Algılama

`nokanat/algilama.py`'de iki mod:
- **Geometrik:** Gazebo'dan gerçek konum; karşılaştırma için.
- **Kamera:** `drone/kamera.py`'deki katı açı yöntemi. Gazebo'nun gökyüzü ve dokulu zemininde "koyu piksel" eşiği çalışmayabilir. Bu durumda:
  1. Önce tehdidi koyu ve kontrastlı tut, eşiği ayarla.
  2. Sonra **Aşama 5c**'deki optik akış tabanlı algılamaya geç.

**Kabul ölçütü:** Drone dururken tehdit 3 m önde ve soldan 60°'de iken, kameradan ölçülen θ ve yön gerçek değerden en fazla 1° ve 3° sapıyor.

---

## Aşama 4 — Kapalı döngü entegrasyonu

- **Döngü:** her 5 ms simülasyon zamanı → kamera ölçümü → `Beyin.adim` → karar varsa hız komutu.
- **Zaman uyumu:**
  - PX4 SITL ve Gazebo varsayılan olarak gerçek zamana kilitli (lockstep).
  - Brian2'nin 5 ms'lik adımı 5 ms'den uzun sürerse simülasyonu yavaşlat: `PX4_SIM_SPEED_FACTOR=0.2` (veya gerekeni ölç).
  - Önce 659 nöronun bir adımının süresini ölç ve `docs/ilerleme.md`'ye yaz. Bu sayı raporda "gerçek zamanlı çalışabilirlik" bulgusu olacak.
- **Çarpışma:** drone ile tehdit merkezi arası 0,25 m'den küçükse çarpışma.
- **Kayıt (`sonuclar/*.csv`), her deneme için:**
  - parametreler, karar, karar zamanı, kalan süre, çarpışma, en yakın mesafe, DN spike sayıları;
  - ayrıca her 10 ms'de drone konumu ve açıları, tehdit konumu, DN spike'ları → `kayit/<deneme>.csv` (Blender için).

**Kabul ölçütü:** k = 12, 10 m/s, soldan 60° senaryosunda drone, pybullet sürümündeki gibi "SAĞA KAÇ" kararıyla kaçıyor. Kararın çıktığı an pybullet sonucundan (≈308 ms kala) en fazla ±50 ms farklı.

---

## Aşama 5 — Deneyler (jürinin soracakları)

Tüm deneyler aynı betik yapısıyla yazılır: tamamlananları atla, her denemeden sonra CSV'ye yaz.

| # | Deney | Amaç | Başarı ölçütü |
|---|---|---|---|
| a | **k taraması** (1, 3, 6, 12 × 5/10/20 m/s × −60/0/60°) | pybullet sonuçlarının PX4'te de geçerli olduğunu göstermek | Tablo pybullet'teki ile aynı eğilimde |
| b | **Gerçek ağ ve karıştırılmış ağlar** (tümü karışık, DN girişleri karışık; her biri ≥ 3 tohum) | Başarının bağlantı yapısından geldiğini göstermek | Gerçek ağın yön doğruluğu karıştırılmış ağlarınkinden belirgin şekilde yüksek |
| c | **Optik akış tabanlı algılama** (Farnebäck veya basit EMD/Reichardt) | Dokulu, gerçekçi sahnede çalışmak | Kamera modunda yanlış alarm yok, çarpışma senaryolarında kaçış |
| d | **Duvar senaryosu** (drone'un bir yanında duvar, tehdit diğer taraftan) | Yönün hayat kurtardığını göstermek | Gerçek ağ kaçar; yanlış yön seçen karıştırılmış ağ duvara veya tehdide çarpar |
| e | **Basit kural ile karşılaştırma** ("θ > eşik ise tehditten uzağa kaç") | "659 nöron neden?" sorusuna cevap | Yanlış alarm, kaçış oranı ve karar zamanı yan yana raporlanır |
| f | **Çoklu tohum** (gerçek ağ, 5 tohum) | Sonuçların rastlantı olmadığını göstermek | Ortalama ± standart sapma |
| g | **Görevdeki drone** (ileri uçarken tehdit) ve **rüzgar** | Gerçekçilik | Sonuçlar raporlanır |

Her deney için tek bir özet grafik üretilir (`sonuclar/grafikler/`).

---

## Aşama 6 — Sinematik videolar (Blender, Windows'ta)

- Blender (4.x), Windows'a doğrudan kurulur, WSL'e değil. WSL dosyalarına `\\wsl$\Ubuntu-22.04\home\<kullanıcı>\...` yolundan erişilir.
- `blender/render_deneme.py` betiği `kayit/<deneme>.csv` dosyasını okuyup sahneyi oluşturur ve render alır:
  - **Drone:** quadcopter modeli (ücretsiz ve lisansı uygun bir model; kaynağı `blender/KAYNAKLAR.md`'ye yazılır).
  - **Ortam:** HDRI gökyüzü, çim zemin, birkaç ağaç ve bina.
  - **Tehdit:** küre, kuş veya drone.
  - **Kamera:** takip kamerası ve yavaş çekim (10×).
  - **Ekran köşesi:** Sinek beyni paneli. Ya mevcut 3B görselleştiriciden alınan ekran kaydı ya da Blender içinde DNp01/DNp03/DNp07 spike'larını aynı zamanda yakan basit bir panel.
  - **Karar yazısı:** "SAĞA KAÇ" gibi, karar anında çıkar.
- Render motoru EEVEE, 1080p, 30 fps.

**Kabul ölçütü:** "Soldan kuş, drone sağa kaçıyor" senaryosu 15–20 s'lik bir videoya dönüşüyor; videodaki hareket CSV'deki ile birebir aynı.

---

## Aşama 7 — Sunum

- **Slayt sırası:**
  1. Sorun
  2. Sinek
  3. Devre (3B beyin animasyonu)
  4. Drone demosu (Blender videosu)
  5. Kanıt (karıştırılmış ağ ve duvar deneyi grafikleri)
  6. Mühendislik bulgusu (k – hız ilişkisi)
  7. Sınırlamalar
- **Canlı demo yedeği:** Önceden kaydedilmiş Gazebo videosu (canlı demo bozulursa).

---

## Riskler ve yedek planlar

| Risk | Belirti | Yedek |
|---|---|---|
| Gazebo GUI WSLg'de açılmıyor ya da çok yavaş | Siyah pencere, düşük FPS | Görüntüsüz (headless) çalıştır; görüntü Blender'dan |
| Brian2 gerçek zamana yetişmiyor | 5 ms'lik adım > 5 ms | `PX4_SIM_SPEED_FACTOR` düşür; Brian2'de `cython` hedefini dene |
| gz-transport Python bağlamaları sorun çıkarıyor | Import hatası | Kamera görüntüsünü ROS 2 köprüsü yerine `gz topic` + paylaşılan bellek ile al, ya da algılamayı geometrik modla başlat |
| Disk dolu | Kurulum yarıda kalıyor | PX4 derleme klasörünü temizle (`make distclean`), WSL diskini küçült |
| PX4 offboard modu komutları reddediyor | Mod geçişi başarısız | Önce setpoint akışını başlat, sonra offboard'a geç (MAVSDK örneğindeki sıra) |

## Sıralama ve tahmini süre

| Aşama | Süre |
|---|---|
| 0–1 | 1–2 gün |
| 2 | 2–3 gün |
| 3 | 3–4 gün |
| 4 | 2–3 gün |
| 5 | 4–5 gün |
| 6 | 3–4 gün |
| 7 | 2 gün |

Toplam yaklaşık 3–4 hafta. Aşama 6 (Blender), Aşama 4 bittikten sonra Aşama 5 ile paralel yürütülebilir.
