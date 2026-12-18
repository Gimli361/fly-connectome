# NöroKanat — Sinek Beyninden Drone Kaçış Refleksi

> Meyve sineğinin (*Drosophila melanogaster*) gerçek bağlantı haritasından (FlyWire konnektomu) çıkarılan 659 nöronluk kaçış devresi, yaklaşan bir tehdidi görüp bir drone'u kaçırıyor. Önce gym-pybullet-drones'ta, şimdi gerçek otopilot yazılımı **PX4** ve **Gazebo** üzerinde.

*A 659-neuron escape circuit extracted from the adult fly connectome (FlyWire), simulated as spiking LIF neurons in Brian2, steering a PX4-controlled quadcopter away from looming threats in Gazebo.*

---

## İçindekiler

- [Fikir](#fikir)
- [Nasıl çalışır](#nasıl-çalışır)
- [Biyolojik devre](#biyolojik-devre)
- [Sonuçlar](#sonuçlar)
- [Proje durumu](#proje-durumu)
- [Depo yapısı](#depo-yapısı)
- [Kurulum](#kurulum)
- [Kullanım](#kullanım)
- [Kaynaklar](#kaynaklar)

## Fikir

Sinek, üzerine gelen bir cismi milisaniyeler içinde fark edip doğru yöne kaçar. Bu davranışı üreten devre artık hücre hücre biliniyor: FlyWire konnektomu, sinek beynindeki her nöronu ve her sinapsı veriyor. Bu proje şu soruyu soruyor:

**Konnektomdan doğrudan alınan bir devre, hiçbir eğitim olmadan, bir drone'u yaklaşan tehditten kaçırabilir mi? Başarı gerçekten bağlantı yapısından mı geliyor?**

Kural: **biyoloji değişmez.** Nöronlar, sinapslar ve LIF parametreleri konnektomdan geldiği gibi kalır. Yalnızca arayüz katmanı (kamera → giriş, karar → uçuş komutu) mühendislik tasarımıdır.

## Nasıl çalışır

```mermaid
flowchart LR
    A[3 kamera<br/>sol · ön · sağ] -->|koyu pikseller,<br/>katı açı| B[θ, θ̇, yön]
    B -->|retinotopi<br/>alıcı alanlar| C[Gözcü nöronlar<br/>LC4 · LPLC2 · LPLC1<br/>LPLC4 · LC22]
    C -->|FlyWire sinapsları<br/>659 LIF nöron| D[İnen nöronlar<br/>DNp01 · DNp03 · DNp07]
    D -->|tetik + yön indeksi| E{Karar}
    E -->|SAĞ / SOL /<br/>FREN-YÜKSEL| F[PX4 offboard<br/>hız komutu]
    F --> G[Gazebo<br/>x500 quadcopter]
    G --> A
```

1. **Algılama:** Drone'un sol, ön ve sağ kameraları (160×120, her biri ~91°) tehdidi koyu piksel olarak görür. Piksellerin kapladığı katı açıdan tehdidin açısal boyutu **θ** ve yönü (azimut, yükseklik) hesaplanır.
2. **Giriş katmanı:** θ, büyüme hızı θ̇ ve yön, gözcü nöronların alıcı alanlarına göre Poisson ateşleme hızlarına çevrilir. Drone, sinekten çok daha hızlı yaklaşmalarla karşılaştığı için açı `θ' = 2·atan(k·tan(θ/2))` ile ölçeklenir (sinekte k = 1).
3. **Devre:** 659 nöron, konnektomdaki sinaps sayıları ve nörotransmitter işaretleriyle (GABA/glutamat → inhibitör) Brian2'de LIF modeliyle 0,1 ms adımla çalışır.
4. **Karar:** DNp01'de (dev lif nöronu) 20 ms içinde 2 spike **tetik**tir. O anda DNp03 sol/sağ spike'larından yön indeksi `d = (nL − nR)/(nL + nR)` hesaplanır: `d > 0,3` → **sağa kaç**, `d < −0,3` → **sola kaç**, arası → **fren + yüksel**.
5. **Uçuş:** Karar, PX4'e MAVSDK üzerinden offboard hız komutu olarak gider (yanal ±4 m/s ya da yukarı 3 m/s).

## Biyolojik devre

| Grup | Hücre tipleri | Rol |
|---|---|---|
| Gözcü (görsel projeksiyon) | LC4, LPLC2, LPLC1, LPLC4, LC22 | Yaklaşan cismi (looming) algılar; LPLC2 yalnızca genişleyen cisme yanıt verir |
| Karar (inen nöronlar) | DNp01 (dev lif), DNp03, DNp07 | Kaçış tetiği, kaçış yönü, önden gelen tehdit |
| Ara nöronlar | Konnektomdan otomatik | Toplam 659 nöron, ~3100 bağlantı |

Devre: `nokanat/veri/alt_devre_v2_noronlar.csv`, `alt_devre_v2_baglantilar.csv`. Alıcı alan merkezleri: `alici_alan.csv`.

## Sonuçlar

### pybullet sürümü (Crazyflie, sabit duran drone)

**Açı ölçeği k ve tehdit hızı** (`drone/sonuc_tarama.csv`, geometrik algılama, soldan / önden / sağdan gelen tehdit):

| k | 5 m/s | 10 m/s | 20 m/s |
|---|---|---|---|
| 1 (sinek) | karar yok, çarpışma | karar yok, çarpışma | karar yok, çarpışma |
| 3 | doğru yön, geç (çarpışma) | doğru yön, geç (çarpışma) | doğru yön, geç (çarpışma) |
| 6 | **3/3 kaçış** | doğru yön, geç | doğru yön, geç |
| 12 | **3/3 kaçış** (~750 ms kala) | **3/3 kaçış** (~310–350 ms kala) | karar ~165 ms kala, çarpışma |

Mühendislik bulgusu: sineğin açı duyarlılığı drone hızları için yetersiz. Ölçek k arttıkça karar erkene kayıyor; 10 m/s için k ≈ 12 gerekiyor. 20 m/s'de karar tek başına yetmiyor, kaçış manevrası da hızlanmalı.

**Gerçek ağ ve karıştırılmış ağlar** (`drone/sonuc_karisik_ag.csv`, kamera algılaması, k = 12, ±60° ve 0°, 5 ve 10 m/s):

| Ağ | Deneme | Doğru yön | Çarpışma |
|---|---|---|---|
| **Gerçek konnektom** | 6 | **%100** | %0 |
| DN girişleri karıştırılmış (3 tohum) | 18 | %33 | %0 |
| Tüm bağlantılar karıştırılmış (3 tohum) | 18 | %33 | %39 |

Aynı nöronlar ve aynı sinaps sayıları, yalnızca kablolama farklı: doğru yönü seçme yeteneği bağlantı yapısından geliyor.

### PX4 + Gazebo sürümü (devam ediyor)

| Aşama | Sonuç |
|---|---|
| Beyin modülü (`nokanat/`) | Orijinal pybullet koduyla aynı tohumda **bit bit aynı**: soldan 60°, 10 m/s → `SAĞ`, 312,9 ms kala, tüm DN spike sayıları eşit |
| PX4 kontrolü | Kalkış 1,93 m → `SAĞ` komutundan 1,16 s sonra 2 m yanal, en yüksek yanal hız 3,5 m/s |
| Gazebo kameraları | 3 m, soldan 60°: θ hatası −0,27° (sınır 1°), yön hatası 0,01° (sınır 3°); 21 konumda azimut hatası ≤ 0,19° |
| Kapalı döngü (Aşama 4) | Gazebo duraklatılıp 5 ms adımlanıyor (PX4 lockstep). Soldan 60°, 10 m/s, k = 12 → `SAĞ`, 302–308 ms kala (pybullet 308 ms; kabul ±50 ms). Brian2 tek-`run` döngüsü: adım başına 113 → 13,7 ms |
| Kaçış fiziği | 2 kg x500 karardan sonraki ~300 ms'de ancak 0,1–0,2 m yol alabiliyor: 10 m/s sınırda; 5 m/s'de kaçış 1,1–1,3 m payla başarılı (çevik PX4 + tehdide dik + yukarı kaçış) |
| k taraması (Aşama 5a, 36 deneme) | Verilen kararların **25/25'i doğru yönde**. k = 1'de karar yok; k = 12'de kaçış 5 m/s 3/3, 10 m/s 2/3, 20 m/s 0/3 |

Ayrıntılı ilerleme notları: [`docs/ilerleme.md`](docs/ilerleme.md). Plan: [`PLAN_windows_px4.md`](PLAN_windows_px4.md).

## Proje durumu

- [x] Hafta 1–3: konnektomdan devre çıkarma, looming yanıtı, DNp03 ile yön kararı, sağlamlık testleri
- [x] pybullet sürümü: kapalı döngü kaçış, kamera algılaması, k taraması, karıştırılmış ağlar
- [x] **Aşama 0–1:** WSL2 + PX4 SITL + Gazebo Harmonic
- [x] **Aşama 2:** simülatörden bağımsız beyin modülü + PX4 offboard kontrolü
- [x] **Aşama 3:** Gazebo'da tehdit küresi ve 3 kameralı x500
- [x] **Aşama 4:** kapalı döngü (kamera → beyin → PX4), gerçek zamanlılık ölçümü, kaçışı hızlandırma (çevik PX4, dik + yukarı kaçış)
- [ ] **Aşama 5:** deneyler
  - [x] 5a k taraması (k = 1, 3, 6, 12 × 5/10/20 m/s × −60°/0°/+60°)
  - [ ] 5b karıştırılmış ağlar (kamera) — betik hazır, yarıda bırakıldı
  - [ ] 5c optik akış / θ yanlılığı, 5d duvar, 5e basit kural ile karşılaştırma, 5f çoklu tohum, 5g rüzgar
- [ ] **Aşama 6:** Blender ile sinematik videolar
- [ ] **Aşama 7:** sunum

## Depo yapısı

```
fly-connectome/
├── nokanat/                  # Simülatörden bağımsız Python paketi
│   ├── beyin.py              #   Brian2 ağı (ag_kur) ve durum koruyan Beyin sınıfı
│   ├── giris.py              #   retinotopik giriş, k ölçekleme, θ̇ yumuşatma
│   ├── karar.py              #   DNp01 tetik, DNp03 yön indeksi, komutlar
│   ├── devre.py              #   devre CSV'lerini yükler
│   ├── algilama.py           #   kamera (katı açı) ve geometrik algılama
│   ├── gz_arayuz.py          #   Gazebo: kameralar, gerçek pozlar, tehdit hareketi
│   ├── px4_kontrol.py        #   MAVSDK: kalkış, offboard, kaçış komutları
│   ├── px4_mavlink.py        #   pymavlink: hız + ivme setpoint'leri, parametre profilleri, kaçış yönü
│   ├── kapali_dongu.py       #   tek deneme: Gazebo adımı → algılama → Beyin → PX4, 10 ms kayıt
│   ├── karisik.py            #   karıştırılmış ağ kontrolleri
│   └── veri/                 #   devre ve alıcı alan CSV'leri
├── gz/
│   ├── models/x500_nokanat/  # x500 + 3 kamera (sol, ön, sağ)
│   └── worlds/nokanat.sdf    # tehdit küreli dünya
├── betikler/                 # çalıştırılabilir deneyler ve başlatıcılar
├── tests/                    # pytest: beyin modülü, orijinal kodla birebirlik
├── sonuclar/                 # deney çıktıları (CSV, PNG)
├── drone/                    # pybullet sürümü (gym-pybullet-drones)
├── docs/ilerleme.md          # aşama aşama ilerleme notları
├── *.ipynb, *.py (kök)       # hafta 1–3: devre çıkarma ve ağ analizleri
└── PLAN_windows_px4.md       # PX4 + Gazebo yol haritası
```

**Kök dizindeki hafta 1–3 çalışmaları:**
- `Sımule0.ipynb`, `W_SynSim.ipynb`, `Simule1_karısmıs_ag.ipynb`: ilk simülasyonlar, sinaps ağırlığı taraması, karıştırılmış ağ karşılaştırması.
- `looming.ipynb`, `karsilastirma.ipynb`, `Dnp01_ile_yon_tespiti.ipynb`, `DNp03_genis_ag.ipynb`: looming yanıtı, DNp01/DNp03 ile yön tespiti, 659 nöronluk genişletilmiş ağ.
- `saglamlik_testleri.py`, `dnp03_testi.py`, `looming_v2_testi.py`, `karar_katmani.py`, `ag_v2b_olustur.py`, `spike_kaydi.py`: testler ve karar katmanı.
- `neurons.csv`, `classification.csv`, `consolidated_cell_types.csv`, `coordinates.csv/`: FlyWire tablolarından türetilen veriler. Tam bağlantı tablosu (`connections_princeton.csv`, ~270 MB) boyutu nedeniyle depoda yok; FlyWire'dan indirilir.

## Kurulum

### 1. Beyin modülü ve testler (Windows, Linux, macOS)

```bash
pip install brian2 numpy pandas pytest
python -m pytest tests -v        # ~80 s
```

### 2. PX4 + Gazebo (Windows'ta WSL2 + Ubuntu 22.04)

Gereksinim: ~35 GB boş disk, güncel NVIDIA sürücüsü.

```powershell
wsl --install -d Ubuntu-22.04          # PowerShell (yönetici)
```

```bash
# Ubuntu içinde
cd ~ && git clone https://github.com/PX4/PX4-Autopilot.git --recursive
bash ./PX4-Autopilot/Tools/setup/ubuntu.sh        # Gazebo Harmonic dahil; sonra WSL'i yeniden başlat
cd ~/PX4-Autopilot && make px4_sitl gz_x500       # ilk derleme + deneme uçuşu

sudo apt install -y python3-venv python3-gz-transport13 python3-gz-msgs10
python3 -m venv ~/nokanat-venv
~/nokanat-venv/bin/pip install -r requirements.txt

# Gazebo Python bağlamalarını (yalnız gz paketi) venv'e göster
mkdir -p ~/.gz_py && ln -sfn /usr/lib/python3/dist-packages/gz ~/.gz_py/gz
echo $HOME/.gz_py > ~/nokanat-venv/lib/python3.10/site-packages/gz_sistem.pth
```

> QGroundControl kullanılmıyorsa PX4 konsolunda bir kez: `param set NAV_DLL_ACT 0`

### 3. pybullet sürümü (isteğe bağlı)

`drone_kurulum.bat` dosyasını Anaconda Prompt'ta çalıştırın (conda ortamı + gym-pybullet-drones).

## Kullanım

Tüm komutlar WSL içinde, depo kökünden (`/mnt/c/.../fly-connectome`):

```bash
# 1) PX4 + Gazebo: nokanat dünyası ve 3 kameralı x500
bash betikler/px4_baslat.sh

# 2) (ikinci terminal) PX4 kontrol testi: kalk → SAĞ kaç → in
~/nokanat-venv/bin/python betikler/px4_sag_kacis.py

# 3) Kamera algılama doğrulaması (drone yerde, tehdit 2/3/5 m'de)
~/nokanat-venv/bin/python betikler/a3_kamera_dogrulama.py

# 4) Kapalı döngü kabul denemesi (algilama:profil:kacis:ivme_ff[:hiz])
~/nokanat-venv/bin/python betikler/a4_kapali_dongu.py geometri:cevik:dik+yukari:12

# 5) Aşama 5 deneyleri (a | b | f): simülatörü kendisi görüntüsüz başlatır (1. adıma gerek yok),
#    Gazebo bellek sızıntısı yüzünden her 10 denemede yeniden başlatır, kaldığı yerden sürer
bash betikler/a5_calistir.sh a
```

Beyni doğrudan kullanmak:

```python
from nokanat import Beyin
beyin = Beyin(tohum=1, k=12)          # son ayarlar: genişleme kapısı açık, esik_gen=3, tau_thd=0.02
komut = beyin.adim(theta=4.2, az=60, el=0)   # her 5 ms: θ (derece), yön → 'GOREV' | 'SAG' | 'SOL' | 'FREN_YUKSEL'
```

## Kaynaklar

- Dorkenwald, S. et al. (2024). Neuronal wiring diagram of an adult brain. *Nature* 634, 124–138. — FlyWire konnektomu
- Schlegel, P. et al. (2024). Whole-brain annotation and multi-connectome cell typing of *Drosophila*. *Nature* 634, 139–152.
- von Reyn, C. R. et al. (2014). A spike-timing mechanism for action selection. *Nature Neuroscience* 17, 962–970. — dev lif (DNp01) kaçış kararı
- Klapoetke, N. C. et al. (2017). Ultra-selective looming detection from radial motion opponency. *Nature* 551, 237–241. — LPLC2
- [Brian2](https://briansimulator.org/) · [PX4 Autopilot](https://px4.io/) · [Gazebo](https://gazebosim.org/) · [MAVSDK](https://mavsdk.mavlink.io/) · [gym-pybullet-drones](https://github.com/utiasDSL/gym-pybullet-drones)
