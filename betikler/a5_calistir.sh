#!/usr/bin/env bash
# Aşama 5 deneyini partiler halinde çalıştırır: her partide Gazebo + PX4'ü görüntüsüz yeniden başlatır.
# Neden: gz sim sunucusunun belleği ~100 MB/dk büyüyor, ~30 dk sonra sunucu kilitleniyor.
# Kullanım (WSL): bash betikler/a5_calistir.sh a [parti=10]
DENEY=${1:-a}; PARTI=${2:-10}
KOK=$(cd "$(dirname "$0")/.." && pwd); PY=$HOME/nokanat-venv/bin/python
mkdir -p "$KOK/kayit"; SIMLOG="$KOK/kayit/sim_$DENEY.log"

kapat() { pkill -f "bin/px4" ; pkill -f "gz sim"; sleep 3; pkill -9 -f "gz sim" 2>/dev/null; true; }
trap kapat EXIT

for tur in $(seq 1 50); do
  kapat
  echo "=== parti $tur: simülatör başlatılıyor ==="
  HEADLESS=1 setsid bash "$KOK/betikler/px4_baslat.sh" -d < /dev/null >> "$SIMLOG" 2>&1 &
  for i in $(seq 1 90); do grep -q "Ready for takeoff" "$SIMLOG" 2>/dev/null && break; sleep 2; done
  sleep 5
  cd "$KOK" && $PY -u betikler/a5_deney.py "$DENEY" "$PARTI" 2>&1 | grep -v -e Warning -e parseAll | tee "$KOK/kayit/a5_parti.log"
  grep -q "tamam, 0 kaldı" "$KOK/kayit/a5_parti.log" && { echo "deney $DENEY tamamlandı"; break; }
  : > "$SIMLOG"
done
