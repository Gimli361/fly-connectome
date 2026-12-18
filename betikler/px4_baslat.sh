#!/usr/bin/env bash
# PX4 SITL + Gazebo: nokanat dünyası (tehdit küresi) ve x500_nokanat (3 kamera).
# Kullanım (WSL): bash betikler/px4_baslat.sh        görüntüsüz: HEADLESS=1 bash betikler/px4_baslat.sh
set -e
KOK=$(cd "$(dirname "$0")/.." && pwd)
PX4=${PX4_DIR:-$HOME/PX4-Autopilot}
GZ=$PX4/Tools/simulation/gz

# model ve dünyayı PX4'e bağla (kopya değil, sembolik bağ)
ln -sfn "$KOK/gz/models/x500_nokanat" "$GZ/models/x500_nokanat"
ln -sfn "$KOK/gz/worlds/nokanat.sdf" "$GZ/worlds/nokanat.sdf"

# başka bir dünya açıksa PX4 ona bağlanır: önce kapat
acik=$(gz topic -l 2>/dev/null | grep -m1 -e '^/world/.*/clock' | sed 's|/world/||; s|/clock||' || true)
if [ -n "$acik" ] && [ "$acik" != "nokanat" ]; then
  echo "HATA: Gazebo zaten '$acik' dünyasıyla açık. Önce kapat: pkill -f 'gz sim'"; exit 1
fi

cd "$PX4/build/px4_sitl_default/rootfs"
PX4_SYS_AUTOSTART=4001 PX4_SIM_MODEL=gz_x500_nokanat PX4_GZ_WORLD=nokanat GZ_IP=127.0.0.1 exec ../bin/px4 "$@"   # "-d": konsolsuz (arka plan)
