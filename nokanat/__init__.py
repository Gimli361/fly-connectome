# NöroKanat: sinek kaçış devresi → drone kaçış komutu
import os
os.environ.setdefault('PROTOCOL_BUFFERS_PYTHON_IMPLEMENTATION', 'python')   # gz-msgs10 (protobuf 3) + MAVSDK (protobuf 7) bir arada
from .beyin import Beyin, ag_kur
from .karar import SAG, SOL, FREN_YUKSEL, GOREV
