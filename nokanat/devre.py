# Devre verisi: nöronlar, bağlantılar, alıcı alanlar (biyoloji — değiştirme)
from pathlib import Path
import numpy as np, pandas as pd

VERI = Path(__file__).parent / 'veri'
G_T = ['LC4', 'LPLC2', 'LPLC1', 'LPLC4', 'LC22']   # gözcü nöronlar
D_T = ['DNp01', 'DNp03', 'DNp07']                   # karar nöronları

NOR = pd.read_csv(VERI / 'alt_devre_v2_noronlar.csv')
BAG = pd.read_csv(VERI / 'alt_devre_v2_baglantilar.csv')
AA = pd.read_csv(VERI / 'alici_alan.csv').set_index('root_id')

N = len(NOR)
IDX = {r: i for i, r in enumerate(NOR.root_id)}
TIP, YAN = NOR.primary_type.values, NOR.side.values

# gözcü nöronlar ve alıcı alan merkezleri
GIRIS = np.where(np.isin(TIP, G_T))[0]
G_TIP, G_YAN = TIP[GIRIS], YAN[GIRIS]
G_AZ = AA.loc[NOR.root_id.values[GIRIS], 'azimut'].values
G_EL = AA.loc[NOR.root_id.values[GIRIS], 'yukseklik'].values

# karar nöronları: 'DNp01 left' → indeks
DN = {f'{t} {s}': np.where((TIP == t) & (YAN == s))[0][0] for t in D_T for s in ['left', 'right']}
