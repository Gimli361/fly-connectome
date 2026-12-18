# Karıştırılmış ağlar (kontrol): aynı nöronlar ve sinaps sayıları, farklı kablolama (drone/karisik_ag.py ile aynı)
import numpy as np
from .devre import BAG, NOR

DN_ID = set(NOR.root_id[NOR.primary_type.isin(['DNp01', 'DNp03', 'DNp07'])])
KOSULLAR = ['Gerçek', 'Tümü karışık', 'DN girişleri karışık']


def ag(kosul, tohum):
    """Gerçek: konnektom. Tümü karışık: her bağlantının hedefi rastgele. DN girişleri karışık: DN'lere gelen
    bağlantıların ağırlık ve nörotransmitterleri kendi aralarında karıştırılır (kaynak–hedef çiftleri aynı)."""
    rng = np.random.default_rng(tohum); b = BAG.copy()
    if kosul == 'Tümü karışık':
        b['post_root_id'] = rng.permutation(b.post_root_id.values)
    elif kosul == 'DN girişleri karışık':
        m = b.post_root_id.isin(DN_ID).values; s = rng.permutation(np.where(m)[0])
        b.loc[m, ['syn_count', 'nt_type']] = b.loc[s, ['syn_count', 'nt_type']].values
    elif kosul != 'Gerçek':
        raise ValueError(kosul)
    return b
