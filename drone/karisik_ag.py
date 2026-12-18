# Gerçek ağ ile karıştırılmış ağların drone kaçışında karşılaştırılması (kamera girişi, son ayarlar)
# Koşullar: Gerçek | Tümü karışık (hedefler rastgele) | DN girişleri karışık (DN'lere gelen ağırlıklar kendi aralarında karışık)
import sys, os, numpy as np, pandas as pd
from drone_kacis import deneme, BAG, nor
AYAR = dict(k=12, algilama='kamera', genisleme=True, esik_gen=3, tau_thd=0.02)
DN_ID = set(nor.root_id[nor.primary_type.isin(['DNp01', 'DNp03', 'DNp07'])])

def ag(kosul, tohum):
    rng = np.random.default_rng(tohum); b = BAG.copy()
    if kosul == 'Tümü karışık':
        b['post_root_id'] = rng.permutation(b.post_root_id.values)
    elif kosul == 'DN girişleri karışık':
        m = b.post_root_id.isin(DN_ID).values; s = rng.permutation(np.where(m)[0])
        b.loc[m, ['syn_count', 'nt_type']] = b.loc[s, ['syn_count', 'nt_type']].values
    return b

parca, toplam = int(sys.argv[1]), int(sys.argv[2])
kos = [('Gerçek', 0)] + [(k, t) for k in ['Tümü karışık', 'DN girişleri karışık'] for t in [1, 2, 3]]
sen = [dict(senaryo='çarpışma', hiz=v, phi=f) for v in [5, 10] for f in [-60, 0, 60]] + \
      [dict(senaryo='uzaklaşan', hiz=5, phi=f, uzaklas=True) for f in [0, 60]]
izgara = [(k, s) for k in kos for s in sen][parca::toplam]
f = f'karisik_{parca}.csv'; satir = pd.read_csv(f).to_dict('records') if os.path.exists(f) else []
for (kosul, t), g in izgara[len(satir):]:
    g = dict(g); sn = g.pop('senaryo')
    r = deneme(bag=ag(kosul, t), **AYAR, **g); r.update(senaryo=sn, kosul=kosul, ag_tohum=t); satir.append(r)
    print(kosul, t, sn, r['hiz'], r['phi'], r['komut'], r['carpti'], flush=True); pd.DataFrame(satir).to_csv(f, index=False)
