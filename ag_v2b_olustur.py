# Genişletilmiş ağa (v2) DNp03'ü baskılayan ara nöronları ekleyerek v2b ağını kurar.
# Gerekli: connections_princeton.csv, consolidated_cell_types.csv, classification.csv, alt_devre_v2_*.csv
# Çıktı: alt_devre_v2b_noronlar.csv, alt_devre_v2b_baglantilar.csv
import pandas as pd, numpy as np
c=pd.read_csv('connections_princeton.csv')
c=(c.sort_values('syn_count',ascending=False).groupby(['pre_root_id','post_root_id'])
     .agg(syn_count=('syn_count','sum'),nt_type=('nt_type','first')).reset_index())
t=pd.read_csv('consolidated_cell_types.csv')[['root_id','primary_type']]
s=pd.read_csv('classification.csv')[['root_id','side']]
bilgi=t.merge(s,on='root_id',how='left'); tp=dict(zip(bilgi.root_id,bilgi.primary_type)); sd=dict(zip(bilgi.root_id,bilgi.side))
nor=pd.read_csv('alt_devre_v2_noronlar.csv'); bag=pd.read_csv('alt_devre_v2_baglantilar.csv')
VPN=['LC4','LPLC2','LPLC1','LPLC4','LC22']; vpn_ids=set(nor[nor.primary_type.isin(VPN)].root_id)
solD=nor[(nor.primary_type=='DNp03')&(nor.side=='left')].root_id.iloc[0]
sagD=nor[(nor.primary_type=='DNp03')&(nor.side=='right')].root_id.iloc[0]
# 1) sol DNp03'e >=10 sinapsla baskı yapan ve görsel girdi alan ara nöronlar
inh=c[(c.post_root_id==solD)&c.nt_type.isin(['GABA','GLUT'])&(c.syn_count>=10)]
vpn_alan=set(c[c.pre_root_id.isin(vpn_ids)].post_root_id)
sec=inh[inh.pre_root_id.isin(vpn_alan)].copy()
sec['tip']=sec.pre_root_id.map(tp); sec['taraf']=sec.pre_root_id.map(sd)
print(sec[['tip','taraf','syn_count','nt_type']].to_string(index=False))
# 2) aynalama: her ara nöronun karşı taraftaki aynı tipli eşi -> sağ DNp03
ayna_satir=[]; yeni_ids=set(sec.pre_root_id)
for tip_,g in sec.groupby('tip'):
    for taraf_,gg in g.groupby('taraf'):
        karsi='right' if taraf_=='left' else 'left'
        adaylar=bilgi[(bilgi.primary_type==tip_)&(bilgi.side==karsi)].root_id.values
        # en çok görsel girdi alan eşleri sırayla eşle
        adaylar=sorted(adaylar,key=lambda r:-c[(c.post_root_id==r)&c.pre_root_id.isin(vpn_ids)].syn_count.sum())
        for r,(_,row) in zip(adaylar,gg.sort_values('syn_count',ascending=False).iterrows()):
            ayna_satir.append(dict(pre_root_id=r,post_root_id=sagD,syn_count=row.syn_count,nt_type=row.nt_type))
            yeni_ids.add(r)
ayna=pd.DataFrame(ayna_satir)
print('aynalanan baskı bağlantısı:',len(ayna),'sinaps',ayna.syn_count.sum())
# 3) yeni nöron listesi ve ağ içi tüm bağlantılar (sağ DNp03'ün gerçek girdileri hariç)
ek=bilgi[bilgi.root_id.isin(yeni_ids-set(nor.root_id))]
nor_b=pd.concat([nor,ek],ignore_index=True)
ids=set(nor_b.root_id)
ic=c[c.pre_root_id.isin(ids)&c.post_root_id.isin(ids)]
ic=ic[~((ic.post_root_id==sagD))]                # sağ DNp03 girdileri aynadan gelecek
gorsel_dnp03_sag=bag[bag.post_root_id==sagD][['pre_root_id','post_root_id','syn_count','nt_type']]
bag_b=pd.concat([ic,gorsel_dnp03_sag,ayna],ignore_index=True).groupby(['pre_root_id','post_root_id']).agg(syn_count=('syn_count','sum'),nt_type=('nt_type','first')).reset_index()
bag_b['pre']=bag_b.pre_root_id.map(tp); bag_b['post']=bag_b.post_root_id.map(tp)
bag_b['pre_taraf']=bag_b.pre_root_id.map(sd); bag_b['post_taraf']=bag_b.post_root_id.map(sd)
bag_b['aynalandi']=bag_b.post_root_id==sagD
print('nöron',len(nor_b),'bağlantı',len(bag_b))
d3=bag_b[bag_b.post=='DNp03'].copy(); d3['isaret']=np.where(d3.nt_type.isin(['GABA','GLUT']),'baskı','uyarı')
print(d3.groupby(['post_taraf','isaret']).syn_count.sum().unstack())
nor_b.to_csv('alt_devre_v2b_noronlar.csv',index=False); bag_b.to_csv('alt_devre_v2b_baglantilar.csv',index=False)
