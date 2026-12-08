# DNp03 testi: v2 (sadece görsel girdi) veya v2b (baskılayıcı ara nöronlu) ağ, sağ DNp03 ölçeği ile.
# Kullanım: python dnp03_testi.py v2 0.7,1.0,1.4    |    python dnp03_testi.py v2b 1.0
import sys, pandas as pd, numpy as np
from brian2 import *
prefs.codegen.target='numpy'; BrianLogger.log_level_error()
AG=sys.argv[1]; CARPANLAR=[float(x) for x in sys.argv[2].split(',')]
V_REST,V_RESET,V_TH=-52*mV,-52*mV,-45*mV; TAU_MEM,TAU_SYN=20*ms,5*ms; T_REFRAKTER,GECIKME=2.2*ms,1.8*ms
W_SYN=0.275; GIRIS_GUCU=6*mV; SURE=300*ms
G_T=['LC4','LPLC2','LPLC1','LPLC4','LC22']; D_T=['DNp01','DNp03','DNp07']
nor=pd.read_csv(f'alt_devre_{AG}_noronlar.csv'); bag=pd.read_csv(f'alt_devre_{AG}_baglantilar.csv')
N=len(nor); idx={r:i for i,r in enumerate(nor.root_id)}; tip,yan=nor.primary_type.values,nor.side.values
pre0=bag.pre_root_id.map(idx).values; post0=bag.post_root_id.map(idx).values
w_orj=bag.syn_count.values*W_SYN*np.where(bag.nt_type.isin(['GABA','GLUT']),-1,1)
ayna=bag.aynalandi.values.astype(bool)
gs=np.where(np.isin(tip,G_T)&(yan=='left'))[0]; gg=np.where(np.isin(tip,G_T)&(yan=='right'))[0]
dn={f'{t} {s}':np.where((tip==t)&(yan==s))[0][0] for t in D_T for s in ['left','right']}
def sim(hs,hg,tohum,w):
    start_scope(); seed(tohum)
    G=NeuronGroup(N,'''dv/dt=(g-(v-V_REST))/TAU_MEM:volt (unless refractory)
    dg/dt=-g/TAU_SYN:volt''',threshold='v>V_TH',reset='v=V_RESET',refractory=T_REFRAKTER,method='euler'); G.v=V_REST
    S=Synapses(G,G,'w:volt',on_pre='g_post+=w',delay=GECIKME); S.connect(i=pre0,j=post0); S.w=w*mV
    gi=np.concatenate([gs,gg]); hz=np.concatenate([np.full(len(gs),hs),np.full(len(gg),hg)])
    P=PoissonGroup(len(gi),rates=hz*Hz); Si=Synapses(P,G,on_pre='v_post+=GIRIS_GUCU'); Si.connect(i=np.arange(len(gi)),j=gi)
    sm=SpikeMonitor(G); run(SURE)
    return {a:np.array(sm.t[sm.i==j]/ms) for a,j in dn.items()}
def olc(a,b,p=40):
    if len(a)+len(b)==0: return 'yok',np.nan,np.nan
    x=a[0] if len(a) else np.inf; y=b[0] if len(b) else np.inf; t0=min(x,y)
    ns=((a>=t0)&(a<t0+p)).sum(); ng=((b>=t0)&(b<t0+p)).sum()
    return ('sol' if x<y else 'sağ'),(ns-ng)/(ns+ng),t0
satir=[]
for c in CARPANLAR:
    w=w_orj.copy(); w[ayna]*=c
    for hs,hg in [(5,5),(5,30),(30,5),(5,60),(60,5),(60,60)]:
        for k in range(20):
            sp=sim(hs,hg,100+k,w)
            for t in D_T:
                ilk,d,t0=olc(sp[f'{t} left'],sp[f'{t} right'])
                satir.append(dict(ag=AG,carpan=c,sol=hs,sag=hg,tekrar=k,DN=t,ilk=ilk,d=d,t0=t0,
                                  n_sol=len(sp[f'{t} left']),n_sag=len(sp[f'{t} right'])))
        q=pd.DataFrame(satir); q=q[(q.carpan==c)&(q.sol==hs)&(q.sag==hg)&(q.DN=='DNp03')]
        print(AG,c,hs,hg,q.ilk.value_counts().to_dict(),round(q.d.mean(),2),round(q.t0.mean(),1),flush=True)
pd.DataFrame(satir).to_csv(f'dnp03_testi_{AG}.csv',index=False)
