# v2 ağına gerçekçi looming girişi; LPLC1/LPLC4/LC22 kodlaması için 3 varsayım
# Kullanım: python looming_v2_testi.py hiz|boy|karma 8   (gerekli: alt_devre_v2_*.csv, düzeltilmiş hücre 10 ile)
import sys, pandas as pd, numpy as np
from brian2 import *
prefs.codegen.target='numpy'; BrianLogger.log_level_error()
KOD=sys.argv[1]; N_TEKRAR=int(sys.argv[2])
V_REST,V_RESET,V_TH=-52*mV,-52*mV,-45*mV; TAU_MEM,TAU_SYN=20*ms,5*ms; T_REFRAKTER,GECIKME=2.2*ms,1.8*ms
W_SYN=0.275; GIRIS_GUCU=6*mV
LAMBDA_0,LAMBDA_MAX,THETA_0,SIGMA,K_LC4,T_C=2,100,40,8,0.03,1000
G_T=['LC4','LPLC2','LPLC1','LPLC4','LC22']; D_T=['DNp01','DNp03','DNp07']
nor=pd.read_csv('alt_devre_v2_noronlar.csv'); bag=pd.read_csv('alt_devre_v2_baglantilar.csv')
N=len(nor); idx={r:i for i,r in enumerate(nor.root_id)}; tip,yan=nor.primary_type.values,nor.side.values
pre0=bag.pre_root_id.map(idx).values; post0=bag.post_root_id.map(idx).values
w0=bag.syn_count.values*W_SYN*np.where(bag.nt_type.isin(['GABA','GLUT']),-1,1)
giris=np.where(np.isin(tip,G_T))[0]; g_tip,g_yan=tip[giris],yan[giris]
dn={f'{t} {s}':np.where((tip==t)&(yan==s))[0][0] for t in D_T for s in ['left','right']}
zaman=np.arange(0,T_C,1.0)
def looming(rv,t):
    k=np.maximum(T_C-t,1e-3); return np.degrees(2*np.arctan(rv/k)), np.degrees(2*rv/(k**2+rv**2))*1000
def hizlar(rv,phi):
    th,thd=looming(rv,zaman)
    ps=np.clip((phi+th/2)/np.maximum(th,1e-6),0,1); pl=1-ps
    boy=LAMBDA_MAX*np.exp(-(th-THETA_0)**2/(2*SIGMA**2)); hiz=np.minimum(LAMBDA_MAX,K_LC4*thd)
    yeni={'hiz':hiz,'boy':boy,'karma':0.5*boy+0.5*hiz}[KOD]
    H=np.empty((len(zaman),len(giris)))
    for j,(tp,tr) in enumerate(zip(g_tip,g_yan)):
        p=pl if tr=='left' else ps
        r={'LC4':hiz,'LPLC2':boy}.get(tp,yeni)
        H[:,j]=LAMBDA_0+p*r
    return H
def sim(rv,phi,tohum):
    start_scope(); seed(tohum)
    oran=TimedArray(hizlar(rv,phi)*Hz,dt=1*ms)
    G=NeuronGroup(N,'''dv/dt=(g-(v-V_REST))/TAU_MEM:volt (unless refractory)
    dg/dt=-g/TAU_SYN:volt''',threshold='v>V_TH',reset='v=V_RESET',refractory=T_REFRAKTER,method='euler'); G.v=V_REST
    S=Synapses(G,G,'w:volt',on_pre='g_post+=w',delay=GECIKME); S.connect(i=pre0,j=post0); S.w=w0*mV
    P=PoissonGroup(len(giris),rates='oran(t,i)'); Si=Synapses(P,G,on_pre='v_post+=GIRIS_GUCU'); Si.connect(i=np.arange(len(giris)),j=giris)
    sm=SpikeMonitor(G); run(T_C*ms)
    return {a:np.array(sm.t[sm.i==j]/ms) for a,j in dn.items()}
def ilk_patlama(t,n=2,pen=20):
    for i in range(len(t)-n+1):
        if t[i+n-1]-t[i]<=pen: return t[i+n-1]
    return np.inf
def olc(a,b,rv,kural):
    if kural=='spike': x=a[0] if len(a) else np.inf; y=b[0] if len(b) else np.inf
    else: x=ilk_patlama(a); y=ilk_patlama(b)
    t0=min(x,y)
    if np.isinf(t0): return dict(ilk='yok',theta=np.nan,kalan=np.nan,d=np.nan)
    ns=((a>=t0)&(a<t0+40)).sum(); ng=((b>=t0)&(b<t0+40)).sum()
    return dict(ilk='sol' if x<y else 'sağ',theta=float(looming(rv,np.array([t0]))[0][0]),kalan=T_C-t0,d=(ns-ng)/max(ns+ng,1))
satir=[]
kosullar=[(1e-3,0,'yok')]+[(rv,phi,'cisim') for rv in [10,20,40,80] for phi in [-30,0,30]]
for rv,phi,tur in kosullar:
    nt=2*N_TEKRAR if tur=='yok' else N_TEKRAR
    for k in range(nt):
        sp=sim(rv,phi,1000+k)
        for t in D_T:
            for kural in ['spike','patlama']:
                satir.append(dict(kod=KOD,r_v=rv,phi=phi,tur=tur,tekrar=k,DN=t,kural=kural,**olc(sp[f'{t} left'],sp[f'{t} right'],rv,kural)))
    print(KOD,rv,phi,'bitti',flush=True)
pd.DataFrame(satir).to_csv(f'test5_{KOD}.csv',index=False)
