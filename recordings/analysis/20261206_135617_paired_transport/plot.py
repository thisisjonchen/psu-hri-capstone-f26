import json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
P=Path(__file__).resolve().parent;C=P.parent/'20261206_paired_root_cause'
fig,axs=plt.subplots(3,2,figsize=(12,8),sharex=True,sharey='row',layout='constrained')
for j,drone in enumerate(['drone1','drone2']):
 stem='runs__20261206_135617_paired_transport_'+drone;d=json.loads((C/(stem+'.json')).read_text());a=dict(np.load(C/d['cache']));origin=next(t for t,s in d['modes'] if s=='FLYING');end=next(t for t,s in d['modes'] if t>origin and s=='DISARMED');r=d['routine'];starts=[x for x in r if x['kind']=='action_start'];target=np.asarray([[x['t']-origin,x['target_height']*100] for x in r if x['kind']=='state' and x.get('mode')=='FLYING' and x.get('target_height') is not None])
 def cut(k):
  b=a[k];return b[(b[:,0]>=origin)&(b[:,0]<end)]
 rg=cut('range');fc=cut('fc');im=cut('integrated');s=cut('state');rv=[]
 for t in rg[:,0]:
  n=a['range'][abs(a['range'][:,0]-t)<=.3];rv.append(np.polyfit(n[:,0]-t,n[:,1],1)[0] if len(n)>=4 else np.nan)
 axs[0,j].plot(rg[:,0]-origin,rg[:,1]*100,color='#2475ad',label='Height sensor',lw=1.4)
 axs[0,j].plot(target[:,0],target[:,1],color='#777',ls=':',label='Requested height',lw=1.1)
 axs[1,j].plot(rg[:,0]-origin,np.asarray(rv)*100,color='#2475ad',label='Height-slope proxy',lw=1.3)
 axs[1,j].plot(s[:,0]-origin,s[:,6]*100,color='#dc8426',label='Estimated climb',lw=.9,alpha=.85)
 axs[2,j].plot(im[:,0]-origin,np.linalg.norm(im[:,1:4],axis=1)-9.80665,color='#94559d',lw=.9,label='Acceleration norm − g')
 for ax in axs[:,j]:
  for x in starts[1:]:ax.axvline(x['start']-origin,color='#aaa',lw=.6,alpha=.7)
  pickup=next(x for x in starts if x['action']=='pick_up');ax.axvspan(pickup['start']-origin,pickup['end']-origin,color='#ced5dd',alpha=.25)
  ax.grid(alpha=.15);ax.spines[['right','top']].set_visible(False);ax.set_xlim(0,62)
 axs[0,j].set_title('Drone %d — %s'%(j+1,'left' if j==0 else 'right'),weight='bold');axs[2,j].set_xlabel('Seconds after entering flight (shading = pickup sequence)')
axs[0,0].set_ylabel('Height (cm)');axs[1,0].set_ylabel('Vertical velocity (cm/s)');axs[2,0].set_ylabel('Acceleration norm − g (m/s²)')
for ax in axs[:,0]:ax.legend(loc='upper right',fontsize=8,ncol=2)
fig.suptitle('Paired transport — December 6, 13:56 EST\nConnector discovered loose after this run; both drones completed',fontsize=14,weight='bold')
fig.savefig(P/'flight_comparison.png',dpi=150)
print(P/'flight_comparison.png')
