import json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
P=Path(__file__).resolve().parent;C=P.parent/'20261206_paired_root_cause'
fig,axs=plt.subplots(3,2,figsize=(11,7.5),sharex=True,sharey='row',layout='constrained')
for j,(run,title) in enumerate([('20261206_135617','13:56 — connector loose'),('20261206_141351','14:13 — after securing connector')]):
 d=json.loads((C/('runs__'+run+'_paired_transport_drone2.json')).read_text());a=dict(np.load(C/d['cache']));r=d['routine'];pickup=next(x for x in r if x['kind']=='action_start' and x['action']=='pick_up');origin=pickup['start'];end=pickup['end'];pp=pickup['params'];sweep=pp[6]+pp[9];swept=sweep+pp[7]
 def cut(k):
  b=a[k];return b[(b[:,0]>=origin)&(b[:,0]<end)]
 h=cut('range');im=cut('integrated');fc=cut('fc');target=np.asarray([[x['t']-origin,x['target_height']*100] for x in r if x['kind']=='state' and origin<=x['t']<end and x.get('target_height') is not None])
 axs[0,j].plot(h[:,0]-origin,h[:,1]*100,label='Height sensor',color='#2374ae',lw=1.6)
 axs[0,j].plot(target[:,0],target[:,1],label='Requested height',color='#666',ls=':',lw=1.3)
 axs[1,j].plot(im[:,0]-origin,np.linalg.norm(im[:,1:4],axis=1)-9.80665,color='#94559d',lw=1)
 axs[2,j].plot(fc[:,0]-origin,fc[:,1],color='#2374ae',lw=1.3)
 for ax in axs[:,j]:
  ax.axvspan(sweep+1,swept-.3,color='#cad3de',alpha=.3);ax.grid(alpha=.18);ax.spines[['top','right']].set_visible(False);ax.set_xlim(0,22.1)
 axs[0,j].set_title(title,weight='bold');axs[2,j].set_xlabel('Seconds from pickup start; shading = compared sweep interval')
axs[0,0].set_ylabel('Height (cm)');axs[1,0].set_ylabel('Acceleration norm − g (m/s²)');axs[2,0].set_ylabel('FC roll (degrees)');axs[0,0].legend(fontsize=8,loc='upper right')
fig.suptitle('Drone 2: paired-transport pickup before and after securing the connector\nSame code, gains and route; bobbing remains',fontsize=14,weight='bold')
fig.savefig(P/'connector_comparison.png',dpi=150)
print(P/'connector_comparison.png')
