import json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
P=Path(__file__).resolve().parent
fig,axs=plt.subplots(3,2,figsize=(12,8),sharex=True,sharey='row',layout='constrained')
for j,(stem,title) in enumerate([('runs__20261206_032805_paired_move_drone1','Drone 1 — right side'),('runs__20261206_032804_paired_move_drone2','Drone 2 — left side')]):
 d=json.loads((P/(stem+'.json')).read_text());a=dict(np.load(P/d['cache']));rr=d['routine'];origin=next(r['start'] for r in rr if r['kind']=='action_start' and r['action']=='move_to');arrival=next(r['t'] for r in rr if r['kind']=='action_end' and r['action']=='move_to')-origin
 rg=a['range'];s=a['state'];fc=a['fc'];rc=a['rc']
 lo,hi=origin-8,origin+16
 def cut(x):return x[(x[:,0]>=lo)&(x[:,0]<hi)]
 b=cut(rg);c=cut(s);f=cut(fc);r=cut(rc)
 axs[0,j].plot(b[:,0]-origin,b[:,1]*100,color='#2374b5',label='Height sensor',lw=1.7)
 axs[0,j].plot(c[:,0]-origin,c[:,3]*100,color='#e58c24',label='Estimated height',alpha=.9,lw=1.2)
 axs[0,j].axhline(75,color='#666',linestyle=':',lw=1,label='Target')
 rv=[]
 for t in b[:,0]:
  near=rg[abs(rg[:,0]-t)<=.3];rv.append(np.polyfit(near[:,0]-t,near[:,1],1)[0] if len(near)>=4 else np.nan)
 axs[1,j].plot(b[:,0]-origin,np.asarray(rv)*100,color='#2374b5',label='Height-slope proxy',lw=1.8)
 axs[1,j].plot(c[:,0]-origin,c[:,6]*100,color='#e58c24',label='Estimated climb rate',lw=1.2)
 axs[2,j].plot(r[:,0]-origin,(r[:,1]-1500)*.12,color='#e58c24',label='Roll command',lw=1.2)
 axs[2,j].plot(f[:,0]-origin,f[:,1],color='#2374b5',label='FC roll',lw=1.4)
 for ax in axs[:,j]:
  ax.axvspan(0,arrival,color='#b7bfca',alpha=.22);ax.axvline(0,color='#777',lw=.7);ax.axvline(arrival,color='#777',lw=.7);ax.grid(alpha=.15);ax.spines[['right','top']].set_visible(False);ax.set_xlim(-8,16)
 axs[0,j].set_title(title,weight='bold');axs[2,j].set_xlabel('Seconds relative to move start (shading = movement stage)')
axs[0,0].set_ylabel('Height (cm)');axs[1,0].set_ylabel('Vertical velocity (cm/s)');axs[2,0].set_ylabel('Roll (degrees)')
for ax in axs[:,0]:ax.legend(loc='upper left',fontsize=8,ncol=2)
fig.suptitle('Paired flight, December 6 at 03:28 EST\nFixed 75 cm target; Drone 2’s climb estimate is more erratic',fontsize=15,weight='bold')
fig.savefig(P/'latest_feedback.png',dpi=160)
print(P/'latest_feedback.png')
