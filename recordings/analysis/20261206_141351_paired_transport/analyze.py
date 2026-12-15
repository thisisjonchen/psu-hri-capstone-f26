import json
from pathlib import Path
import numpy as np
P=Path(__file__).resolve().parent;C=P.parent/'20261206_paired_root_cause'

def load(run,drone):
 d=json.loads((C/('runs__'+run+'_paired_transport_'+drone+'.json')).read_text());return d,dict(np.load(C/d['cache']))
def stats(x):
 x=np.asarray(x);x=x[np.isfinite(x)]
 return {'n':len(x),'std':float(np.std(x)),'min':float(np.min(x)),'max':float(np.max(x)),'median':float(np.median(x))}
def metrics(a,lo,hi):
 get=lambda k:a[k][(a[k][:,0]>=lo)&(a[k][:,0]<hi)]
 h=get('range');f=get('fc');im=get('integrated');b=get('battery');s=get('state');rv=[];rt=[]
 for t in h[:,0]:
  n=a['range'][abs(a['range'][:,0]-t)<=.3]
  if len(n)>=4 and np.ptp(n[:,0])>=.35:rt.append(t);rv.append(np.polyfit(n[:,0]-t,n[:,1],1)[0])
 ev=np.interp(rt,a['state'][:,0],a['state'][:,6]);errs=(ev-rv)*100
 return {'window':[lo,hi],'seconds':hi-lo,'height_cm':stats(h[:,1]*100),'roll_deg':stats(f[:,1]),'pitch_deg':stats(f[:,2]),'accel_norm_m_s2':stats(np.linalg.norm(im[:,1:4],axis=1)),'climb_disagreement_rms_cm_s':float(np.sqrt(np.mean(errs**2))),'battery_v':stats(b[:,1]),'throttle_us':stats(get('rc')[:,3])}
report={'user_observation':{'drone':'drone2','observation':'Battery connector was flapping around','timing':'Connector discovered loose after 13:56 run; user reports completion of the requested securing/repeat comparison before this review'},'runs':{},'limitations':['Acceleration variation includes real flight acceleration and is not a high-frequency vibration measurement.','ToF-derived velocity is a centered 0.6-second slope, not independent ground truth.','Same recorded code, gains and route; spacing differs by 0.7 cm and initial battery voltage by 0.1 V. This remains one observational before/after comparison, with slightly different trajectories and timing.']}
for run in ['20261206_135617','20261206_141351']:
 data={k:load(run,k) for k in ['drone1','drone2']};r=data['drone1'][0]['routine'];starts={x['plan_id']:x for x in r if x['kind']=='action_start'};takeoff_ends=[next(x['t'] for x in d['routine'] if x['kind']=='action_end' and x['action']=='takeoff') for d,a in data.values()];pickup=starts[3];pp=pickup['params'];sw=pickup['start']+pp[6]+pp[9];se=sw+pp[7]
 windows={'common_initial_hold':[max(takeoff_ends),starts[2]['start']],'pickup_sweep_middle':[sw+1,se-.3],'delivery':[starts[4]['start'],starts[6]['start']]}
 for drone,(d,a) in data.items():
  flying=next(t for t,s in d['modes'] if s=='FLYING');disarm=next(t for t,s in d['modes'] if t>flying and s=='DISARMED');rr=d['routine'];steps=[x for x in rr if x['kind'] in ['action_start','action_end','peer_gap','spacing','end']];wm=dict(windows);wm['after_ascent_before_landing']=[flying+8,starts[6]['start']]
  report['runs'][run+'_'+drone]={'capture_complete':d['complete'],'revision':rr[0]['revision'],'argv':rr[0]['argv'],'velocity_controller':rr[0]['velocity_controller'],'flight_seconds':disarm-flying,'phases':{k:metrics(a,*v) for k,v in wm.items()},'events':steps,'flight_warnings':[x for x in d['logs'] if flying<=x[0]<disarm and x[2]>=4]}
(P/'analysis.json').write_text(json.dumps(report,indent=2))
for n,d in report['runs'].items():
 for k,m in d['phases'].items():
  print(n,k,'s',round(m['seconds'],1),'height_range',round(m['height_cm']['min'],1),round(m['height_cm']['max'],1),'zstd',round(m['height_cm']['std'],2),'roll',round(m['roll_deg']['std'],2),'accel',round(m['accel_norm_m_s2']['std'],2),'climb_err',round(m['climb_disagreement_rms_cm_s'],2))
