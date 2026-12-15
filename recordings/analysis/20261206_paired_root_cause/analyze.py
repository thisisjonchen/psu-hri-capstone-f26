import json,sys
from pathlib import Path
import numpy as np
OUT=Path(__file__).resolve().parent;ROOT=OUT.parents[2]
def stats(x):
 x=np.asarray(x);x=x[np.isfinite(x)]
 return {'n':len(x),'median':float(np.median(x)),'std':float(np.std(x)),'p95':float(np.percentile(x,95)),'min':float(np.min(x)),'max':float(np.max(x))} if len(x) else None
def subset(a,lo,hi):return a[(a[:,0]>=lo)&(a[:,0]<hi)]
def interp(a,t,col):return np.interp(t,a[:,0],a[:,col])
def sampled(a,lo,hi):
 a=subset(a,lo,hi)
 return a[np.unique(np.floor((a[:,0]-lo)/.1).astype(int),return_index=True)[1]] if len(a) else a
runs=[]
for f in sorted(OUT.glob('*.json')):
 if f.name in ('index.json','metrics.json'):continue
 d=json.loads(f.read_text())
 if 'cache' not in d:continue
 flight=[t for t,s in d['modes'] if s=='FLYING']
 if not flight:continue
 a=dict(np.load(OUT/d['cache']));
 if 'state' not in a and 'ekf' in a:a['state']=a['ekf']
 r=d['routine'];start=flight[0];end=next((t for t,s in d['modes'] if t>start and s=='DISARMED'),max(v[-1,0] for v in a.values()))
 windows={};land=end
 if r:
  starts=[x for x in r if x['kind']=='action_start'];ends={x['plan_id']:x for x in r if x['kind']=='action_end'}
  for i,x in enumerate(starts):
   en=ends.get(x['plan_id'],{}).get('t',x['end']);nxt=starts[i+1]['t'] if i+1<len(starts) else end
   if x['action']=='land':land=x['t'];continue
   if x['action']=='move_to' and 'pre_move' not in windows:windows['pre_move']=[max(start,x['start']-8),x['start']]
   if x['action']!='takeoff':windows[str(x['plan_id'])+'_'+x['action']]=[x['t'],min(en,nxt)]
   if en+2<nxt and x['plan_id'] in ends:windows[str(x['plan_id'])+'_hold_after_'+x['action']]=[en,min(en+8,nxt)]
 else:
  holds=[t for t,n,l,s in d['logs'] if s.startswith('Holding altitude')]
  lands=[t for t,n,l,s in d['logs'] if s.startswith('Landing toward')]
  if lands:land=lands[0]
  if holds:windows['hover']=[holds[0]+2,min(holds[0]+10,land)]
  homes=[t for t,n,l,s in d['logs'] if s.startswith('Holding square waypoint Home')]
  if homes:windows['home_hold']=[homes[-1],homes[-1]+5]
  if not d['logs']:
   folder=ROOT/'recordings'/d['name']; summ=None
   for fn in ['flight_summary.json','paired_flight_summary.json','solo_flight_summary.json']:
    if (folder/fn).exists():summ=json.loads((folder/fn).read_text());break
   if summ:
    times=summ.get('times',summ);h=times.get('hold');land=times.get('land') or end
    if h:windows['hover']=[h+2,min(h+10,land)]
 if land-start>10:windows['cruise']=[start+8,land]
 metrics={}
 for phase,(lo,hi) in windows.items():
  if hi-lo<1:continue
  m={'window':[lo,hi],'duration':hi-lo}
  for k,cols in {'range':{'height_cm':(1,100)},'fc':{'roll_deg':(1,1),'pitch_deg':(2,1)},'state':{'vx_cm_s':(4,100),'vy_cm_s':(5,100),'vz_cm_s':(6,100),'state_age_s':(10,1)},'rc':{'roll_command_deg':(1,.12),'pitch_command_deg':(2,.12),'throttle_us':(3,1)},'battery':{'battery_v':(1,1)}}.items():
   if k not in a:continue
   b=sampled(a[k],lo,hi)
   for field,(col,scale) in cols.items():m[field]=stats((b[:,col]-(1500 if 'command_deg' in field else 0))*scale)
  if 'integrated' in a:
   b=sampled(a['integrated'],lo,hi);m['accel_norm']=stats(np.linalg.norm(b[:,1:4],axis=1));m['accel_z']=stats(b[:,3]);m['imu_interval_s']=stats(b[:,4]);m['imu_age_s']=stats(b[:,5])
  if 'range' in a and 'state' in a:
   b=subset(a['range'],lo,hi);vel=[];time=[]
   for t in b[:,0]:
    near=subset(a['range'],t-.3,t+.300001)
    if len(near)>=4 and np.ptp(near[:,0])>.35:time.append(t);vel.append(np.polyfit(near[:,0]-t,near[:,1],1)[0])
   if vel:
    ev=interp(a['state'],time,6);err=ev-vel
    m['climb_disagreement_rms_cm_s']=float(np.sqrt(np.mean(err**2))*100);m['tof_climb_cm_s']=stats(np.asarray(vel)*100)
  if 'trace' in a:
   b=sampled(a['trace'],lo,hi)
   for name,col in [('projection_imu_delta_v',8),('projection_bias_delta_v',9),('output_imu_delta_v',7),('bias_up',10),('range_innovation',13)]:m[name]=stats(b[:,col])
   b=b[np.unique(b[:,11],return_index=True)[1]]
   m['range_velocity_correction']=stats(b[:,17]-b[:,16]);m['range_rejected_fraction']=float(np.mean(b[:,12]==0)) if len(b) else None
  m['diagnostics']={}
  for k in ['camera_image_input_age_s','fusion_horizon_lag_s','worker_jpeg_wait_max_ms','worker_imu_wait_max_ms','imu_output_max_ms','accepted_range_age_s','accepted_uwb_age_s','ekf_odometry_age_s','worker_queue_depth']:
   v=[]
   for t,dg in d['diagnostics']:
    if lo<=t<hi and dg.get(k,'missing')!='missing':v.append(float(dg[k]))
   m['diagnostics'][k]=stats(v)
  if r:
   b=[x for x in r if x['kind']=='state' and lo<=x['t']<hi];m['target_height']=stats([x['target_height'] for x in b if x.get('target_height') is not None]);m['peer_age_s']=stats([x['peer']['age'] for x in b if x.get('peer')]);m['desired_x']=stats([x['command']['linear']['x'] for x in b if x.get('command')]);m['desired_y']=stats([x['command']['linear']['y'] for x in b if x.get('command')])
  metrics[phase]=m
 runs.append({'name':d['name'],'complete':d['complete'],'flight':[start,end],'land':land,'phases':metrics,'flight_warnings':[x for x in d['logs'] if start<=x[0]<land and x[2]>=4]})
(OUT/'metrics.json').write_text(json.dumps(runs,indent=2,allow_nan=False))
for d in runs:
 for k,m in d['phases'].items():
  if k!='cruise' and not any(s in k for s in ['hover','home','hold_after_move','pre_move']):continue
  val=lambda x,y='std':round(m[x][y],3) if m.get(x) else None
  print(d['name'],k,'s',round(m['duration'],1),'z',val('height_cm'),'roll',val('roll_deg'),'az',val('accel_norm'),'thr',val('throttle_us'),'vzerr',round(m.get('climb_disagreement_rms_cm_s',0),2),'batt',val('battery_v','median'))
