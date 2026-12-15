import json
from pathlib import Path
import numpy as np
P=Path(__file__).resolve().parent
runs=json.loads((P/'metrics.json').read_text());out=[]
def interp(a,t,c):return np.interp(t,a[:,0],a[:,c])
def rms(x):return float(np.sqrt(np.mean(np.asarray(x)**2)))
for run in runs:
 if 'runs/' not in run['name']:continue
 d=json.loads((P/(run['name'].replace('/','__')+'.json')).read_text());a=dict(np.load(P/d['cache']));rr=d['routine'];s=a['state'];rg=a['range'];result={'name':run['name'],'phases':{}}
 for name,m in run['phases'].items():
  if not ('hold_after' in name or name=='pre_move'):continue
  lo,hi=m['window']
  if hi-lo<3:continue
  tt=np.arange(lo+.3,hi-.3,.1);rv=[]
  for t in tt:
   near=rg[abs(rg[:,0]-t)<=.3];rv.append(np.polyfit(near[:,0]-t,near[:,1],1)[0] if len(near)>=4 else np.nan)
  rv=np.asarray(rv);ok=np.isfinite(rv);tt=tt[ok];rv=rv[ok];vz=interp(s,tt,6)
  # Scalar comparison to finite-window ToF slope, not external velocity ground truth.
  lag_scan=[[float(lag),rms(interp(s,tt+lag,6)-rv)*100] for lag in np.arange(-.4,.401,.02)]
  wrong=(rv*vz<0)&(abs(rv)>.03)&(abs(vz)>.03)
  bad=[]
  for i in np.flatnonzero(wrong):bad.append([float(tt[i]-lo),float(rv[i]),float(vz[i])])
  b=[x for x in rr if x['kind']=='state' and lo<=x['t']<hi and x.get('command') and x.get('throttle') and x.get('trim')]
  t=np.asarray([x['t'] for x in b]);g=d['routine'][0]['velocity_controller']['gain_p'];desired=np.asarray([x['command']['linear']['x'] for x in b]);v=interp(s,t,4);trim=np.asarray([x['trim']['vector']['x'] for x in b]);command=np.asarray([x['throttle']['roll'] for x in b]);expected=1500+np.degrees(np.arctan((g*(desired-v)+trim)/9.80665))/.12
  fc=a['fc'];lagroll=[[float(lag),float(np.corrcoef((command-1500)*.12,interp(fc,t+lag,1))[0,1])] for lag in np.arange(0,.401,.02)]
  # Counterfactual instantaneous P-term difference holding actual integral/height constant.
  # This is not a flight simulation; the real closed loop would evolve differently.
  alt=d['routine'][0]['altitude_controller'];hover=alt['hover_throttle'];expo=alt['thrust_expo'];u=(hover-1000)/1000
  us_per_acc=((1-expo)*u+expo*u*u)/9.80665/((1-expo)+2*expo*u)*1000
  result['phases'][name]={'window':[lo,hi],'climb_disagreement_rms_cm_s':rms(vz-rv)*100,'best_lag_s_and_rms_cm_s':min(lag_scan,key=lambda x:x[1]),'robust_opposite_climb_fraction':float(np.mean(wrong)),'opposite_samples_offset_tof_ekf':bad,'velocity_mismatch_instantaneous_throttle_p_rms_us':rms(vz-rv)*alt['rate_p']*us_per_acc,'roll_command_model_rmse_deg':rms(expected-command)*.12,'desired_velocity_std_cm_s':float(np.std(desired)*100),'estimated_velocity_std_cm_s':float(np.std(v)*100),'trim_acceleration_std_m_s2':float(np.std(trim)),'estimated_velocity_roll_p_std_deg':float(np.std(g*v)*180/np.pi/9.80665),'desired_velocity_roll_p_std_deg':float(np.std(g*desired)*180/np.pi/9.80665),'best_roll_tracking_lag_s_corr':max(lagroll,key=lambda x:x[1])}
 out.append(result)
(P/'deep_checks.json').write_text(json.dumps(out,indent=2))
for r in out:
 for phase,m in r['phases'].items():
  print(r['name'],phase,'opp%',round(m['robust_opposite_climb_fraction']*100),'lagerr',np.round(m['best_lag_s_and_rms_cm_s'],2),'thrnoise',round(m['velocity_mismatch_instantaneous_throttle_p_rms_us'],2),'rollModelErr',round(m['roll_command_model_rmse_deg'],2),'p_v_vs_des',round(m['estimated_velocity_roll_p_std_deg'],2),round(m['desired_velocity_roll_p_std_deg'],2),'tracking',np.round(m['best_roll_tracking_lag_s_corr'],2))
