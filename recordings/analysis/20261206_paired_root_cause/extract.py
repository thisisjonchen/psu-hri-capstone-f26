import json, math, sys
from pathlib import Path
from collections import defaultdict, Counter
import numpy as np
ROOT=Path(__file__).resolve().parents[3]
OUT=Path(__file__).resolve().parent
sys.path.insert(0,str(ROOT/'tools/diagnostics'))
from capture import CaptureDecoder,read_ekf_events

def angles(q):
 return [math.degrees(math.atan2(2*(q.w*q.x+q.y*q.z),1-2*(q.x*q.x+q.y*q.y))),math.degrees(math.asin(np.clip(2*(q.w*q.y-q.z*q.x),-1,1))),math.degrees(math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z)))]
def vec(v): return [v.x,v.y,v.z]
folders=sorted({p.parent for p in (ROOT/'recordings').glob('*paired*/**/events.jsonl')} | {p.parent for p in (ROOT/'recordings/runs').glob('*paired*/events.jsonl')})
for n in ['hover-drone2-075m-15s-attitude-average-all-20261130T000857Z','square-drone2-100m-075m-fast-20261130T005133Z','flow_capture_drone2_hover075_newprops_repeat_20261108']:
 folders.append(ROOT/'recordings'/n)
index=[]
for folder in folders:
 name=str(folder.relative_to(ROOT/'recordings')); key=name.replace('/','__');cache=OUT/(key+'.json')
 if cache.exists(): index.append(json.loads(cache.read_text()));continue
 arrays=defaultdict(list);logs=[];modes=[];diags=[];counts=Counter();metadata={};dec=CaptureDecoder();error=None
 try:
  for r in read_ekf_events(folder,metadata):
   topic=r['topic'];counts[topic]+=1;t=(r['header_stamp_ns'] or r['received_ns'])/1e9
   want={'/pidrone/range','/pidrone/state','/pidrone/imu','/pidrone/imu_msp','/pidrone/imu_integrated','/pidrone/ekf/odometry','/pidrone/localization/odometry','/pidrone/ekf/vertical_trace','/pidrone/ekf/status','/pidrone/fly_commands','/pidrone/desired/twist','/pidrone/battery','/pidrone/mode','/rosout_agg'}
   if topic not in want: continue
   m=dec.decode(r)
   if topic=='/pidrone/range': arrays['range'].append([t,m.range])
   elif topic in ('/pidrone/state','/pidrone/ekf/odometry','/pidrone/localization/odometry'):
    if topic=='/pidrone/state':p=m.pose_with_covariance.pose;v=m.twist_with_covariance.twist;name2='state'
    else:p=m.pose.pose;v=m.twist.twist;name2='ekf' if '/ekf/' in topic else 'local'
    arrays[name2].append([t]+vec(p.position)+vec(v.linear)+angles(p.orientation)+[(r['received_ns']/1e9)-t])
   elif topic=='/pidrone/imu':arrays['fc'].append([t]+angles(m.orientation))
   elif topic=='/pidrone/imu_msp':arrays['msp'].append([t]+(np.asarray(m.accelerometer)*.00478515625).tolist()+(np.asarray(m.gyroscope)*.0010652644360316954).tolist())
   elif topic=='/pidrone/imu_integrated':
    if m.valid and m.integration_time_us>0:
     arrays['integrated'].append([t]+(np.asarray(m.delta_velocity)/(m.integration_time_us/1e6)).tolist()+[m.integration_time_us/1e6,(r['received_ns']/1e9)-t])
   elif topic=='/pidrone/fly_commands':arrays['rc'].append([t,m.roll,m.pitch,m.throttle,m.yaw])
   elif topic=='/pidrone/desired/twist':arrays['desired'].append([t]+vec(m.linear)+vec(m.angular))
   elif topic=='/pidrone/battery':arrays['battery'].append([t,m.vbat])
   elif topic=='/pidrone/mode':
    if not modes or modes[-1][1]!=m.mode:modes.append([t,m.mode])
   elif topic=='/rosout_agg':logs.append([t,m.name,m.level,m.msg])
   elif topic=='/pidrone/ekf/status':
    for s in m.status:
     diags.append([t,{v.key:v.value for v in s.values}])
   elif topic=='/pidrone/ekf/vertical_trace':
    fields=['output_height','output_velocity','fusion_height','fusion_velocity','projected_height','projected_velocity','output_imu_delta_velocity','projection_imu_delta_velocity','projection_accel_bias_delta_velocity','accel_bias_up','range_sequence','range_accepted','range_innovation','range_height_before','range_height_after','range_velocity_before','range_velocity_after','range_bias_up_before','range_bias_up_after']
    arrays['trace'].append([t]+[float(getattr(m,k,float("nan"))) for k in fields])
 except (ValueError,KeyError) as e:error=str(e)
 for k,a in arrays.items():
  a=np.asarray(a);a=a[np.argsort(a[:,0],kind='stable')];arrays[k]=a
 routine=folder/'routine_log.jsonl'
 rows=[json.loads(s) for s in routine.read_text().splitlines()] if routine.exists() else []
 entry={'name':name,'cache':key+'.npz','complete':error is None,'error':error,'counts':dict(counts),'modes':modes,'logs':logs,'diagnostics':diags,'metadata':metadata,'routine':rows}
 np.savez_compressed(OUT/(key+'.npz'),**arrays)
 cache.write_text(json.dumps(entry,allow_nan=False))
 index.append(entry)
 print(name, 'complete',error is None,'modes',modes,'topics',len(counts),flush=True)
(OUT/'index.json').write_text(json.dumps([{k:v for k,v in r.items() if k in ['name','cache','complete','error','counts','modes']} for r in index],indent=2))
print('TOTAL',len(index),'FLYING',sum(any(s=='FLYING' for t,s in r['modes']) for r in index))
