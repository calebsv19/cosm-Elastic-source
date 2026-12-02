#!/usr/bin/env python3
"""Fresh-process live execution, parameter overrides, restart and refusal."""
import argparse,hashlib,json,subprocess
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('--bin',required=True);p.add_argument('--root',type=Path,required=True);p.add_argument('--launcher-log',type=Path);a=p.parse_args();a.root.mkdir();calls=0

def run(name,args,ok=True):
 global calls
 calls+=1;r=a.root/name
 roots=sum(([f'--{kind}-root',str(r/kind)] for kind in ('runtime','input','output','project')),[])
 start=a.launcher_log.stat().st_size if a.launcher_log and a.launcher_log.exists() else 0
 result=subprocess.run([a.bin,'--headless',*args,*roots],capture_output=True,text=True)
 if a.launcher_log:
  with a.launcher_log.open('rb') as f:f.seek(start);result.stdout+=f.read().decode('utf-8')
 (a.root/(name+'.log')).write_text(result.stdout+result.stderr)
 assert (result.returncode==0)==ok,(name,result.returncode,result.stdout,result.stderr)
 return result

initial=a.root/'initial.cms';resume=a.root/'resumed.cms';variation=a.root/'variation.cms'
run('initial',['--live-3d-preset','0','--live-3d-steps','600','--live-3d-save',str(initial)])
v=json.loads(initial.read_text());assert v['windows']=='600';assert hashlib.sha256(bytes.fromhex(v['cloth_checkpoint'])).hexdigest()==v['cloth_sha256']
run('resume',['--live-3d-open',str(initial),'--live-3d-steps','60','--live-3d-save',str(resume)]);assert json.loads(resume.read_text())['windows']=='660'
run('variation',['--live-3d-preset','0','--live-3d-speed','.2','--live-3d-stiffness','2','--live-3d-steps','60','--live-3d-save',str(variation)])
w=json.loads(variation.read_text());assert w['speed']==.2 and w['stiffness']==2 and w['windows']=='60'
for name,key,value in [('checksum','cloth_sha256','0'*64),('clock','windows','601'),('extra','library','untrusted.dylib')]:
 bad=a.root/(name+'.cms');data=dict(v);data[key]=value;bad.write_text(json.dumps(data));run(name,['--live-3d-open',str(bad),'--live-3d-steps','1'],False)
run('invalid-speed',['--live-3d-preset','0','--live-3d-speed','nan'],False)
run('missing-preset',['--live-3d-steps','2'],False)
source=dict(schema='cms_live3d_initial_v1',speed=.02,stiffness=1,contact=True,cloth_only=False,adjacent=True,offset_m=-.04,tangent_mps=.15)
path=a.root/'agent.cms';path.write_text(json.dumps(source));seam=a.root/'seam.cms'
run('agent-initial',['--live-3d-open',str(path),'--live-3d-steps','90','--live-3d-save',str(seam)])
z=json.loads(seam.read_text());assert z['schema']=='cms_live3d_restart_v6' and z['adjacent'] and z['windows']=='90'
run('agent-continue',['--live-3d-open',str(seam),'--live-3d-steps','30'])
for name,key,value in [('bad-offset','offset_m',.061),('bad-direction','tangent_mps',.301),('bad-type','adjacent',1),('bad-extra','code','x'),('missing','speed',None)]:
 data=dict(source)
 if value is None:del data[key]
 else:data[key]=value
 bad=a.root/(name+'.cms');bad.write_text(json.dumps(data));run(name,['--live-3d-open',str(bad)],False)
bad=a.root/'duplicate.cms';bad.write_text(json.dumps(source)[:-1]+',"speed":0.03}')
run('duplicate',['--live-3d-open',str(bad)],False)
legacy_base=dict(v)
for key in ('material_explicit','stretch_n_m','shear_n_m','bending_nm','damping_per_s'):legacy_base.pop(key)
legacy=dict(legacy_base);legacy['schema']='cms_live3d_restart_v1'
for key in ('adjacent','offset_m','tangent_mps','patch','gravity_mps2','drop_height_m','supported','placement_x_m','placement_z_m','contact_substeps','correction_work_j','pair_loss_j'):legacy.pop(key)
old=a.root/'legacy.cms';old.write_text(json.dumps(legacy));run('legacy-restart',['--live-3d-open',str(old),'--live-3d-steps','1'])
legacy2=dict(legacy_base);legacy2['schema']='cms_live3d_restart_v2';legacy2.pop('patch');legacy2.pop('gravity_mps2');legacy2.pop('drop_height_m')
for key in ('supported','placement_x_m','placement_z_m','contact_substeps','correction_work_j','pair_loss_j'):legacy2.pop(key)
old2=a.root/'legacy2.cms';old2.write_text(json.dumps(legacy2));run('legacy2-restart',['--live-3d-open',str(old2),'--live-3d-steps','1'])
patch=dict(source,schema='cms_live3d_initial_v2',patch=True,adjacent=False,offset_m=-.18)
path2=a.root/'patch.cms';path2.write_text(json.dumps(patch));savedpatch=a.root/'patch-saved.cms'
run('patch-initial',['--live-3d-open',str(path2),'--live-3d-steps','180','--live-3d-save',str(savedpatch)])
q=json.loads(savedpatch.read_text());assert q['patch'] and q['windows']=='180' and q['offset_m']==-.18
run('patch-resume',['--live-3d-open',str(savedpatch),'--live-3d-steps','30'])
for name,key,value in [('patch-conflict','adjacent',True),('patch-range','offset_m',.241),('patch-type','patch',1),('patch-missing','patch',None),('patch-legacy-schema','schema','cms_live3d_initial_v1')]:
 data=dict(patch)
 if value is None:del data[key]
 else:data[key]=value
 bad=a.root/(name+'.cms');bad.write_text(json.dumps(data));run(name,['--live-3d-open',str(bad)],False)
# v3 restarts retain the old zero-gravity profile exactly.
legacy3=dict(legacy_base,schema='cms_live3d_restart_v3');legacy3.pop('gravity_mps2');legacy3.pop('drop_height_m')
for key in ('supported','placement_x_m','placement_z_m','contact_substeps','correction_work_j','pair_loss_j'):legacy3.pop(key)
old3=a.root/'legacy3.cms';old3.write_text(json.dumps(legacy3));run('legacy3-restart',['--live-3d-open',str(old3),'--live-3d-steps','1'])
drop=json.loads((Path(__file__).resolve().parents[1]/'examples/live3d/drop_earth.cms').read_text());path3=a.root/'drop.cms';path3.write_text(json.dumps(drop));saveddrop=a.root/'drop-saved.cms'
run('drop-initial',['--live-3d-open',str(path3),'--live-3d-steps','4','--live-3d-save',str(saveddrop)])
d=json.loads(saveddrop.read_text());assert d['gravity_mps2']==9.81 and d['drop_height_m']==.01 and d['windows']=='4'
run('drop-continue',['--live-3d-open',str(saveddrop),'--live-3d-steps','1'])
run('drop-partial',['--live-3d-open',str(saveddrop),'--live-3d-steps','600'],False)
for name,key,value in [('drop-gravity','gravity_mps2',10),('drop-height','drop_height_m',.021),('drop-support','patch',False),('drop-bool','gravity_mps2',True),('drop-missing','drop_height_m',None),('drop-unknown','force_code','x')]:
 data=dict(drop)
 if value is None:del data[key]
 else:data[key]=value
 bad=a.root/(name+'.cms');bad.write_text(json.dumps(data));run(name,['--live-3d-open',str(bad)],False)
legacy4=dict(legacy_base,schema='cms_live3d_restart_v4')
for key in ('supported','placement_x_m','placement_z_m','contact_substeps','correction_work_j','pair_loss_j'):legacy4.pop(key)
old4=a.root/'legacy4.cms';old4.write_text(json.dumps(legacy4));run('legacy4-restart',['--live-3d-open',str(old4),'--live-3d-steps','1'])
supported=json.loads((Path(__file__).resolve().parents[1]/'examples/live3d/supported_offset.cms').read_text());source4=a.root/'supported.cms';source4.write_text(json.dumps(supported));supportsave=a.root/'supported-saved.cms'
run('supported-initial',['--live-3d-open',str(source4),'--live-3d-steps','120','--live-3d-save',str(supportsave)])
s=json.loads(supportsave.read_text());assert s['supported'] and s['contact_substeps']==64 and s['windows']=='120' and s['schema']=='cms_live3d_restart_v6'
run('supported-continue',['--live-3d-open',str(supportsave),'--live-3d-steps','30'])
for name,key,value in [('support-x','placement_x_m',.181),('support-z','placement_z_m',-.181),('support-step','contact_substeps',12),('support-fraction','contact_substeps',32.5),('support-step-type','contact_substeps',True),('support-conflict','supported',False),('support-missing','supported',None),('support-field','code','x')]:
 data=dict(supported)
 if value is None:del data[key]
 else:data[key]=value
 bad=a.root/(name+'.cms');bad.write_text(json.dumps(data));run(name,['--live-3d-open',str(bad)],False)
bad=a.root/'support-ledger.cms';data=dict(s);data['correction_work_j']+=.1;bad.write_text(json.dumps(data));run('support-ledger',['--live-3d-open',str(bad)],False)
escape=dict(supported,placement_x_m=.18,placement_z_m=.18);escape_path=a.root/'escape.cms';escape_path.write_text(json.dumps(escape));result=run('support-escape',['--live-3d-open',str(escape_path),'--live-3d-steps','120'],False);assert 'bounded contact patch' in result.stdout
print(json.dumps(dict(schema='cms_live3d_cli_test_v1',fresh_process_cases=calls,initial_time_s=10,resumed_time_s=11,parameter_override=True,checksum_clock_extra_code_field_refused=True)))
