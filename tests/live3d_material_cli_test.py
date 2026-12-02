"""Fresh process material source/restart admission and legacy migration."""
import argparse,json,subprocess
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('--bin',required=True);p.add_argument('--root',type=Path,required=True);p.add_argument('--launcher-log',type=Path);a=p.parse_args();a.root.mkdir();calls=0

def run(name,data,steps=1,ok=True):
 global calls
 calls+=1;source=a.root/(name+'-input.cms');saved=a.root/(name+'-saved.cms');source.write_text(data if isinstance(data,str) else json.dumps(data));roots=sum(([f'--{kind}-root',str(a.root/name/kind)] for kind in ('runtime','input','output','project')),[])
 start=a.launcher_log.stat().st_size if a.launcher_log and a.launcher_log.exists() else 0
 result=subprocess.run([a.bin,'--headless','--live-3d-open',str(source),'--live-3d-steps',str(steps),'--live-3d-save',str(saved),*roots],capture_output=True,text=True)
 if a.launcher_log:
  with a.launcher_log.open('rb') as f:f.seek(start);result.stdout+=f.read().decode()
 (a.root/(name+'.log')).write_text(result.stdout+result.stderr);assert (result.returncode==0)==ok,(name,result.returncode,result.stdout,result.stderr)
 return json.loads(saved.read_text()) if ok else None
source=dict(schema='cms_live3d_initial_v5',speed=.02,stiffness=1,contact=True,cloth_only=False,adjacent=False,offset_m=0,tangent_mps=0,patch=True,gravity_mps2=9.81,drop_height_m=.01,supported=True,placement_x_m=.04,placement_z_m=0,contact_substeps=64,material_explicit=True,stretch_n_m=50,shear_n_m=40,bending_nm=.0001,damping_per_s=1.25)
saved=run('explicit',source,12);assert saved['schema']=='cms_live3d_restart_v6' and saved['windows']=='12'
resumed=run('resume',saved,8);continuous=run('continuous',source,20);assert resumed==continuous
fields=['material_explicit','stretch_n_m','shear_n_m','bending_nm','damping_per_s']
for key,value in [('stretch_n_m',0),('shear_n_m','20'),('bending_nm',.01),('damping_per_s',-1),('damping_per_s',float('nan')),('material_explicit',1),('material_explicit',False),('stiffness',2),('unknown_material',1)]:
 bad=dict(source);bad[key]=value;run(f'bad-{calls}',bad,ok=False)
for key in fields:
 bad=dict(source);bad.pop(key);run('missing-'+key,bad,ok=False)
run('duplicate',json.dumps(source)[:-1]+',"shear_n_m":20}',ok=False)
for key in fields[1:]:
 bad=dict(saved);bad[key]*=1.1;run('mismatch-'+key,bad,ok=False)
legacy=dict(source,schema='cms_live3d_initial_v4');[legacy.pop(k) for k in fields];legacy['stiffness']=.5
# v4 has the historical combined material semantics, not this explicit material.
old=run('legacy-v4',legacy,2);assert not old['material_explicit'] and old['stiffness']==.5
oldrestart=dict(old,schema='cms_live3d_restart_v5');[oldrestart.pop(k) for k in fields];assert run('legacy-v5',oldrestart,2)==run('legacy-v6',old,2)
# All preceding initial formats retain their old geometry, cadence and drag.
base=dict(schema='cms_live3d_initial_v1',speed=.02,stiffness=.5,contact=True,cloth_only=False,adjacent=True,offset_m=-.04,tangent_mps=.15)
for version in range(1,5):
 state=dict(base,schema=f'cms_live3d_initial_v{version}')
 if version>=2:state['patch']=False
 if version>=3:state.update(gravity_mps2=0,drop_height_m=0)
 if version>=4:state.update(supported=False,placement_x_m=0,placement_z_m=0,contact_substeps=0)
 result=run('legacy-initial'+str(version),state,2);assert not result['material_explicit'] and result['stiffness']==.5
report=dict(cases=calls,explicit_source=True,exact_restart_future=True,legacy_initial_versions=[1,2,3,4],legacy_restart_v5=True,material_source_mismatch_refused=True,release_ready=False)
(a.root/'verification.json').write_text(json.dumps(report,indent=2)+'\n');print(json.dumps(report))
