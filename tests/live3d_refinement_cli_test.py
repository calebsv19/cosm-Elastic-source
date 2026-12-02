"""Fresh-process property examples, continuation, closed schema and clamp binding."""
import argparse,json,subprocess
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('--bin',required=True);p.add_argument('--root',type=Path,required=True);p.add_argument('--matrix',type=Path);p.add_argument('--launcher-log',type=Path);a=p.parse_args();a.root.mkdir();calls=0

def run(name,args,ok=True):
 global calls
 calls+=1;roots=sum(([f'--{kind}-root',str(a.root/name/kind)] for kind in ('runtime','input','output','project')),[]);start=a.launcher_log.stat().st_size if a.launcher_log and a.launcher_log.exists() else 0
 result=subprocess.run([a.bin,'--headless',*args,*roots],capture_output=True,text=True)
 if a.launcher_log:
  with a.launcher_log.open('rb') as f:f.seek(start);result.stdout+=f.read().decode()
 (a.root/(name+'.log')).write_text(result.stdout+result.stderr);assert (result.returncode==0)==ok,(name,result.returncode,result.stdout,result.stderr)
 return result
for preset in range(17,25):
 saved=a.root/f'preset{preset}.cms';run(f'preset{preset}',['--live-3d-preset',str(preset),'--live-3d-steps','3','--live-3d-save',str(saved)]);data=json.loads(saved.read_text());assert data['schema']=='cms_live3d_restart_v7' and data['material_demo']==(preset-17)//2+1
 resumed=a.root/f'resumed{preset}.cms';continuous=a.root/f'continuous{preset}.cms';run(f'resume{preset}',['--live-3d-open',str(saved),'--live-3d-steps','2','--live-3d-save',str(resumed)]);run(f'continuous{preset}',['--live-3d-preset',str(preset),'--live-3d-steps','5','--live-3d-save',str(continuous)]);assert json.loads(resumed.read_text())==json.loads(continuous.read_text())
 if a.matrix:
  endpoint=a.matrix/f'preset{preset}-0600.cms';future=a.matrix/f'preset{preset}-future.cms';run(f'late-future{preset}',['--live-3d-open',str(endpoint),'--live-3d-steps','12','--live-3d-save',str(future)])
for name,key,value in [('bad-demo','material_demo',5),('demo-type','material_demo',True),('demo-zero','material_demo',0),('demo-contact','contact',True),('bad-schema','schema','cms_live3d_restart_v6'),('mismatch','material_demo',3),('missing','material_demo',None),('extra','load_code','x')]:
 data=json.loads((a.root/'preset17.cms').read_text())
 if value is None:data.pop(key)
 else:data[key]=value
 path=a.root/(name+'.cms');path.write_text(json.dumps(data));run(name,['--live-3d-open',str(path)],False)
# Both deliberately partial support examples must report a real contact-envelope stop.
for preset in (27,28):
 result=run(f'limit{preset}',['--live-3d-preset',str(preset),'--live-3d-steps','60'],False);assert '60degree heightfield' in result.stdout
report=dict(cases=calls,all_eight_live_examples=True,exact_fresh_process_continuation=True,clamped_source_binding=True,invalid_and_missing_demo_refused=True,limit_notices=True)
(a.root/'verification.json').write_text(json.dumps(report,indent=2)+'\n');print(json.dumps(report))
