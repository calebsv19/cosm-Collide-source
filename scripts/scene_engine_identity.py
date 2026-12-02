#!/usr/bin/env python3
"""Scene schema/cadence/physics/compiler boundary, independent of transport instance."""
import argparse,hashlib,json,subprocess,sys
from pathlib import Path
R=Path(__file__).resolve().parents[1]
p=argparse.ArgumentParser();p.add_argument('--compiler',required=True);p.add_argument('--flags',default='');p.add_argument('--support-compiler');p.add_argument('--support-flags',default='');p.add_argument('--shared-root',required=True);a=p.parse_args()
base=subprocess.check_output([sys.executable,str(R/'scripts/session_engine_identity.py'),'--compiler',a.compiler,'--flags='+a.flags,'--shared-root',a.shared_root],text=True).strip()
files={}
for folder in [R/'src/interop',R/'src/artifacts',Path(a.shared_root)/'core/core_scene_compile',Path(a.shared_root)/'core/core_time']:
 for f in sorted(folder.rglob('*')):
  if f.is_file() and (f.suffix in ['.c','.h'] or f.name=='VERSION'):
   if 'build' in f.parts:continue
   key=str(f.relative_to(R)) if f.is_relative_to(R) else 'shared/'+str(f.relative_to(Path(a.shared_root)))
   files[key]=hashlib.sha256(f.read_bytes()).hexdigest()
files['generator']=hashlib.sha256(Path(__file__).read_bytes()).hexdigest()
import shutil
support=None
if a.support_compiler:
 c=Path(shutil.which(a.support_compiler) or a.support_compiler);support=dict(policy='shared_scene_compile_clang_c_abi_v1',compiler_sha256=hashlib.sha256(c.read_bytes()).hexdigest(),flags=a.support_flags)
print(hashlib.sha256(json.dumps(dict(schema='ball_collision_scene_engine_v1',base=base,sources=files,support=support),sort_keys=True,separators=(',',':')).encode()).hexdigest())
