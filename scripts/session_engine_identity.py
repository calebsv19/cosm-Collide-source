#!/usr/bin/env python3
"""Build-bound exact checkpoint engine identity; no generated source/cache."""
import argparse,hashlib,json,platform,shutil
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
p=argparse.ArgumentParser();p.add_argument('--compiler',required=True);p.add_argument('--flags',default='');p.add_argument('--shared-root',required=True);a=p.parse_args()
compiler=Path(shutil.which(a.compiler) or a.compiler)
if not compiler.is_file(): raise SystemExit('selected checkpoint compiler does not exist: '+str(compiler))
files={}
for folder in ['src/session','src/physics','src/data','src/scene','src/catalog','src/schedule']:
 for f in sorted((ROOT/folder).rglob('*')):
  if f.is_file() and f.suffix in ['.c','.h']: files[str(f.relative_to(ROOT))]=hashlib.sha256(f.read_bytes()).hexdigest()
shared=Path(a.shared_root)
for module in ['core_collision3d','core_sim','core_space','core_scene','core_object','core_units','core_io','core_base']:
 for folder in ['src','include']:
  for f in sorted((shared/'core'/module/folder).rglob('*')):
   if f.is_file() and f.suffix in ['.c','.h']: files['shared/'+str(f.relative_to(shared))]=hashlib.sha256(f.read_bytes()).hexdigest()
version=shared/'core/core_collision3d/VERSION'
if not version.is_file(): raise SystemExit('required core_collision3d VERSION is missing')
files['shared/core/core_collision3d/VERSION']=hashlib.sha256(version.read_bytes()).hexdigest()
for f in sorted((shared/'shape/external/cjson').glob('*')):
 if f.is_file() and f.suffix in ['.c','.h']: files['shared/'+str(f.relative_to(shared))]=hashlib.sha256(f.read_bytes()).hexdigest()
files['identity_generator']=hashlib.sha256(Path(__file__).read_bytes()).hexdigest()
payload={'schema':'ball_checkpoint_engine_v1','sources':files,'compiler':hashlib.sha256(compiler.read_bytes()).hexdigest(),'flags':a.flags,'machine':platform.machine(),'platform':platform.system(),'os_release':platform.release(),'os_version':platform.version()}
print(hashlib.sha256(json.dumps(payload,sort_keys=True,separators=(',',':')).encode()).hexdigest())
