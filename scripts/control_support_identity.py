#!/usr/bin/env python3
from pathlib import Path
import hashlib,sys
r=Path(sys.argv[1]);h=hashlib.sha256()
for module in ('core_jobs','core_time','core_headless_job'):
 for p in sorted((r/'core'/module).rglob('*')):
  if p.is_file() and (p.suffix in ('.c','.h') or p.name=='VERSION'):
   h.update(str(p.relative_to(r)).encode()+b'\0'+p.read_bytes()+b'\0')
print(h.hexdigest())
