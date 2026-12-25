"""Run from any directory with the current Python environment."""
import json,sys,subprocess
from pathlib import Path
p=Path(__file__).resolve().parent
items={x['id']:x for x in json.loads((p/'registry.json').read_text())['skills']}
if len(sys.argv)==1 or sys.argv[1]=='--list':
    for k,x in items.items():print(k,'-',x['description'])
    sys.exit()
if sys.argv[1] not in items:raise SystemExit('Unknown skill. Use --list')
x=items[sys.argv[1]]
raise SystemExit(subprocess.call([sys.executable,'-B',str(p.parent/x['entry']),*x['args'],*sys.argv[2:]]))
