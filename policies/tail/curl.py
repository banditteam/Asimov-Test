from pathlib import Path
import subprocess,sys
walk=Path(__file__).resolve().parents[1]/'walk/walk.py'
raise SystemExit(subprocess.call([sys.executable,str(walk),'--tail','curl','--vx','0','--duration','10',*sys.argv[1:]]))
