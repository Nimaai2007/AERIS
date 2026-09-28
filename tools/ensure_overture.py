from pathlib import Path
import subprocess, sys

BASE = Path(__file__).resolve().parents[1]
NODES = BASE / 'data' / 'overture_nodes.csv'
ROADS = BASE / 'data' / 'overture_roads.csv'

if NODES.exists() and ROADS.exists():
    print('Local Overture Transportation network ready.')
else:
    subprocess.check_call([sys.executable, str(BASE / 'tools' / 'import_overture.py')])
