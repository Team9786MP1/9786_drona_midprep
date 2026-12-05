#!/usr/bin/env python3
"""Read-only config validation. Never connects to or arms a drone."""
import argparse
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'src/drona_swarm'))
import yaml
from drona_swarm.airlink_core import validate_config
p=argparse.ArgumentParser();p.add_argument('config');p.add_argument('--structural',action='store_true');a=p.parse_args()
errors=validate_config(yaml.safe_load(Path(a.config).read_text()),flight=not a.structural)
for e in errors:print('NOT READY:',e)
print('PASS' if not errors else f'{len(errors)} unresolved configuration items')
sys.exit(bool(errors))
