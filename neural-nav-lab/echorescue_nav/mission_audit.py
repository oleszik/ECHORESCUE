"""Simulation Release 1.0 frozen source verification; unchanged V14 audit."""
import hashlib,json
from pathlib import Path
from .evasive_audit import audit

def verify_frozen():
    p=Path(__file__).resolve().parents[1];d=json.loads((p/'experiments/simulation_release_1/frozen.json').read_text())
    for name,h in d['source_sha256'].items():
        if hashlib.sha256((p/name).read_bytes()).hexdigest()!=h:raise ValueError('Release source changed: '+name)
    if hashlib.sha256((p/d['model']).read_bytes()).hexdigest()!=d['model_sha256']:raise ValueError('Release policy checksum mismatch')
    return d
