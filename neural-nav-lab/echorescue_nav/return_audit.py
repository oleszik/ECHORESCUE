"""V12 frozen artifact validation, outside the control path."""
import hashlib,json
from pathlib import Path
from .conflict_audit import audit

def verify_frozen():
    d=json.loads(Path('experiments/return_v12/frozen.json').read_text())
    for name,h in d['source_sha256'].items():
        if hashlib.sha256(Path(name).read_bytes()).hexdigest()!=h:raise ValueError('Frozen V12 source changed: '+name)
    if hashlib.sha256(Path(d['model']).read_bytes()).hexdigest()!=d['model_sha256']:raise ValueError('Frozen V12 model changed')
    return d
