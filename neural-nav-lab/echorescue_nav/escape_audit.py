"""V13 frozen artifact validation, outside the control path."""
import hashlib,json
from pathlib import Path
from .conflict_audit import audit

def verify_frozen():
    d=json.loads(Path('experiments/escape_v13/frozen.json').read_text())
    for name,h in d['source_sha256'].items():
        if hashlib.sha256(Path(name).read_bytes()).hexdigest()!=h:raise ValueError('Frozen V13 source changed: '+name)
    if hashlib.sha256(Path(d['model']).read_bytes()).hexdigest()!=d['model_sha256']:raise ValueError('Frozen V13 model changed')
    return d
