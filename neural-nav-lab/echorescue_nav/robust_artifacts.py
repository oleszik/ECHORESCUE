"""Evaluation identity checks; pending candidates may be tested, never mixed."""
import hashlib,json
from pathlib import Path

def verify_candidate(model_path):
    model=Path(model_path);card_path=model.parent/'candidate.json'
    if not card_path.exists():return  # Development/base policies have their own scope.
    card=json.loads(card_path.read_text());base=Path(__file__).resolve().parents[1]
    if hashlib.sha256(model.read_bytes()).hexdigest()!=card['model_sha256']:raise ValueError('Candidate policy checksum mismatch')
    for name,expected in card['source_sha256'].items():
        if hashlib.sha256((base/name).read_bytes()).hexdigest()!=expected:raise ValueError('Frozen source changed: '+name)
