"""Compare all CPU mission behavior, excluding explicit identity/timing fields."""
import argparse,hashlib,json
from pathlib import Path
EXCLUDED={'profile','safety_profile','accelerated_tracker','planner_compute_seconds','guard_compute_seconds','guard_select_seconds'}
def canonical(v):
    if isinstance(v,dict):return {k:canonical(x) for k,x in v.items() if k not in EXCLUDED}
    if isinstance(v,list):return [canonical(x) for x in v]
    return v
def digest(v):return hashlib.sha256(json.dumps(canonical(v),sort_keys=True).encode()).hexdigest()
if __name__=='__main__':
    ap=argparse.ArgumentParser();ap.add_argument('baseline',type=Path);ap.add_argument('accelerated',type=Path);ap.add_argument('--output',type=Path,required=True);a=ap.parse_args()
    old=json.loads((a.baseline/'mission-results.json').read_text());new=json.loads((a.accelerated/'mission-results.json').read_text())
    result=dict(baseline=str(a.baseline),accelerated=str(a.accelerated),excluded_fields=sorted(EXCLUDED),legacy_behavior_sha256=digest(old),fast_behavior_sha256=digest(new));result['exact']=result['legacy_behavior_sha256']==result['fast_behavior_sha256']
    a.output.parent.mkdir(exist_ok=True,parents=True);a.output.write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result,indent=2))
    if not result['exact']:raise SystemExit(1)
