"""Recompute declared-map evidence against pinned external map files."""
import argparse,hashlib,json
from pathlib import Path
from echorescue_nav.room_static_prior import load_manifest
from echorescue_nav.room_responsive_probe_evaluation import assess


def main():
    p=argparse.ArgumentParser();p.add_argument('--results',type=Path,required=True);p.add_argument('--maps',type=Path,required=True);p.add_argument('--maps-sha256',required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    rows=json.loads(a.results.read_text());audits=[dict(seed=r['seed'],backend=r['backend'],**assess(r,load_manifest(a.maps,a.maps_sha256,r['seed']))) for r in rows]
    result=dict(results_sha256=hashlib.sha256(a.results.read_bytes()).hexdigest(),map_manifest_sha256=a.maps_sha256,missions=len(rows),passed=sum(x['passed'] for x in audits),audits=audits)
    a.output.write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(dict(missions=result['missions'],passed=result['passed'])))
    return 0 if all(x['passed'] for x in audits) else 1
if __name__=='__main__':raise SystemExit(main())
