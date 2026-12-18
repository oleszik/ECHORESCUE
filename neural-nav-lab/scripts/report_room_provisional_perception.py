"""Summarize development/fresh scan controls without claiming flight success."""
import argparse,json,hashlib
from pathlib import Path
ap=argparse.ArgumentParser();ap.add_argument('--output',type=Path,required=True);a=ap.parse_args();rows=[]
folders=[Path(f'experiments/room_provisional_perception_{i}') for i in range(1,9)]+[Path('experiments/room_provisional_perception_validation_1')]
for root in folders:
 if not (root/'verdict.json').exists():continue
 verdict=json.loads((root/'verdict.json').read_text());summary=json.loads((root/'summary.json').read_text());identity=json.loads((root/'identity.json').read_text());mismatch=[]
 for name,h in identity['source_sha256'].items():
  assert hashlib.sha256((root/'source_snapshot'/name).read_bytes()).hexdigest()==h,str(root/name)
  if hashlib.sha256(Path(name).read_bytes()).hexdigest()!=h:mismatch.append(name)
 positive=[c for c in summary['cases'] if c['occupants'] and c['zone']=='middle_room'];longest=0
 for c in summary['cases']:
  if c['occupants']:continue
  records=json.loads((root/f"{c['seed']}-{c['zone']}-0.json").read_text())['frames'];run=0
  for r in records:run=run+1 if r['provisional'] else 0;longest=max(longest,run)
 rows.append(dict(folder=str(root),**verdict,positive_baseline_matched_scans=sum(c['baseline_matched_risk_scans'] for c in positive),positive_candidate_matched_scans=sum(c['candidate_matched_risk_scans'] for c in positive),positive_total_scans=sum(c['scans'] for c in positive),longest_consecutive_static_caution_scans=longest,archived_sources_verified=len(identity['source_sha256']),current_source_differences=mismatch,verdict_sha256=hashlib.sha256((root/'verdict.json').read_bytes()).hexdigest()))
a.output.parent.mkdir(exist_ok=True,parents=True);a.output.write_text(json.dumps(dict(scope='Matched scan-stream diagnostics only. A persistent individual hypothesis is not the same as a continuous stream of temporary cautions. Neither metric establishes safe flight.',cohorts=rows),indent=2)+'\n');print(json.dumps(rows,indent=2))
