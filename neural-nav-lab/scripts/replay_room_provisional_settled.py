"""Replay identical saved measured clusters; actor labels are scoring only."""
import argparse,json,hashlib
from pathlib import Path
from types import SimpleNamespace
import numpy as np
from echorescue_nav.room_provisional_settled_tracking import SettledProvisionalBank as ProvisionalBank
from echorescue_nav.room_traffic_world import layout
from echorescue_nav.dynamic_scenes import Mover
ap=argparse.ArgumentParser();ap.add_argument('--input',type=Path,required=True);ap.add_argument('--output',type=Path,required=True);a=ap.parse_args();rows=json.loads(a.input.read_text());bank=ProvisionalBank();actors=[Mover.from_dict(m) for m in layout(34010000000)['movers']];records=[]
for row in rows:
 tracks=[SimpleNamespace(**{k:np.array(v) if k in ['centre','half','velocity'] else v for k,v in q.items()}) for q in row['tracks']]
 # Historical probe did not retain wall-span metadata. Empty spans are an
 # explicitly conservative replay; full fresh-scan controls include the spans.
 risks=bank.update(tracks,[],row['now'],row['now'],np.array(row['position']))
 matched=[q for q in risks if any(np.all(np.abs(q.centre-m.position(q.stamp))<=m.half+.2) for m in actors)]
 records.append(dict(step=row['step'],provisional=len(risks),matched=len(matched),baseline_risks=row['risk_count']))
result=dict(scope='Same saved clusters; no navigation or physical dynamics; no wall-span metadata; evaluator-only actor association with 0.20m padding',input_sha256=hashlib.sha256(a.input.read_bytes()).hexdigest(),tracking_sha256=hashlib.sha256(Path('echorescue_nav/room_provisional_settled_tracking.py').read_bytes()).hexdigest(),first_candidate_matched_step=next((r['step'] for r in records if r['matched']),None),first_baseline_risk_step=next((r['step'] for r in records if r['baseline_risks']),None),candidate_matched_reacquisition_step=next((r['step'] for r in records if r['step']>=199 and r['matched']),None),records=records)
a.output.parent.mkdir(exist_ok=True,parents=True);a.output.write_text(json.dumps(result,indent=2)+'\n');print(json.dumps({k:v for k,v in result.items() if k!='records'},indent=2))
