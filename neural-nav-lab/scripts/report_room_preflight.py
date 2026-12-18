"""Keep launch-policy compliance separate from full mission qualification."""
import argparse,json,hashlib
from pathlib import Path
from echorescue_nav.room_preflight_evaluation import assess
import report_room_provisional as mission_report
mission_report.PROFILES['room_traffic_preflight_v20']='room_preflight_evaluation'

if __name__=='__main__':
    ap=argparse.ArgumentParser();ap.add_argument('folders',type=Path,nargs='+');ap.add_argument('--output',type=Path,required=True);a=ap.parse_args();cases=[]
    for folder in a.folders:
        path=folder/'mission-results.json'
        for r in json.loads(path.read_text()):
            checked=assess(r)
            c={k:r[k] for k in ['seed','backend','beacon_present','mission_started','preflight_refused','steps','mission_step_calls','reset_count','phase','passed','collision','min_body_clearance_m']}
            c.update(folder=str(folder),preflight=r['preflight'],preflight_protocol_passed=checked['preflight_protocol_passed'],qualified=False,mission_results_sha256=hashlib.sha256(path.read_bytes()).hexdigest())
            if r['mission_started']:c['mission_audit']=mission_report.summarize(folder)['cases'][0]
            else:c['failed_mission_gates']=[k for k,v in checked['gates'].items() if not v]
            cases.append(c)
    result=dict(status='development_only_not_qualified',cases=cases,attempted=len(cases),admitted=sum(c['mission_started'] for c in cases),refused=sum(c['preflight_refused'] for c in cases),preflight_protocol_passed=sum(c['preflight_protocol_passed'] for c in cases),complete_missions=sum(c['passed'] for c in cases))
    a.output.parent.mkdir(exist_ok=True,parents=True);a.output.write_text(json.dumps(result,indent=2)+'\n');print(json.dumps({k:v for k,v in result.items() if k!='cases'}))
