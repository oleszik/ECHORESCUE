"""Summarize actual lateral proposals and an offline occluded-risk control."""
import argparse,json,hashlib
from pathlib import Path
from types import SimpleNamespace
import numpy as np
from echorescue_nav.room_lateral_navigation import lateral_targets,target_programs
from echorescue_nav.room_motion_forecast import MotionForecast,Risk
from echorescue_nav.room_admission_forecast import AdmissionForecast
from echorescue_nav.room_admission_safety import AdmissionShield
from echorescue_nav.geometry import raycast,room_boxes
from echorescue_nav.room_probe_sensor import BASE_RAYS


def occluded_control():
    p=np.array([4.,5.,2.]);centre=np.array([6.95,5.,2.]);half=np.array([.015,.01,.1])
    static=np.concatenate((room_boxes([10,10,4]),np.array([[[5.4,4.7,0.],[5.6,5.3,4.]]])))
    actor=np.array([centre-half,centre+half]);targets=lateral_targets(p,centre)
    geometrically_visible=[]
    for origin in [p,*targets]:
        a=raycast(origin,BASE_RAYS,static);b=raycast(origin,BASE_RAYS,np.concatenate((static,actor[None])))
        geometrically_visible.append(bool(np.any(b<a-.001)))
    q=Risk(centre,np.array([.5,.5,.4]),np.zeros(3),0.,True,True)
    forecast=MotionForecast(p,0.,np.array([[1.4,0.,0.]]),[q],[])
    engine=AdmissionForecast(forecast);plans=target_programs(engine,p,np.zeros(3),targets,.2)
    result=engine.evaluate(plans,np.zeros(3));guard=SimpleNamespace(engine=engine,cap=.2,anchor=None)
    valid,reserve,_,_=AdmissionShield.admission(guard,result,plans)
    if any(geometrically_visible) or valid.any():raise ValueError('Occluded retained-risk control failed')
    return dict(scope='Offline protected retained-unknown input to unchanged admission function, not a complete sensor/tracker mission. No active refuge anchor. Clean baseline ray casting at start and both targets.',actor_box=actor.tolist(),column_box=static[-1].tolist(),body_visible_at_start_and_targets=geometrically_visible,admitted=valid.tolist(),extension_bounds_m=reserve.tolist(),unknown_speed_bound_m_s=forecast.unknown_speed,retained_risk_count=len(forecast.tracks))


def main():
    p=argparse.ArgumentParser();p.add_argument('--results',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    if a.output.exists():raise ValueError('Use a new output file')
    rows=[]
    for name in ['comparison','blocker']:
        path=a.results/name/'mission-results.json';r=json.loads(path.read_text())[0];trace=r['control_trace']
        proposed=[t for t in trace if t['lateral_observation']['status']=='proposed']
        matched=[t for t in proposed if t['admission_certified'] and np.allclose(t['safe_command'],t['lateral_observation']['first_command'],atol=1e-8,rtol=0)]
        last=trace[-1]
        rows.append(dict(run=name,input_sha256=hashlib.sha256(path.read_bytes()).hexdigest(),seed=r['seed'],passed=r['passed'],steps=r['steps'],collision=r['collision'],min_body_clearance_m=r['min_body_clearance_m'],rooms_entered=r['reference_coverage']['rooms_entered'],coverage=r['reference_coverage']['coverage_by_room'],proposed_lateral_ticks=len(proposed),certified_executed_first_commands=len(matched),requested_but_lateral_inadmissible_ticks=sum(t['lateral_observation']['status']=='not_admissible' for t in trace),max_estimated_displacement_from_episode_origin_m=max(t['lateral_observation'].get('displacement_m',0.) for t in trace),max_instrumented_compute_ms=max(sum(t[k] for k in ['planner_compute_seconds','guard_compute_seconds','sensor_acquisition_seconds']) for t in trace)*1000,final={k:last[k] for k in ['admission_anchor','admission_terminal_bound_m','normal_plan_clearance_m','loss_plan_clearance_m','terminal_speed_m_s','provisional_uncertain_tracks','programmes_checked']}))
    result=dict(runs=rows,occluded_control=occluded_control(),scope='Development CPU missions and separate offline rejection control. Estimated displacement includes localization error; it is not exact physical parallax.')
    a.output.write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result))

if __name__=='__main__':main()
