"""Keep every baseline beam, add 15 phase-shifted probes in a source ROI."""
import argparse,hashlib,json
from pathlib import Path
import numpy as np
from echorescue_nav.geometry import directions,raycast,room_boxes
from benchmark_room_lidar_phase import shifted_rays


def probe_rays(phase):
    rays=directions(128,13);indices=np.flatnonzero((np.abs(np.arctan2(rays[:,1],rays[:,0]))<=.1)&(np.abs(rays[:,2])<.18))
    return shifted_rays(phase)[indices]


def probe_sequence(velocity,width):
    origin=np.array([4.,5.,2.]);static=np.concatenate([room_boxes([10,10,4]),np.array([[[7.,0.,0.],[7.2,10.,4.]]])]);rows=[]
    for t,phase in zip([.1,.2,.3],[.25,.5,.75]):
        y=5.+velocity*t;actor=np.array([[6.935,y-width/2,1.9],[6.965,y+width/2,2.1]]);rays=probe_rays(phase)
        nominal=raycast(origin,rays,static);actual=raycast(origin,rays,np.concatenate([static,actor[None]]))
        rows.append(dict(stamp=t,phase=phase,probe_count=len(rays),actor_rays=int(np.count_nonzero(actual<nominal-.001))))
    return rows


def main():
    p=argparse.ArgumentParser();p.add_argument('--paired-results',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    if a.output.exists():raise ValueError('Use a new output directory')
    a.output.mkdir(parents=True);original=json.loads(a.paired_results.read_text());rows=[]
    for case in original['cases']:
        probes=probe_sequence(case['velocity_m_s'],case['width_m']);b=case['baseline_reacquired'];extra=any(r['actor_rays'] for r in probes);c=b or extra
        rows.append(dict(case=case['case'],velocity_m_s=case['velocity_m_s'],width_m=case['width_m'],baseline_reacquired=b,augmented_reacquired=c,probes=probes))
    counts=dict(cases=len(rows),baseline_reacquired=sum(r['baseline_reacquired'] for r in rows),augmented_reacquired=sum(r['augmented_reacquired'] for r in rows),additional_reacquisitions=sum(r['augmented_reacquired'] and not r['baseline_reacquired'] for r in rows),baseline_regressions=sum(r['baseline_reacquired'] and not r['augmented_reacquired'] for r in rows),still_unobserved=sum(not r['augmented_reacquired'] for r in rows),baseline_rays_per_frame=1664,additional_probe_rays=15,additional_ray_fraction=15/1664)
    files=['scripts/benchmark_room_lidar_complement.py','scripts/benchmark_room_lidar_phase.py','echorescue_nav/geometry.py']
    result=dict(scope='Offline clean ray geometry; same fixed observer and actors as paired phase benchmark. All baseline beams preserved. Added forward source ROI probes only. No noise/dropout, physics, ROS/Gazebo integration, motion-risk retirement or model promotion.',paired_input_sha256=hashlib.sha256(a.paired_results.read_bytes()).hexdigest(),source_sha256={n:hashlib.sha256(Path(n).read_bytes()).hexdigest() for n in files},summary=counts,cases=rows,model_promoted=False)
    (a.output/'results.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(counts))
if __name__=='__main__':main()
