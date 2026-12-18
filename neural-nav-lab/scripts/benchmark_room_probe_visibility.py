"""Physical counterexamples to source-surface support implying region clearance."""
import argparse,json,hashlib
from pathlib import Path
import numpy as np
from echorescue_nav.geometry import directions,room_boxes,raycast
from echorescue_nav.robust_sensing import ScanFrame
from echorescue_nav.room_probe_visibility import coverage_fields


def cases():
    p=np.array([4.,5.,2.]);base=np.vstack((directions(128,13),[[0,0,1],[0,0,-1]]));ids=np.flatnonzero((np.abs(np.arctan2(base[:,1],base[:,0]))<=.1)&(np.abs(base[:,2])<.18));angle=.75*2*np.pi/128;c,s=np.cos(angle),np.sin(angle);extra=base[ids]@np.array([[c,-s,0],[s,c,0],[0,0,1.]]).T;rays=np.vstack((base,extra));source=np.flatnonzero((base[:,0]>.98)&(np.abs(base[:,2])<.18)&(np.abs(np.arctan2(base[:,1],base[:,0]))<=.05));outer=room_boxes([10,10,4]);back=np.array([[[7.,0.,0.],[7.2,10.,4.]]]);results=[]
    for name,radius,actor,occluder in [('between_beams',.01,np.array([[6.935,5.11,1.9],[6.965,5.13,2.1]]),np.empty((0,2,3))),('behind_mapped_occluder',.25,np.array([[6.25,4.75,1.75],[6.75,5.25,2.25]]),np.array([[[5.4,4.4,0.],[5.6,5.6,4.]]]))]:
        static=np.concatenate((outer,back,occluder))
        if np.any(np.all((actor[1]>static[:,0])&(actor[0]<static[:,1]),axis=1)):raise AssertionError('Actor penetrates declared static map')
        nominal=raycast(p,rays,static);measured=raycast(p,rays,np.concatenate((static,actor[None])));f=ScanFrame(.3,p,rays,measured,np.zeros(3));centre=actor.mean(0);fields=coverage_fields(centre[None],f,.3,static,radius,pose_component_bound=0.,range_bound=0.)
        results.append(dict(case=name,actor_box=actor.tolist(),sphere_radius_m=radius,baseline_actor_rays=int(np.count_nonzero(measured[:len(base)]<nominal[:len(base)]-.001)),probe_actor_rays=int(np.count_nonzero(measured[len(base):]<nominal[len(base):]-.001)),source_surface_locations_matching=int(np.count_nonzero(np.abs(measured[source]-nominal[source])<=.06)),source_surface_locations=len(source),actor_centre_not_excluded=bool(fields['margin'][0]<0.),nominal_hole_margin_m=float(fields['nominal_hole_margin'][0]),actual_actor_centre=centre.tolist()))
    return results


def main():
    p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    if a.output.exists():raise ValueError('Use a new output file')
    result=dict(scope='Clean ray-cast counterexamples; actor geometry is evaluator-only. The first is a physical continuation of the .4m/s source alias. No uncertainty retirement.',cases=cases(),source_sha256={n:hashlib.sha256(Path(n).read_bytes()).hexdigest() for n in ['echorescue_nav/room_probe_visibility.py','scripts/benchmark_room_probe_visibility.py','echorescue_nav/geometry.py']})
    result['correctly_refused_clearance']=all(r['actor_centre_not_excluded'] for r in result['cases']);a.output.write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result))
    return 0 if result['correctly_refused_clearance'] else 1
if __name__=='__main__':raise SystemExit(main())
