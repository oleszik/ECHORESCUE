"""Original map/mission gates plus explicit sensor and whole-control timing."""
from .room_interval_evaluation import assess as previous_assess


def assess(row,prior):
    adapted=dict(row);adapted['safety_profile']='room_traffic_interval_mapped_v22';result=previous_assess(adapted,prior);gates=result['gates']
    gates['correct_profile']=row.get('safety_profile')=='room_traffic_probe_v24'
    data=row.get('probe_sensor',{});acquisitions=data.get('acquisitions',[])
    gates['sensor_configuration']=bool(data.get('baseline_rays')==1666 and data.get('max_probe_rays')==15 and data.get('native_supported') is False and row.get('backend')=='cpu' and acquisitions and all(r['baseline_ray_count']==1666 and r['ray_count'] in [1666,1681] for r in acquisitions))
    gates['sensor_density']=bool(row.get('sensor_rays') in [1666,1681] and all(t.get('sensor_control_frame_rays') in [1666,1681] for t in row.get('control_trace',[])))
    gate=all(t.get('sensor_acquisition_seconds',float('inf'))>=0 and t['planner_compute_seconds']+t['guard_compute_seconds']+t['sensor_acquisition_seconds']<=.1000001 for t in row.get('control_trace',[]))
    gates['sensor_and_control_deadline']=bool(gate and row.get('sensor_and_control_deadline_passed') is gate)
    result['passed']=bool(row.get('mission_started') and all(gates.values()));return result
