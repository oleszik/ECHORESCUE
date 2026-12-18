"""CPU probe sensor with the frozen v22 mission and independent guards."""
from .room_interval_mapped import execute as original_execute


def execute(env,*args,observer=None,**kwargs):
    def observed(sample,info,executive):
        sample['sensor_ray_count']=len(env.frame.rays);sample['sensor_profile']='dense_interleaved_probes_v29'
        if observer:observer(sample,info,executive)
    row=original_execute(env,*args,observer=observed,**kwargs)
    row['safety_profile']='room_traffic_dense_probe_v29';row['flight_basis']='room_traffic_interval_mapped_v22'
    row['probe_sensor']=dict(baseline_rays=1666,max_probe_rays=117,selection='responsive measured source; 13x9 interleaved rays, three phases, source ROI retained .6 s',noise='independent extra RNG, unchanged baseline noise/dropout/delay',native_supported=False,acquisitions=env.probe_acquisitions)
    by_stamp={round(r['stamp'],8):r for r in env.probe_acquisitions}
    for t in row.get('control_trace',[]):
        acquisition=by_stamp.get(round(t['step']*env.dt,8),{})
        source=by_stamp.get(round(t['control_frame_stamp'],8),{})
        t.update(sensor_acquisition_seconds=acquisition.get('observe_seconds',0.),sensor_acquired_rays=acquisition.get('ray_count',1666),sensor_control_frame_rays=source.get('ray_count',1666),sensor_attention=acquisition)
    row['sensor_and_control_deadline_passed']=all(t['planner_compute_seconds']+t['guard_compute_seconds']+t['sensor_acquisition_seconds']<=.1000001 for t in row.get('control_trace',[]))
    row['passed']=bool(row['passed'] and row['sensor_and_control_deadline_passed']);row['success']=row['passed']
    return row
