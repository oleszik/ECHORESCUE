"""Responsive sensing only; original v24/v22 flight guards remain unchanged."""
from .room_probe_mission import execute as original_execute


def execute(env,*args,observer=None,**kwargs):
    def observed(sample,info,executive):
        sample['sensor_profile']='responsive_probes_v25'
        if observer:observer(sample,info,executive)
    row=original_execute(env,*args,observer=observed,**kwargs)
    row['safety_profile']='room_traffic_responsive_probe_v25'
    row['probe_sensor']['selection']='preempt orphaned ROI for current measured uncertain risk'
    return row
