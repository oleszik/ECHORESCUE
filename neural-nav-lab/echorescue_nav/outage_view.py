"""Read-only health display: stale map retained, active route/forecast withheld."""
from .dynamic_view import DynamicFlightView
from .training import atomic_json
class OutageFlightView(DynamicFlightView):
    def publish(self,env,rotation,offset,trail,episode,family,info=None):
        mode=env.shield.gate.mode;s=super().publish(env,rotation,offset,trail,episode,family+' · RECOVERY '+mode,info)
        s.update(recovery_mode=mode,scan_stamp=env.frame.stamp)
        if env.sensor_age>.35 or mode in ['stale','reacquire']:
            s.update(route=[],waypoint=None,motion_prediction=[],motion_tracks=[])
        atomic_json(self.output,s);self.latest=s;return s
