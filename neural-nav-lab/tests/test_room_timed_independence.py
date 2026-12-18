"""Independent observations and changing-setpoint backup regression cases."""
import numpy as np
from test_room_timed import sensed
from echorescue_nav.room_timed_safety import TimedShield
from echorescue_nav.room_timed_forecast import TimedForecast


def test_guard_rejects_programme_accepted_with_different_sensor_geometry():
    advisory=sensed(3.);actual=sensed(.7)
    plan=np.zeros((18,3));plan[:12]=[.5,0,0]
    advisory.proposed_control_plan=plan.copy();actual.proposed_control_plan=plan.copy()
    a=TimedShield(advisory);g=TimedShield(actual)
    a.filter(plan[0],np.zeros(3));assert a.plan_kind=='submitted' and a.certified
    g.filter(plan[0],np.zeros(3));assert g.plan_kind!='submitted'
    assert not np.array_equal(a.selected_plan,g.selected_plan)
    assert np.array_equal(actual.proposed_control_plan,plan)


def test_changing_direction_backup_uses_timestamps_and_brakes():
    e=sensed(1.05);g=TimedShield(e);g.observe(np.zeros(3));f=TimedForecast(g.forecast)
    plan=np.zeros((18,3));plan[:6]=[.5,0,0];plan[6:12]=[-.5,0,0]
    result=f.evaluate(plan,np.zeros(3))
    assert f.valid(result,plan)[0]
    assert g.forecast.rollout(plan[0],np.zeros(3))[0][0]<.65
    assert result.velocities[0,5,0]>0 and result.velocities[0,11,0]<0
    assert result.terminal_speed[0]<=.15
    e.proposed_control_plan=plan.copy();g.select(plan[0],np.zeros(3))
    assert g.plan_kind=='submitted' and g.certified
