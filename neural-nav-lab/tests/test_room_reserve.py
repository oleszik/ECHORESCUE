"""Fast preferred checks and retained, freshly revalidated refuge waypoints."""
import numpy as np
from echorescue_nav.room_reserve_safety import ReserveShield
from test_room_timed import sensed


def test_valid_submitted_backup_does_not_trigger_large_search():
    e=sensed(3.);e.proposed_control_plan=np.zeros((18,3));g=ReserveShield(e);g.filter(np.zeros(3),np.zeros(3))
    assert g.certified and g.plan_kind=='submitted' and g.programmes_checked==1


def test_dropouts_preserve_history_but_revoke_active_anchor_and_backup():
    e=sensed(3.);g=ReserveShield(e);g.filter([.25,0,0],np.zeros(3));old=[p.copy() for p in g.refuges]
    e.sensor_age=.36;command,_=g.filter([.5,0,0],np.zeros(3))
    assert not g.certified and g.anchor is None and g.backup is None and np.linalg.norm(command)==0
    assert len(g.refuges)==len(old) and np.allclose(g.refuges,old)


def test_early_retreat_vetoes_outward_proposals_before_hard_failure():
    e=sensed(3.);g=ReserveShield(e);g.observe(np.zeros(3));g.anchor=e.estimated_pos+[-.5,0,0];g.reserve_retreat=True
    p=np.zeros((18,3));p[:12]=[.25,0,0];e.proposed_control_plan=p
    command,_=g.select(p[0],np.zeros(3))
    assert g.certified and command[0]<=0 and g.plan_kind!='submitted' and g.programmes_checked<=88


def test_refuge_revalidation_uses_fresh_geometry_after_loss():
    e=sensed(3.);g=ReserveShield(e);g.filter([.25,0,0],np.zeros(3));assert g.refuges
    e.sensor_age=.36;g.filter([.25,0,0],np.zeros(3))
    e.sensor_age=0.
    # Fresh observations now put a wall 0.4m from the old refuge.
    e.frame.ranges[:]=.4
    for step in range(1,6):
        e.frame.stamp=step*.1;g.observe(np.zeros(3))
    assert g.anchor is None
