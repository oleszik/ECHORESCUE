import numpy as np
from pathlib import Path
from echorescue_nav.room_staging_navigation import choose_staging


def test_prefers_observation_reserve_before_largest_progress():
    assert choose_staging(np.array([True,True]),np.array([0.,-0.1]),np.array([1.,1.3]),np.array([1.3,1.3]))==1


def test_keeps_route_preference_when_both_reserves_are_available():
    assert choose_staging(np.array([True,True]),np.array([0.,-0.1]),np.array([1.3,2.]),np.array([1.3,2.]))==0


def test_cannot_grant_admission_and_falls_back_to_available_reserve():
    assert choose_staging(np.array([False,True,True]),np.zeros(3),np.array([9.,.7,.9]),np.array([9.,.8,.95]))==2
    assert choose_staging(np.zeros(3,bool),np.zeros(3),np.ones(3),np.ones(3)) is None


def test_every_mission_gate_is_identical_to_frozen_executive():
    parent=Path('echorescue_nav/room_interval_mapped.py').read_text()
    candidate=Path('echorescue_nav/room_staging_executive.py').read_text()
    assert candidate==parent.replace('from .room_interval_navigation import MapPauseAgent as RefugeAgent','from .room_staging_navigation import StagingAgent as RefugeAgent')
