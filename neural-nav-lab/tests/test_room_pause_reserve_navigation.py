import numpy as np
import pytest
from pathlib import Path
from echorescue_nav.room_pause_reserve_navigation import choose_staging


def test_early_pause_exit_cannot_override_a_guard_rejection():
    assert choose_staging(np.array([False,True]),np.array([10.,0.]),np.array([10.,.8]),np.array([10.,.8]))==1
    assert choose_staging(np.array([False]),np.array([10.]),np.array([10.]),np.array([10.])) is None


def test_both_pause_and_return_reserves_are_required_for_route_preference():
    assert choose_staging(np.array([True,True]),np.array([1.,0.]),np.array([1.3,1.3]),np.array([1.,1.3]))==1


def test_pause_reserve_executive_preserves_all_frozen_mission_gates():
    parent=Path('echorescue_nav/room_interval_mapped.py').read_text()
    candidate=Path('echorescue_nav/room_pause_reserve_executive.py').read_text()
    assert candidate==parent.replace('from .room_interval_navigation import MapPauseAgent as RefugeAgent','from .room_pause_reserve_navigation import PauseReserveAgent as RefugeAgent')
