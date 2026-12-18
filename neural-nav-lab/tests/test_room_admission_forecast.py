"""Cover confirmed, retained and raw-return forecasts at nonzero scan ages."""
from types import SimpleNamespace
import numpy as np
import pytest
from echorescue_nav.room_motion_forecast import MotionForecast
from echorescue_nav.room_timed_forecast import TimedForecast
from echorescue_nav.room_admission_forecast import AdmissionForecast


@pytest.mark.parametrize('acceleration',[2.,3.])
def test_exact_batch_equivalence_with_nonzero_motion_and_detection_loss(acceleration):
    rng=np.random.default_rng(986);tracks=[]
    for uncertain,retained in [(False,False),(True,True)]:
        tracks.append(SimpleNamespace(centre=np.array([6.1,5.,1.5]),half=np.array([.3,.4,1.3]),velocity=np.array([0.,.4,0.]) if not uncertain else np.zeros(3),stamp=.8,uncertain=uncertain,retained=retained))
    f=MotionForecast([5.,5.,2.],1.25,rng.normal(size=(30,3)),tracks,[(.8,5+rng.normal(size=(15,3))),(1.1,4+rng.normal(size=(15,3)))],acceleration)
    plan=rng.uniform(-.25,.25,(19,18,3));plan[:,-6:]=0;velocity=[.1,-.2,.1]
    old=TimedForecast(f).evaluate(plan,velocity);new=AdmissionForecast(f).evaluate(plan,velocity)
    for field in ['minimum','normal_minimum','loss_minimum','terminal_clearance','terminal_speed','positions','velocities']:
        np.testing.assert_allclose(getattr(new,field),getattr(old,field),atol=2e-14,rtol=0)
