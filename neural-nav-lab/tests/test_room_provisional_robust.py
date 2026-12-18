"""A sampling outlier does not dominate static confidence; motion stays guarded."""
import json
from pathlib import Path
import numpy as np
from echorescue_nav.room_provisional_robust_tracking import RobustProvisionalBank
from echorescue_nav.room_provisional_jitter_tracking import JitterProvisionalBank
from test_room_provisional_stable import track


def test_retained_noisy_static_history_uses_robust_span():
    data=json.loads(Path('experiments/room_provisional_jitter_fixture_1/static-history-tail.json').read_text())['case'];outputs=[]
    for cls in [JitterProvisionalBank,RobustProvisionalBank]:
        b=cls()
        for stamp,xy in data['history']:
            q=track(stamp,x=xy[0]);q.centre[1]=xy[1];r=b.update([q],[],stamp,stamp,np.array([1.7,5.,2.]))
        outputs.append(r)
    assert outputs[0] and not outputs[1]


def test_coherent_slow_translation_cannot_settle_from_robust_span_alone():
    b=RobustProvisionalBank()
    for i in range(25):r=b.update([track(i*.1,x=5.+i*.01+.005*np.sin(i))],[],i*.1,i*.1,np.array([3.,5.,2.]))
    assert r and b.states[0].anchor is None
