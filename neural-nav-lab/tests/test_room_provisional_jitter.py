"""Real static-face history settles; coherent slow motion remains uncertain."""
import json
from pathlib import Path
import numpy as np
from echorescue_nav.room_provisional_jitter_tracking import JitterProvisionalBank
from echorescue_nav.room_provisional_settled_tracking import SettledProvisionalBank
from test_room_provisional_stable import track


def test_retained_static_centroid_history_no_longer_persists_as_a_mover():
    data=json.loads(Path('experiments/room_provisional_jitter_fixture_1/static-history.json').read_text())['case'];outputs=[]
    for cls in [SettledProvisionalBank,JitterProvisionalBank]:
        b=cls()
        for stamp,xy in data['history']:
            q=track(stamp,x=xy[0]);q.centre[1]=xy[1];r=b.update([q],[],stamp,stamp,np.array([1.7,5.,2.]))
        outputs.append(r)
    assert outputs[0] and not outputs[1]


def test_coherent_slow_translation_is_not_dismissed_as_jitter():
    b=JitterProvisionalBank()
    for i in range(25):
        q=track(i*.1,x=5.+i*.01+.005*np.sin(i));r=b.update([q],[],i*.1,i*.1,np.array([3.,5.,2.]))
    assert r and b.states[0].anchor is None
