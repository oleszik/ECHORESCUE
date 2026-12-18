"""Promote the finished lab release only after installed-copy validation."""
import json,hashlib,shutil,re
from pathlib import Path
from echorescue_nav.mission_audit import verify_frozen
from echorescue_nav.qualified_model import selected_card
from echorescue_nav.training import atomic_json
root=Path.cwd();f=verify_frozen();b=root/'models/simulation_release_1';card=json.loads((b/'candidate.json').read_text());assert card['status']=='pending_simulation_release_install';v=card['qualification'];assert v['status']=='passed_simulation_release_gates' and v['cpu_gate'] and v['native_gate']
r=root/'runs/simulation_release_1';smoke=json.loads((r/'installed-smoke.json').read_text());assert smoke['passed'] and Path(smoke['root']).resolve()!=root.resolve() and smoke['model_sha256']==f['model_sha256'];text=(r/'installed-tests.txt').read_text();assert ' failed' not in text and int(re.search(r'(\d+) passed',text).group(1))>=v['tests']
for name in ['installed-smoke.json','installed-tests.txt']:shutil.copy2(r/name,b/'evidence'/name)
card['status']='passed_simulation_release_gates';card['installed_copy_verified']=True;card['evidence_sha256']={str(p.relative_to(b)):hashlib.sha256(p.read_bytes()).hexdigest() for p in (b/'evidence').iterdir()};atomic_json(b/'candidate.json',card);selected_card(root,'models/simulation_release_1');atomic_json(root/'models/qualified_default.json',dict(model_dir='models/simulation_release_1',runtime='mission_v15',release='Simulation Release 1.0',scope=card['scope']));print('Simulation Release 1.0 is the qualified LAB default; original application flight defaults are unchanged.')
