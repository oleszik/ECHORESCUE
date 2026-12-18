import json,hashlib
from pathlib import Path
import pytest
from echorescue_nav.qualified_model import selected_card

def make(root,name,status,runtime=None):
    p=root/'models'/name;p.mkdir(parents=True);(p/'model.zip').write_bytes(b'test model bytes');card=dict(status=status,source_sha256={},model_sha256=hashlib.sha256((p/'model.zip').read_bytes()).hexdigest(),evidence_sha256={})
    if runtime:card['runtime']=runtime
    (p/'candidate.json').write_text(json.dumps(card));return p

def test_initial_gate_cannot_become_qualified_default(tmp_path):
    make(tmp_path,'planner_ppo_v14','passed_initial_evasive_gate','evasive_v14')
    with pytest.raises(ValueError,match='full qualified'):selected_card(tmp_path,'models/planner_ppo_v14')

def test_qualified_selection_rejects_changed_evidence(tmp_path):
    p=make(tmp_path,'planner_ppo_v14','passed_cpu_and_native_expanded_evasive_gates','evasive_v14');(p/'proof.json').write_text('changed');c=json.loads((p/'candidate.json').read_text());c['evidence_sha256']={'proof.json':'wrong'};(p/'candidate.json').write_text(json.dumps(c))
    with pytest.raises(ValueError,match='evidence changed'):selected_card(tmp_path,'models/planner_ppo_v14')

def test_missing_selector_preserves_qualified_v10_fallback(tmp_path):
    make(tmp_path,'planner_ppo_v10','passed_cpu_and_native_outage_gates');p,c=selected_card(tmp_path);assert p.name=='planner_ppo_v10' and c['runtime_kind']=='outage'
