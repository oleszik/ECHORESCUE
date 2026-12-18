"""Development ablations only; never feeds selection or the final test protocol."""
import concurrent.futures,subprocess,os,time,json
from pathlib import Path
from echorescue_nav.training import atomic_json
root=Path('runs/robustness_v5')
while not (root/'selection.json').exists():time.sleep(5)
selected=json.loads((root/'selection.json').read_text())['selected']['model']
def evaluate(task):
 name,model,stage=task;out=root/f'ablation_{name}_stage{stage}.json'
 with (root/f'ablation_{name}_stage{stage}.log').open('a') as log:
  subprocess.run([str(Path('.venv/bin/python').absolute()),'scripts/eval_robustness.py','--model',model,'--stage',str(stage),'--count','10','--seed','2600000000','--out',str(out)],stdout=log,stderr=subprocess.STDOUT,check=True)
 rows=json.loads(out.read_text())['rows']
 return dict(model=name,stage=stage,episodes=len(rows),goals=sum(x['success'] for x in rows),collisions=sum(x['collision'] for x in rows),mean_steps=sum(x['steps'] for x in rows)/len(rows))
with concurrent.futures.ThreadPoolExecutor(2) as pool:
 scores=list(pool.map(evaluate,[(n,m,s) for n,m in [('V4','models/planner_ppo_v4/model.zip'),('V5',selected)] for s in range(4)]))
atomic_json(root/'comparison.json',dict(scope='50 development routes per model/stage; not selection or final cohort',selected_model=selected,rows=scores));print(scores,flush=True)
