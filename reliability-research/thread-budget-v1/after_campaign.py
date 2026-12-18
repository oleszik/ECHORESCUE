#!/usr/bin/env python3
"""Wait for baseline completion, then test a fixed, separate development profile."""
import fcntl
import hashlib
import json
import os
from pathlib import Path
import shlex
import subprocess
import sys
import time

HERE=Path(__file__).resolve().parent
REPO=Path('/home/oles/projects/ECHORESCUE')
BASELINE=REPO/'projects/reliability/campaigns/lockstep-v2'
sys.path.insert(0,str(REPO/'projects/reliability'))
from campaign import write_new
from run import check_frozen,execute
from probe import ENVIRONMENT
ORDER=['current_policy','bounded_policy','bounded_policy','current_policy','current_policy','bounded_policy']


def status(phase,**extra):
    (HERE/'status.json').write_text(json.dumps({'phase':phase,'updated_unix':time.time(),**extra},indent=2)+'\n')


def profile_environment(name):
    env=dict(os.environ)
    for key in ['OMP_THREAD_LIMIT','OMP_WAIT_POLICY','OPENCV_FOR_THREADS_NUM']:env.pop(key,None)
    env.update(OMP_NUM_THREADS='1',OPENBLAS_NUM_THREADS='1',MKL_NUM_THREADS='1')
    if name=='bounded_policy':env.update(ENVIRONMENT)
    return env


def main():
    status('waiting_for_frozen_campaign',note='No flight, compile or performance test runs while the baseline owns its lock')
    lock=Path('/tmp/echorescue-reliability.lock').open('a')
    fcntl.flock(lock,fcntl.LOCK_EX)
    check_frozen(BASELINE)
    protocol=json.loads((BASELINE/'protocol.json').read_text())
    records=[]
    for case in protocol['cases']:
        p=BASELINE/'attempts'/case['id']/'result.json'
        if not p.exists():raise RuntimeError('Baseline did not complete all 100 cases; investigate before starting development replays')
        records.append(json.loads(p.read_text()))
    if any(r.get('campaign_halted_for_safety') for r in records):raise RuntimeError('Baseline safety halt requires investigation')
    status('validating_normal_estimation',baseline_completed=100)
    binary=HERE/'normals_probe'
    flags=shlex.split(subprocess.check_output(['pkg-config','--cflags','--libs','pcl_features','pcl_search'],text=True))
    with (HERE/'build.log').open('x') as log:
        subprocess.run(['g++','-std=c++17','-O2','-fopenmp',str(HERE/'normals_probe.cpp'),'-o',str(binary),*flags],stdout=log,stderr=subprocess.STDOUT,check=True)
    samples={}
    for name in ['current_policy','bounded_policy']:
        run=subprocess.run([str(binary)],env=profile_environment(name),capture_output=True,text=True,check=True)
        samples[name]=json.loads(run.stdout)
        write_new(HERE/(name+'-normals.json'),samples[name])
    left=samples['current_policy']['normals'];right=samples['bounded_policy']['normals']
    max_error=0.;null_mismatch=False;finite=0
    if len(left)!=len(right) or len(left)<1000:raise RuntimeError('Normal output size mismatch')
    for a,b in zip(left,right):
        for x,y in zip(a,b):
            if (x is None)!=(y is None):null_mismatch=True
            elif x is not None:max_error=max(max_error,abs(x-y));finite+=1
    semantic={'passed':not null_mismatch and max_error<=1e-5 and finite>1000,'maximum_component_difference':max_error,'null_mask_mismatch':null_mismatch,'point_count':len(left),'scope':'Synthetic PCL normal-estimation equivalence; not flight qualification'}
    write_new(HERE/'normal-equivalence.json',semantic)
    if not semantic['passed']:raise RuntimeError('Parallel normal-estimation equivalence check failed; no flights started')
    study=REPO/'projects/reliability/campaigns/thread-budget-development-v1';study.mkdir(exist_ok=False)
    source=protocol['cases'][0]
    planned=[]
    for i,name in enumerate(ORDER):
        case=dict(source,id=f'evaluation-replay-{i+1:03d}',development_profile=name)
        planned.append(case)
    study_protocol={'scope':'Six fixed development replays of an already exposed failed layout; NOT six new evaluation missions',
        'order':ORDER,'source_baseline_case':source['id'],'backend':protocol['backend'],'mission_wall_deadline_s':900,
        'evaluation_contact_instrumented':True,'isolated_model_hashes':protocol['isolated_model_hashes'],
        'cases':planned,'candidate_environment':ENVIRONMENT,'semantic_control':semantic,
        'source_sha256':hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),'release_qualification':False}
    write_new(study/'protocol.json',study_protocol)
    outcomes=[]
    for case in planned:
        check_frozen(BASELINE)
        name=case['development_profile'];env=profile_environment(name)
        for key in ['OMP_THREAD_LIMIT','OMP_WAIT_POLICY','OPENCV_FOR_THREADS_NUM']:os.environ.pop(key,None)
        for key in ENVIRONMENT:
            if key in env:os.environ[key]=env[key]
        status('development_replay',case=case['id'],profile=name,completed=len(outcomes))
        result=execute(study,case,study_protocol)
        outcomes.append({'profile':name,'case_id':case['id'],'outcome':result['outcome'],'metrics':result['metrics'],'safety_halt':result['campaign_halted_for_safety']})
        (study/'comparison.json').write_text(json.dumps({'scope':study_protocol['scope'],'results':outcomes,'completed':len(outcomes),'planned':6},indent=2)+'\n')
        if result['campaign_halted_for_safety']:raise RuntimeError('Development replay halted for safety; preserve all evidence')
        time.sleep(3)
    status('development_complete',results=str(study/'comparison.json'),note='Not promoted; requires review and fresh evaluation')

if __name__=='__main__':
    try:main()
    except Exception as error:
        status('stopped',error=str(error));raise
