#!/usr/bin/env python3
"""Read-only timing diagnosis of completed frozen campaign attempts."""
import json
from pathlib import Path
import re
import time

ROOT=Path('/home/oles/projects/ECHORESCUE/projects/reliability/campaigns/lockstep-v2')
HERE=Path(__file__).resolve().parent
rows=[];completed=0;successes=0
for path in sorted((ROOT/'attempts').glob('evaluation-*/result.json')):
    record=json.loads(path.read_text());completed+=1;successes+=record['outcome']['success']
    if record['outcome']['success']:continue
    lines=(path.parent/'process.log').read_text().splitlines()
    land=None;outputs=[]
    for line in lines:
        timestamp=re.search(r'\[([0-9]{10}\.[0-9]+)\]',line)
        if not timestamp:continue
        stamp=float(timestamp[1])
        if 'External navigation unavailable: requesting LAND' in line and land is None:land=stamp
        if 'Odom: ratio=' in line:
            ratio=re.search(r'ratio=([0-9.]+)',line);compute=re.search(r'update time=([0-9.]+)s',line)
            if ratio and compute:outputs.append({'wall':stamp,'ratio':float(ratio[1]),'compute_s':float(compute[1])})
    before=next((r for r in reversed(outputs) if land is not None and r['wall']<land),None)
    after=next((r for r in outputs if land is not None and r['wall']>land),None)
    rows.append({'case':record['case_id'],'category':record['outcome']['category'],
                 'watchdog_requests':record['metrics'].get('watchdog_land_requests'),
                 'real_time_factor':record['metrics'].get('real_time_factor_window'),
                 'last_icp_before_land':before,'first_icp_after_land':after,
                 'icp_output_gap_s':after['wall']-before['wall'] if before and after else None})
result={'snapshot_unix':time.time(),'completed':completed,'successes':successes,'failures':completed-successes,
        'failure_timings':rows,'scope':'Timing correlation, not proof of causal improvement from the proposed profile'}
(HERE/'analysis-results.json').write_text(json.dumps(result,indent=2)+'\n')
text=['# Frozen campaign: timing diagnosis','',f'Snapshot: {completed} completed attempts, {successes} successes, {completed-successes} failures. The full 100-mission campaign is not complete.','',
      '| Failed case | Watchdog requests | Previous ICP compute | Gap across LAND | Previous inlier ratio |',
      '|---|---:|---:|---:|---:|']
for r in rows:
    previous=r['last_icp_before_land'] or {}
    text.append(f"| {r['case']} | {r['watchdog_requests']} | {previous.get('compute_s')} s | {r['icp_output_gap_s']} s | {previous.get('ratio')} |")
text+=['','The compute durations are reported by ICP itself; the gaps are wall-time differences between log outputs. This narrows the investigation toward delivery/scheduling pauses, but does not identify the entire raw-lidar-to-controller delay chain.','',
       'A live read-only sample observed 92 odometry threads on the 8-vCPU VM. During a 3-second sample, 23 threads accumulated CPU time, totalling 1.29 CPU seconds. Most threads were not continuously active: thread count alone is not proof of CPU saturation. CPU pressure reported roughly 18% waiting during that observation; memory pressure was zero.','',
       'Installed PCL 1.15 normal-estimation headers explicitly request omp_get_num_procs() threads when no explicit estimator count is provided, and use num_threads(threads_) on the parallel region. The current OMP_NUM_THREADS=1 therefore is not a hard ceiling. The library probe reproduces an eight-thread explicit team and verifies OMP_THREAD_LIMIT=1 reduces it to one.','',
       'The proposed profile additionally uses passive OpenMP waiting. No safety limits, scan rates, registration thresholds, image evidence thresholds or physics settings are changed. OpenCV/TBB remain separately threaded; an environment-only OpenCV cap was not effective in the initial system-library probe and is not claimed as a fix.','',
       'No flight improvement is established yet. Compilation, normal-estimation equivalence checks and six development replays are queued after the complete baseline releases its lock. A baseline safety halt, source drift, failed numerical check or replay safety fault stops that follow-up.']
(HERE/'analysis.md').write_text('\n'.join(text)+'\n')
print('Analyzed',completed,'completed attempts; failures',completed-successes)
