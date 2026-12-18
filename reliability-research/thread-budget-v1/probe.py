#!/usr/bin/env python3
"""Small library-control check. No ROS, Gazebo, mission or benchmark changes."""
import ctypes
import json
import os
from pathlib import Path
import subprocess
import sys

ENVIRONMENT = {
    'OMP_NUM_THREADS': '1',
    'OMP_THREAD_LIMIT': '1',
    'OMP_WAIT_POLICY': 'PASSIVE',
    'OPENBLAS_NUM_THREADS': '1',
    'MKL_NUM_THREADS': '1',
}


def child():
    omp = ctypes.CDLL('libgomp.so.1')
    omp.omp_get_num_threads.restype = ctypes.c_int
    omp.omp_get_thread_limit.restype = ctypes.c_int
    omp.omp_get_max_threads.restype = ctypes.c_int
    callback_type = ctypes.CFUNCTYPE(None, ctypes.c_void_p)
    observed = []
    @callback_type
    def callback(_):
        observed.append(omp.omp_get_num_threads())
    # Match the installed PCL's explicit num_threads(threads_) request. This
    # performs no point-cloud processing; each worker only records its team size.
    omp.GOMP_parallel.argtypes = [callback_type, ctypes.c_void_p, ctypes.c_uint, ctypes.c_uint]
    omp.GOMP_parallel.restype = None
    omp.GOMP_parallel(callback, None, min(os.cpu_count() or 1, 8), 0)
    cv = ctypes.CDLL('/usr/lib/x86_64-linux-gnu/libopencv_core.so.4.10.0')
    cv.cvGetNumThreads.restype = ctypes.c_int
    return {'omp_max_threads': omp.omp_get_max_threads(),
            'omp_thread_limit': omp.omp_get_thread_limit(),
            'explicit_parallel_team_sizes': sorted(set(observed)),
            'parallel_callbacks': len(observed),
            'system_opencv_threads': cv.cvGetNumThreads(),
            'environment': {k: os.environ.get(k) for k in ENVIRONMENT}}


def main():
    if '--child' in sys.argv:
        print(json.dumps(child())); return
    baseline = dict(os.environ)
    for key in ENVIRONMENT: baseline.pop(key, None)
    baseline.update(OMP_NUM_THREADS='1', OPENBLAS_NUM_THREADS='1', MKL_NUM_THREADS='1')
    constrained = dict(baseline, **ENVIRONMENT)
    results = {}
    for name, env in [('current_policy', baseline), ('bounded_policy', constrained)]:
        result = subprocess.run([sys.executable, __file__, '--child'], env=env,
                                capture_output=True, text=True, check=True)
        results[name] = json.loads(result.stdout)
    results['passed'] = bool(results['current_policy']['explicit_parallel_team_sizes'] == [min(os.cpu_count() or 1,8)]
        and results['bounded_policy']['explicit_parallel_team_sizes'] == [1])
    results['scope'] = 'OpenMP hard-limit verification only. System OpenCV remains independently threaded; the earlier environment-only OpenCV check did not constrain it. No flight reliability or latency improvement established'
    destination = Path(__file__).with_name('probe-results.json')
    destination.write_text(json.dumps(results, indent=2)+'\n')
    print(json.dumps(results, indent=2))

if __name__ == '__main__': main()
