"""Exact legacy labels/order, with only integer union-find moved into C++."""
import ctypes
from functools import lru_cache
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree

@lru_cache(maxsize=1)
def native():
    path=Path(__file__).with_name('_ordered_components.so')
    if not path.exists():raise RuntimeError('Run scripts/build_ordered_components.py first')
    lib=ctypes.CDLL(str(path));f=lib.ordered_components
    ptr=np.ctypeslib.ndpointer(dtype=np.int64,flags='C_CONTIGUOUS')
    f.argtypes=[ctypes.c_int64,ctypes.c_int64,ptr,ptr];f.restype=ctypes.c_int
    return lib,f

def ordered_labels(count,edges):
    if not isinstance(count,(int,np.integer)) or count<0:raise ValueError('Invalid vertex count')
    edges=np.ascontiguousarray(edges,dtype=np.int64).reshape(-1,2)
    result=np.empty(count,dtype=np.int64)
    _,f=native();status=f(count,len(edges),edges,result)
    if status==1:raise ValueError('Invalid edge index')
    if status:raise RuntimeError('Clustering allocation failed')
    return result

def component_labels(points,radius):
    # Keep SciPy's exact original query and Python set iteration order. Roots
    # determine group ordering and assignment tie breaks in the frozen tracker.
    pairs=cKDTree(points).query_pairs(radius)
    edges=np.array(list(pairs),dtype=np.int64).reshape(-1,2)
    return ordered_labels(len(points),edges)
