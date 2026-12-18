"""Compatibility with legacy roots, including component ordering/tie breaks."""
import numpy as np
import pytest
from scipy.spatial import cKDTree
from echorescue_nav.ordered_components import ordered_labels,component_labels

def reference(n,edges):
    parent=np.arange(n)
    def root(i):
        while parent[i]!=i:parent[i]=parent[parent[i]];i=parent[i]
        return i
    for a,b in edges:
        a,b=root(a),root(b)
        if a!=b:parent[a]=b
    return np.array([root(i) for i in range(n)])

def test_exact_roots_for_ordered_cycles_duplicates_and_isolated_vertices():
    edges=np.array([[0,1],[2,3],[1,3],[0,2],[5,4],[5,4]],dtype=np.int64)
    expected=reference(7,edges)
    assert expected.tolist()==[3,3,3,3,4,4,6]
    np.testing.assert_array_equal(ordered_labels(7,edges),expected)
    np.testing.assert_array_equal(ordered_labels(0,[]),[])
    np.testing.assert_array_equal(ordered_labels(3,[]),[0,1,2])

def test_random_clouds_preserve_root_values_and_sorted_group_order():
    rng=np.random.default_rng(55001000000)
    for n in [3,20,120,400]:
        for radius in [.01,.15,.35,.8]:
            p=rng.normal(size=(n,2));edges=list(cKDTree(p).query_pairs(radius))
            old=reference(n,edges);new=component_labels(p,radius)
            np.testing.assert_array_equal(new,old)
            assert [np.flatnonzero(old==i).tolist() for i in np.unique(old)]==[np.flatnonzero(new==i).tolist() for i in np.unique(new)]

def test_radius_boundary_and_vertical_duplicate_xy_points():
    p=np.array([[0.,0.],[.35,0.],[.7,0.],[.70000000000001,0.],[0.,0.]])
    np.testing.assert_array_equal(component_labels(p,.35),reference(len(p),list(cKDTree(p).query_pairs(.35))))

def test_invalid_native_edge_indices_raise_without_returning_labels():
    for edges in [[[-1,0]],[[0,3]]]:
        with pytest.raises(ValueError):ordered_labels(3,edges)
