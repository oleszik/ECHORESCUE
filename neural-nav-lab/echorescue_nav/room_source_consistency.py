"""Offline source-explanation search for a declared fixed axis-aligned body.

An empty fixed-template set is NOT a general static-object classification.
Unknown shapes and measurement-model compatibility remain separate concerns.
"""
from collections import deque
from itertools import product
import numpy as np
from .geometry import raycast

WORLD=np.array([10.,10.,4.])


def _intersects_free(origin,rays,limits,lo,hi):
    parallel=np.abs(rays)<1e-10;safe=np.where(parallel,1.,rays)
    a=(lo-origin)/safe;b=(hi-origin)/safe
    near=np.where(parallel,-np.inf,np.minimum(a,b)).max(1);far=np.where(parallel,np.inf,np.maximum(a,b)).min(1)
    invalid=np.any(parallel&((origin<lo)|(origin>hi)),axis=1)
    hit=(far>=np.maximum(near,0.))&~invalid&(np.maximum(near,0.)<limits-1e-8)
    return int(np.flatnonzero(hit)[0]) if hit.any() else None


def source_roots(origin,rays,ranges,indices,half,pose_bound,range_bound):
    roots=[]
    for index in indices:
        length=np.array([max(0.,ranges[index]-range_bound),ranges[index]+range_bound])
        endpoints=origin+rays[index]*length[:,None]
        lo=np.maximum(endpoints.min(0)-pose_bound-half,half)
        hi=np.minimum(endpoints.max(0)+pose_bound+half,WORLD-half)
        if np.all(lo<=hi):roots.append(dict(ray=int(index),lo=lo.tolist(),hi=hi.tolist()))
    return roots


def exclusion_rule(lo,hi,half,boxes,origin,rays,limits,valid_indices,pose_bound):
    # Every centre in this cell penetrates this static solid. Tangency allowed.
    contained=np.all((lo>boxes[:,0]-half+1e-9)&(hi<boxes[:,1]+half-1e-9),axis=1) if len(boxes) else np.empty(0,bool)
    if contained.any():return dict(kind='static_overlap',index=int(np.flatnonzero(contained)[0]))
    # A point of the nominal ray inside this intersection is inside the body
    # for every centre in the cell and every allowed origin translation.
    midpoint=(lo+hi)/2;common_half=half-(hi-lo)/2-pose_bound
    if np.all(common_half>1e-9):
        index=_intersects_free(origin,rays[valid_indices],limits[valid_indices],midpoint-common_half,midpoint+common_half)
        if index is not None:return dict(kind='mandatory_free_ray',index=int(valid_indices[index]))
    return None


def _compatible_pose(origin,rays,ranges,valid,boxes,pose_bound,range_bound):
    offsets=[np.zeros(3)]
    if pose_bound>0:offsets += [np.array(x) for x in product(np.linspace(-pose_bound,pose_bound,5),repeat=3) if any(v!=0 for v in x)]
    for delta in offsets:
        predicted=raycast(origin+delta,rays,boxes)
        if np.all(predicted[valid]>=ranges[valid]-range_bound-1e-8):return delta,predicted
    return None,None


def _witness(centre,half,boxes,origin,rays,ranges,indices,valid,pose,static_hits,range_bound):
    if np.any(centre<half-1e-9) or np.any(centre>WORLD-half+1e-9):return None
    lo,hi=centre-half,centre+half
    if len(boxes) and np.any(np.all((hi>boxes[:,0]+1e-9)&(lo<boxes[:,1]-1e-9),axis=1)):return None
    body=raycast(origin+pose,rays,np.array([[lo,hi]]));predicted=np.minimum(static_hits,body)
    if np.any(predicted[valid]<ranges[valid]-range_bound-1e-8):return None
    explained=(body[indices]<=static_hits[indices]+1e-8)&(np.abs(body[indices]-ranges[indices])<=range_bound+1e-8)&(body[indices]<9.9)
    if not explained.any():return None
    return dict(centre=centre.tolist(),origin_translation=pose.tolist(),explained_source_ray=int(indices[np.flatnonzero(explained)[0]]),scope='Partial source explanation: no valid measured free segment contradicted. Other objects may explain other foreground returns; no future trajectory asserted.')


def fit_source(origin,rays,ranges,indices,boxes,half,*,pose_bound=.06,range_bound=.10,min_cell=.02,max_nodes=20000,enumerate_cover=False):
    origin=np.asarray(origin,float);rays=np.asarray(rays,float);ranges=np.asarray(ranges,float);indices=np.asarray(indices,int);boxes=np.asarray(boxes,float).reshape(-1,2,3);half=np.asarray(half,float)
    if origin.shape!=(3,) or half.shape!=(3,) or rays.ndim!=2 or rays.shape[1]!=3 or ranges.shape!=(len(rays),) or indices.ndim!=1 or not 1<=len(indices)<=512 or np.any(indices<0) or np.any(indices>=len(rays)):raise ValueError('Invalid source shapes')
    if not all(np.isfinite(x).all() for x in [origin,rays,half,boxes]) or np.any(half<=0) or np.any(half*2>WORLD) or np.any(np.abs(np.linalg.norm(rays,axis=1)-1.)>1e-5) or pose_bound<0 or range_bound<0 or min_cell<=0 or max_nodes<1:raise ValueError('Invalid source/body bounds')
    valid=np.flatnonzero(np.isfinite(ranges)&(ranges>.1)&(ranges<9.9))
    if not np.isin(indices,valid).all():raise ValueError('Owned source rays must be valid returns')
    pose,static_hits=_compatible_pose(origin,rays,ranges,valid,boxes,pose_bound,range_bound)
    base=dict(half_dimensions_m=half.tolist(),pose_component_bound_m=pose_bound,range_bound_m=range_bound,source_ray_count=len(indices),full_scan_rays=len(rays),unknown_shape_excluded=False,runtime_retirement_allowed=False)
    if pose is None:return dict(base,status='scan_map_compatibility_unresolved',model_excluded=False,source_witness=None,nodes=0)
    roots=source_roots(origin,rays,ranges,indices,half,pose_bound,range_bound);base.update(roots=roots,map_free_compatibility_pose=pose.tolist())
    # Face-aligned seeds improve witness discovery; exclusions never depend on
    # failing to find a sampled witness.
    found_witness=None
    for index in indices:
        point=origin+pose+rays[index]*ranges[index]
        for axis in range(3):
            centre=point.copy();centre[axis]+=np.sign(rays[index,axis])*half[axis]
            w=_witness(centre,half,boxes,origin,rays,ranges,indices,valid,pose,static_hits,range_bound)
            if w is not None:
                found_witness=w
                if not enumerate_cover:return dict(base,status='source_explanation_found',model_excluded=False,source_witness=w,nodes=0,surviving_centre_cells=roots)
    nodes=[dict(root=i,path='',lo=r['lo'],hi=r['hi']) for i,r in enumerate(roots)];queue=deque(range(len(nodes)));leaves=[];unresolved=[];limits=np.maximum(ranges-range_bound,0.)
    while queue and len(nodes)<=max_nodes:
        i=queue.pop();node=nodes[i];lo=np.array(node['lo']);hi=np.array(node['hi']);rule=exclusion_rule(lo,hi,half,boxes,origin,rays,limits,valid,pose_bound)
        if rule is not None:node['rule']=rule;leaves.append(i);continue
        centre=(lo+hi)/2;w=_witness(centre,half,boxes,origin,rays,ranges,indices,valid,pose,static_hits,range_bound)
        if w is not None:
            found_witness=w
            if not enumerate_cover:return dict(base,status='source_explanation_found',model_excluded=False,source_witness=w,nodes=len(nodes),surviving_centre_cells=[dict(lo=nodes[j]['lo'],hi=nodes[j]['hi']) for j in [i]+list(queue)+unresolved])
        axis=int(np.argmax(hi-lo))
        if hi[axis]-lo[axis]<=min_cell:node['unresolved']=True;unresolved.append(i);continue
        middle=(lo[axis]+hi[axis])/2;left_hi=hi.copy();left_hi[axis]=middle;right_lo=lo.copy();right_lo[axis]=middle
        children=[len(nodes),len(nodes)+1];node.update(axis=axis,children=children)
        nodes.extend([dict(root=node['root'],path=node['path']+'0',lo=lo.tolist(),hi=left_hi.tolist()),dict(root=node['root'],path=node['path']+'1',lo=right_lo.tolist(),hi=hi.tolist())]);queue.extend(children)
    excluded=not queue and not unresolved
    if excluded and found_witness is not None:raise AssertionError('Exclusion contradicts source witness')
    survivors=[dict(lo=nodes[j]['lo'],hi=nodes[j]['hi']) for j in list(queue)+unresolved]
    return dict(base,surviving_centre_cells=survivors,status='fixed_template_excluded' if excluded else 'unresolved_cells_or_budget',model_excluded=excluded,source_witness=found_witness,nodes=len(nodes),excluded_leaves=len(leaves),unresolved_leaves=len(unresolved),pending_cells=len(queue),certificate=nodes if excluded else None)


def verify_exclusion(result,origin,rays,ranges,indices,boxes,half,*,pose_bound=.06,range_bound=.10):
    """Recompute every rule and tree partition; sampled absence is never proof."""
    if not result.get('model_excluded') or result.get('status')!='fixed_template_excluded':return False
    try:
        origin=np.asarray(origin,float);rays=np.asarray(rays,float);ranges=np.asarray(ranges,float);indices=np.asarray(indices,int);boxes=np.asarray(boxes,float).reshape(-1,2,3);half=np.asarray(half,float);p=result['pose_component_bound_m'];e=result['range_bound_m']
        if p!=pose_bound or e!=range_bound or result['half_dimensions_m']!=half.tolist() or not len(indices):return False
        valid_source=np.isfinite(ranges[indices])&(ranges[indices]>.1)&(ranges[indices]<9.9)
        if not valid_source.all():return False
        pose=np.array(result['map_free_compatibility_pose'])
        if pose.shape!=(3,) or not np.isfinite(pose).all() or np.any(np.abs(pose)>p+1e-9):return False
        valid_scan=np.isfinite(ranges)&(ranges>.1)&(ranges<9.9)
        if np.any(raycast(origin+pose,rays,boxes)[valid_scan]<ranges[valid_scan]-e-1e-8):return False
        roots=source_roots(origin,rays,ranges,indices,half,p,e)
        if roots!=result['roots']:return False
        nodes=result['certificate'];valid=np.flatnonzero(np.isfinite(ranges)&(ranges>.1)&(ranges<9.9));limits=np.maximum(ranges-e,0.);visited=set()
        stack=[(i,r['lo'],r['hi']) for i,r in enumerate(roots)]
        while stack:
            i,lo,hi=stack.pop()
            if i in visited or not 0<=i<len(nodes):return False
            visited.add(i);n=nodes[i]
            if n['lo']!=lo or n['hi']!=hi:return False
            lo=np.array(lo);hi=np.array(hi)
            if 'rule' in n:
                if 'children' in n or exclusion_rule(lo,hi,half,boxes,origin,rays,limits,valid,p)!=n['rule']:return False
            else:
                axis=n['axis'];children=n['children']
                if axis!=int(np.argmax(hi-lo)) or len(children)!=2:return False
                middle=(lo[axis]+hi[axis])/2;left=hi.copy();left[axis]=middle;right=lo.copy();right[axis]=middle
                stack.extend([(children[0],lo.tolist(),left.tolist()),(children[1],right.tolist(),hi.tolist())])
        return len(visited)==len(nodes)
    except (KeyError,ValueError,TypeError,IndexError):return False


def propagate_cover(result,elapsed,*,speed_bound=.8):
    """Outer reachability boxes; ignores path obstacles, never underbounds speed."""
    if not np.isfinite([elapsed,speed_bound]).all() or elapsed<0 or speed_bound<0:raise ValueError('Invalid motion bounds')
    if result.get('status')=='scan_map_compatibility_unresolved':return None
    half=np.array(result['half_dimensions_m']);cells=[]
    for cell in result.get('surviving_centre_cells',[]):
        lo=np.maximum(np.array(cell['lo'])-speed_bound*elapsed,half);hi=np.minimum(np.array(cell['hi'])+speed_bound*elapsed,WORLD-half)
        if np.all(lo<=hi):cells.append([lo.tolist(),hi.tolist()])
    return cells
