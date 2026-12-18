"""Offline paired sensor-component benchmark; never grants flight clearance.

Truth is confined to synthetic ray generation and evaluator labels. The
statistic tested is the signed map-residual gate, not the complete tracker.
"""
import numpy as np
from .geometry import room_boxes,raycast
from .room_probe_sensor import BASE_RAYS,ProbeAttention
from .room_responsive_probe_sensor import ResponsiveAttention
from .room_dense_probe_sensor import DenseAttention
from .room_static_prior import expected_hits
from types import SimpleNamespace

PROFILES={'baseline':None,'responsive15':ResponsiveAttention,'dense117':DenseAttention}
SCENES=('static_edge','thin_crossing','between_beams','occluded_thin')


def scene_geometry(scene,t):
    static=np.concatenate((room_boxes([10,10,4]),np.array([[[7.,0.,0.],[7.2,10.,4.]],[[6.4,5.4,0.],[6.6,5.6,4.]]])))
    if scene=='occluded_thin':static=np.concatenate((static,np.array([[[5.4,4.7,0.],[5.6,5.3,4.]]])))
    if scene=='static_edge':return static,None
    if scene=='thin_crossing':centre=np.array([6.95,4.88+.4*t,2.])
    elif scene=='between_beams':centre=np.array([6.95,5.12,2.])
    elif scene=='occluded_thin':centre=np.array([6.95,5.,2.])
    else:raise ValueError(scene)
    half=np.array([.015,.01,.1]);actor=np.array([centre-half,centre+half])
    if np.any(np.all((actor[1]>static[:,0])&(actor[0]<static[:,1]),axis=1)):raise ValueError('Actor penetrates static geometry')
    return static,actor


def residual_alarm(residual,valid):
    """The signed all-return component only; no minimum support/track inference."""
    take=np.asarray(residual)[valid]
    return bool(len(take) and ((take<-.06)|(take>.10)).any())


def sample_geometry(profile,view,scene,frames=8):
    attention=None if PROFILES[profile] is None else PROFILES[profile]()
    initial_static,_=scene_geometry(scene,0.)
    initial_origin=np.array([4.,5.,2.])
    target=initial_origin+np.array([1.,0.,0.])*raycast(initial_origin,np.array([[1.,0.,0.]]),initial_static)[0]
    rows=[]
    for i in range(frames):
        t=i*.1;origin=np.array([4.,5.+(.2*t if view=='lateral' else 0.),2.])
        static,actor=scene_geometry(scene,t)
        # Shared ideal attention target is an INITIAL STATIC BASELINE return,
        # not actor truth. It deliberately favours repeatable source coverage.
        q=SimpleNamespace(centre=target,stamp=t,uncertain=True)
        extra=np.empty((0,3)) if attention is None else attention.choose(t,origin,np.eye(3),[q],0.)[0]
        rays=np.vstack((BASE_RAYS,extra));nominal=raycast(origin,rays,static)
        clean=nominal.copy() if actor is None else raycast(origin,rays,np.concatenate((static,actor[None])))
        # Fixed source ROI: the signed-source gate on rays near the declared
        # wall direction. This is not the runtime's component ownership rule.
        az=np.arctan2(rays[:,1],rays[:,0]);el=np.arctan2(rays[:,2],np.linalg.norm(rays[:,:2],axis=1))
        roi=(np.abs(az)<.13)&(np.abs(el)<.4)
        rows.append(dict(t=t,origin=origin,static=static,rays=rays,clean=clean,roi=roi,actor_hit=clean<nominal-.001))
    return rows


def run_benchmark(trials=16,seed=62026000000):
    records=[]
    for profile in PROFILES:
        for view in ('stationary','lateral'):
            for scene in SCENES:
                geometry=sample_geometry(profile,view,scene)
                for sigma in (0.,.025,.05):
                    for pose_bound in (0.,.03,.06):
                        for trial in range(trials):
                            # Paired baseline randomness across profiles,
                            # geometry classes and noise/pose treatments.
                            base=np.random.default_rng(seed+trial);extra_rng=np.random.default_rng(seed+100000+trial)
                            pose_rng=np.random.default_rng(seed+200000+trial);bias=pose_rng.uniform(-pose_bound,pose_bound,3)
                            alarm=False;visible=False;valid_actor=False;hit_rays=0;valid_rays=0;frame_alarms=0
                            for g in geometry:
                                n=len(g['rays']);m=len(BASE_RAYS)
                                noise=np.r_[base.normal(0,1,m),extra_rng.normal(0,1,n-m)]*sigma
                                dropout=np.r_[base.random(m)<.04,extra_rng.random(n-m)<.04]
                                measured=np.clip(g['clean']+noise,0,10);measured[dropout]=10.
                                roi=g['roi'];expected,_=expected_hits(g['origin']+bias,g['rays'][roi],g['static'])
                                valid=(measured[roi]>.1)&(measured[roi]<9.9)&(expected>.1)&(expected<9.9)
                                flag=residual_alarm(measured[roi]-expected,valid)
                                alarm|=flag;frame_alarms+=int(flag)
                                visible|=bool(g['actor_hit'].any());valid_actor|=bool((g['actor_hit']&~dropout).any())
                                hit_rays+=int(g['actor_hit'].sum());valid_rays+=int(valid.sum())
                            records.append(dict(profile=profile,view=view,scene=scene,noise_sigma_m=sigma,pose_component_bound_m=pose_bound,trial=trial,alarm=alarm,frame_alarms=frame_alarms,frames=len(geometry),actor_geometrically_sampled=visible,actor_survived_dropout=valid_actor,actor_hit_rays=hit_rays,valid_roi_rays=valid_rays))
    groups=[]
    keys=('profile','view','scene','noise_sigma_m','pose_component_bound_m')
    for key in dict.fromkeys(tuple(r[k] for k in keys) for r in records):
        rr=[r for r in records if tuple(r[k] for k in keys)==key];moving=key[2]!='static_edge';sampled=[r for r in rr if r['actor_geometrically_sampled']]
        groups.append(dict(zip(keys,key),sequences=len(rr),alarm_sequences=sum(r['alarm'] for r in rr),static_alarm_sequences=None if moving else sum(r['alarm'] for r in rr),geometric_miss_sequences=sum(not r['actor_geometrically_sampled'] for r in rr) if moving else None,sampled_actor_sequences=len(sampled) if moving else None,sampled_actor_no_alarm_sequences=sum(not r['alarm'] for r in sampled) if moving else None))
    ages=[dict(pose_component_bound_m=p,scan_age_s=age,sphere_radius_m=r,effective_free_tube_radius_m=r-np.sqrt(3)*p-.8*age) for p in (0.,.03,.06) for age in (0.,.1,.2) for r in (.01,.25)]
    return dict(seed=seed,trials=trials,sequences=len(records),frames_per_sequence=8,groups=groups,records=records,age_sensitivity=ages,scope='Offline residual-gate and geometric sampling benchmark, not full tracker detection, risk retirement or mission qualification. Age table is analytical, not additional independent trials. Gaussian noise is unbounded. Controlled lateral motion is evaluator-generated, not certified flight.',attention_contract='Shared initial static baseline return supplied as ideal source; attention does not receive actor truth.',dropout_probability=.04)
