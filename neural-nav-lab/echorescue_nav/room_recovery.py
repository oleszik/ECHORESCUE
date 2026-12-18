"""Revised room candidate: trusted coverage, measured-map and bounded recovery.

The qualified PPO and original MissionShield remain unchanged; this candidate
uses a separate independent static-room collision guard. No controller
or recovery method receives simulator boxes or the evaluator witness route.
"""
from collections import deque
from dataclasses import replace
import numpy as np
from .room_exploration import Coverage as ReferenceCoverage,RoomExecutive as BaseExecutive
from .search_return import MissionPlan,DistressBeacon
from .robust_sensing import valid_frame
from .mission_audit import audit
from .dynamic_measured import MeasuredPlanner
from .outage_safety import RecoveryAgent
from .room_clutter_world import layout
from .geometry import raycast

def trusted_ranges(ranges):
    ranges=np.asarray(ranges,float).copy()
    ranges[(~np.isfinite(ranges))|(ranges>=9.9)|(ranges<=.1)]=0.
    return ranges

class Coverage(ReferenceCoverage):
    def update(self,stamp,position,rays,ranges,age=0.):
        # Visibility is historical, monotonic evidence. Uncertain no-return
        # beams add no free cells; finite surface returns bound each free ray.
        return super().update(stamp,position,rays,trusted_ranges(ranges),age)
    def snapshot(self):
        result=super().snapshot();result['coverage_scope']='horizontal trusted-hit-bounded free cells; uncertain no-returns excluded';return result

class TrustedPlanner(MeasuredPlanner):
    def update(self,*args,**kwargs):
        original=self.frame
        if original is not None:self.frame=replace(original,ranges=trusted_ranges(original.ranges))
        try:return super().update(*args,**kwargs)
        finally:self.frame=original

    def plan(self,position,goal,grid):
        # The executive already accepts measured arrival within 0.45 m. A
        # blocked nominal voxel need not invalidate the whole arrival region.
        from .mapping import VoxelPlanner
        VoxelPlanner.plan(self,position,goal,grid)
        if self.path:return
        from scipy.ndimage import label
        components,_=label(~grid);component=components[tuple(self.cell(position))]
        centre=self.cell(goal);candidates=[]
        for dx in range(-2,3):
            for dy in range(-2,3):
                for dz in range(-2,3):
                    cell=centre+np.array([dx,dy,dz])
                    if np.any(cell<0) or np.any(cell>=self.shape) or grid[tuple(cell)] or components[tuple(cell)]!=component:continue
                    point=self.point(cell)
                    if np.linalg.norm(point-goal)<=.4:candidates.append(point)
        for point in sorted(candidates,key=lambda p:np.linalg.norm(p-position)+np.linalg.norm(p-goal)):
            VoxelPlanner.plan(self,position,point,grid)
            if self.path:return

class RoomAgent(RecoveryAgent):
    def __init__(self,model):super().__init__(model);self.planner=TrustedPlanner()

class RoomExecutive(BaseExecutive):
    def recover_site(self,step):
        current=self.goals[self.area_index];room=current['room']
        candidates=[i for i,g in enumerate(self.goals) if i>self.area_index and (i==self.area_index+1 if current.get('transit') else g['room']==room and not g.get('transit'))]
        if candidates:
            self.area_index=candidates[0];self.observations=set();self.found=False;self.enter('outbound',step);return True
        self.aborted=True;self.enter('return',step);return False

class ProgressWatch:
    def __init__(self):self.reset()
    def reset(self):self.goal=None;self.best=np.inf;self.last_progress=0;self.positions=deque(maxlen=80)
    def stalled(self,step,position,goal):
        position=np.asarray(position);goal=np.asarray(goal)
        if self.goal is None or np.linalg.norm(self.goal-goal)>.1:
            self.reset();self.goal=goal.copy();self.last_progress=step
        distance=np.linalg.norm(position-goal)
        if distance<self.best-.15:self.best=distance;self.last_progress=step
        self.positions.append(position.copy())
        span=np.linalg.norm(np.ptp(np.array(self.positions),axis=0))
        return bool(distance>.5 and len(self.positions)==80 and step-self.last_progress>=80 and span<.55)

def observed_line_free(planner,start,end,grid):
    n=max(2,int(np.linalg.norm(np.asarray(end)-start)/planner.res*2)+1)
    cells=planner.cell(np.linspace(start,end,n))
    return bool(planner.line_free(start,end,grid) and np.all(planner.seen[tuple(cells.T)]))

def breadcrumb_return(trail,home):
    selected=[np.asarray(home).copy()]
    for point in trail:
        if np.linalg.norm(np.asarray(point)-selected[-1])>=.6:selected.append(np.asarray(point).copy())
    return [p.tolist() for p in selected[-2::-1]] if len(selected)>1 else [np.asarray(home).tolist()]

def scan_truth_position(env,history,stamp):
    # Evaluator-only time registration; never supplied to agent or shield.
    if hasattr(env,'pose_history'):
        with env.lock:samples=list(env.pose_history)
    else:samples=history[-10:]
    times=np.array([x[0] for x in samples]);positions=np.array([x[1] for x in samples])
    if stamp<times[0]-.025 or stamp>times[-1]+.025:return None
    return np.array([np.interp(stamp,times,positions[:,i]) for i in range(3)])

def execute(env,model,seed,present,plan=None,observer=None):
    """One continuous plant, sensor clock and map; exactly one reset per mission."""
    from .room_static_safety import RoomStaticShield
    plan=plan or MissionPlan();obs,_=env.reset(seed=seed);reset_count=1;env.shield=RoomStaticShield(env,static_scene=True)
    home=env.estimated_pos.copy();true_home=env.pos.copy();search_goal=env.goal.copy();beacon_position=search_goal.copy();beacon_position[2]=max(.5,beacon_position[2]-.8);sensor=DistressBeacon(seed,beacon_position,present);task=layout(seed)['task'];coverage=Coverage(task['rooms']);reference=ReferenceCoverage(task['rooms']);executive=RoomExecutive(plan,task['goals'],coverage);area_goals=[np.array(g['position']) for g in task['goals']];env.goal=area_goals[0].copy();obs=env._observation() if hasattr(env,'_observation') else env._observe();agent=RoomAgent(model);watch=ProgressWatch();recovery_events=[];measured_trail=[home.copy()]
    env.max_steps=len(area_goals)*(plan.outbound_steps+plan.search_steps)+plan.return_steps+plan.braking_steps+plan.settle_steps+10
    trace=[];samples=[];collision=False;hold_start=None;hold_drift=0.;hold_speed=0.;travel=0.;packets=[];info={};return_begin=None;home_arrival=None;return_waypoints=[];evaluation_poses=[(getattr(env,'stamp',0.),env.pos.copy())];max_coverage_overstatement=0.;minimum_body_clearance=np.inf
    for tick in range(env.max_steps):
        old_area=executive.area_index;old_phase=executive.phase;before=env.pos.copy();age=env.sensor_age;stamp=env.frame.stamp;valid=valid_frame(env.frame);ea=env.echo_age;ev=valid_frame(env.echo_frame)
        measured_trail.append(env.estimated_pos.copy())
        action=agent.act(obs,env.estimated_pos,env.control_goal if hasattr(env,'control_goal') else env.goal,env.frame,age)
        if not hasattr(env,'dynamic_scene') and not hasattr(env,'dynamic_time'):action*=.5
        obs,_,term,trunc,info=env.step(action);travel+=float(np.linalg.norm(env.pos-before));collision=bool(info['collision']);now=env.steps*env.dt
        truth_boxes=np.asarray(env.boxes);truth_gap=np.maximum(np.maximum(truth_boxes[:,0]-env.pos,env.pos-truth_boxes[:,1]),0.)
        minimum_body_clearance=min(minimum_body_clearance,float(np.linalg.norm(truth_gap,axis=1).min()-.22))
        evaluation_poses.append((getattr(env,'stamp',now),env.pos.copy()))
        mode=env.shield.emergency_mode if env.shield.emergency_mode!='normal' else env.shield.backup_mode
        trace.append(dict(step=env.steps,mission_phase=old_phase,control_sensor_age=age,control_frame_stamp=stamp,control_frame_valid=bool(valid),echo_age=ea,echo_valid=bool(ev),mode=mode,safe_command=env.shield.last_command.tolist(),clearance_certificate=bool(env.shield.certified),predicted_clearance_m=float(env.shield.last_clearance)))
        if old_phase=='hold':hold_drift=max(hold_drift,float(np.linalg.norm(env.pos-hold_start)));hold_speed=float(np.linalg.norm(env.velocity))
        # Truth is confined to this sensor adapter and the evaluator below.
        sensor_boxes=env.boxes
        if hasattr(env,'mover_positions'):
            sensor_boxes=np.concatenate((env.boxes,[np.array([pos-m.half,pos+m.half]) for pos,m in zip(env.mover_positions,env.movers)]))
        if valid_frame(env.frame):
            previous_stamp=coverage.last_stamp;coverage.update(env.frame.stamp,env.frame.position+env.frame.offset,env.frame.rays,env.frame.ranges,env.sensor_age)
            if coverage.last_stamp!=previous_stamp:
                true_scan=scan_truth_position(env,evaluation_poses,env.frame.stamp)
                if true_scan is not None:
                    origin=true_scan+env.frame.offset;reference.update(env.frame.stamp,origin,env.frame.rays,raycast(origin,env.frame.rays,env.boxes))
                    max_coverage_overstatement=max(max_coverage_overstatement,max(a-b for a,b in zip(coverage.fractions(),reference.fractions())))
        packet=sensor.measure(now,env.pos,sensor_boxes) if old_phase=='search' else None
        if packet:packets.append(packet)
        if collision or trunc:
            executive.aborted=True;executive.enter('failed',env.steps)
        else:
            if term and not info['success']:raise RuntimeError('Unexpected plant termination')
            # Goal arrival is a leg event, never a reset or a teleport. Collision
            # and time-limit termination are never cleared.
            if info['success']:env.closed=False
            arrived=bool(np.linalg.norm(env.estimated_pos-env.goal)<.45)
            if old_phase=='return' and arrived and len(return_waypoints)>1:
                return_waypoints.pop(0);env.goal=np.array(return_waypoints[0]);agent.planner.path=[];arrived=False
                obs=env._observation() if hasattr(env,'_observation') else env._observe()
            executive.update(env.steps,arrived,packet,now,stable=bool(np.linalg.norm(env.estimated_pos-home)<=.2 and np.linalg.norm(env.velocity)<=.15))
        if executive.phase in ['outbound','return'] and valid_frame(env.frame) and env.sensor_age<=.35 and watch.stalled(env.steps,env.estimated_pos,env.goal):
            event=dict(step=env.steps,phase=executive.phase,goal=env.goal.tolist(),position=env.estimated_pos.tolist())
            if executive.phase=='outbound':
                event['action']='alternate_inspection_or_portal' if executive.recover_site(env.steps) else 'abort_search_return'
            elif len(return_waypoints)>1:
                grid=agent.planner.blocked(env.estimated_pos);chosen=None
                for i,point in enumerate(return_waypoints[1:],1):
                    point=np.asarray(point)
                    if np.linalg.norm(point-env.estimated_pos)<=1.8 and observed_line_free(agent.planner,env.estimated_pos,point,grid):chosen=i
                if chosen is not None:
                    return_waypoints=return_waypoints[chosen:];env.goal=np.array(return_waypoints[0]);agent.planner.path=[];event['action']='advance_observed_free_breadcrumb'
                else:event['action']='hold_reobserve'
            else:event['action']='hold_home_target'
            recovery_events.append(event);watch.reset()
            obs=env._observation() if hasattr(env,'_observation') else env._observe()
        if executive.area_index!=old_area:
            env.goal=area_goals[executive.area_index].copy();agent.planner.path=[]
            obs=env._observation() if hasattr(env,'_observation') else env._observe()
        if executive.phase=='return' and old_phase!='return':
            return_begin=env.steps;return_waypoints=breadcrumb_return(measured_trail,home);env.goal=np.array(return_waypoints[0]);agent.planner.path=[];watch.reset()
            obs=env._observation() if hasattr(env,'_observation') else env._observe()
        if executive.phase=='settle' and old_phase!='settle':home_arrival=env.steps
        if executive.phase=='hold' and old_phase!='hold':hold_start=env.pos.copy()
        frame=env.frame;good=np.isfinite(frame.ranges)&(frame.ranges>.05)&(frame.ranges<9.9);hits=frame.position+frame.rays[good]*frame.ranges[good,None]
        route=[] if env.sensor_age>.35 or env.shield.gate.mode in ['stale','reacquire'] else [p.tolist() for p in agent.planner.path]
        echo=env.echo_frame;eg=np.isfinite(echo.ranges)&(echo.ranges>.05)&(echo.ranges<9.9);echoes=echo.position+echo.rays[eg]*echo.ranges[eg,None]
        sample=dict(area_index=executive.area_index,areas_completed=len(executive.area_results),area_count=len(area_goals),room_index=task['goals'][executive.area_index]['room'],rooms_completed=len(executive.room_results),room_count=3,coverage=coverage.snapshot(),step=env.steps,phase=executive.phase,position=env.estimated_pos.tolist(),goal=env.goal.tolist(),home=home.tolist(),route=route,lidar_hits=hits[::max(1,len(hits)//180)].tolist(),acoustic_hits=echoes.tolist(),sensor_age_s=float(env.sensor_age),echo_age_s=float(env.echo_age),safe_command=env.shield.last_command.tolist(),safety_mode=mode,recovery_mode=env.shield.gate.mode,distance_m=float(np.linalg.norm(env.estimated_pos-env.goal)),beacon_found=executive.any_found or executive.found,beacon_confirmations=len(executive.observations))
        if tick%4==0 or executive.phase!=old_phase:samples.append(sample)
        if observer and (tick%4==0 or executive.phase!=old_phase):observer(sample,info,executive)
        if executive.phase in ['complete','failed']:break
    else:executive.aborted=True;executive.enter('failed',env.steps)
    contract=audit(trace);home_error=float(np.linalg.norm(env.pos-true_home));returned=home_arrival is not None and home_error<=plan.max_home_error;settled=hold_start is not None and executive.phase=='complete' and hold_drift<=plan.max_hold_drift and hold_speed<=plan.max_hold_speed
    passed=bool(minimum_body_clearance>=.20 and all(t['clearance_certificate'] for t in trace) and max_coverage_overstatement<=.10 and executive.phase=='complete' and not executive.aborted and len(executive.room_results)==3 and len(reference.visited)==3 and min(reference.fractions())>=.80 and executive.searched and executive.found==present and returned and settled and not collision and contract['passed'])
    return dict(safety_profile='static_registered_points_v1',clearance_certificates_passed=all(t['clearance_certificate'] for t in trace),max_coverage_overstatement=max_coverage_overstatement,recovery_events=recovery_events,return_strategy='measured_outbound_breadcrumbs',room_results=executive.room_results,coverage=coverage.snapshot(),reference_coverage=reference.snapshot(),room_count=3,room_task=task,area_goals=[p.tolist() for p in area_goals],area_results=executive.area_results,area_count=len(area_goals),passed=passed,success=passed,collision=collision,seed=seed,beacon_present=present,beacon_found=executive.found,search_completed=executive.searched,correct_search_result=executive.found==present,returned=returned,settled=settled,phase=executive.phase,aborted=executive.aborted,steps=env.steps,simulation_seconds=env.steps*env.dt,reset_count=reset_count,home_error_m=home_error,hold_drift_m=hold_drift,hold_final_speed_m_s=hold_speed,min_body_clearance_m=minimum_body_clearance,max_actor_path_error_m=float(info.get('max_motion_error',0.)),hold_interruptions=sum(e['from_phase']=='hold' and e['to_phase']=='settle' for e in executive.events),path_length_m=travel,return_started_step=return_begin,home_arrival_step=home_arrival,home=home.tolist(),search_goal=search_goal.tolist(),events=executive.events,beacon_packets=packets,contract_audit=contract,samples=samples,control_trace=trace)
