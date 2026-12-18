"""Floor-plan-assisted connected-room inspection; measured horizontal coverage."""
import numpy as np
from .search_return import MissionPlan,SearchExecutive,DistressBeacon
from .robust_sensing import valid_frame
from .mission_audit import audit

class Coverage:
    """Known room interiors, observed-free cells; no simulator geometry input.

    A cell needs three distinct fresh horizontal LiDAR frames. This is planar
    visibility at flight height, not camera search or full 3D volume coverage.
    """
    def __init__(self,rooms,resolution=.5):
        self.rooms=rooms;self.resolution=resolution;self.last_stamp=-np.inf;self.visited=set()
        cells=[];owners=[]
        for i,(lo,hi) in enumerate(rooms):
            for x in np.arange(lo[0]+.4,hi[0]-.39,resolution):
                for y in np.arange(lo[1]+.4,hi[1]-.39,resolution):cells.append([x,y]);owners.append(i)
        self.cells=np.asarray(cells);self.owners=np.asarray(owners);self.counts=np.zeros(len(cells),int)
    def update(self,stamp,position,rays,ranges,age=0.):
        if not np.isfinite(stamp) or stamp<=self.last_stamp or not 0<=age<=.35:return
        if not np.all(np.isfinite(position)):return
        self.last_stamp=stamp
        for i,(lo,hi) in enumerate(self.rooms):
            if np.all(np.asarray(position)[:2]>=lo) and np.all(np.asarray(position)[:2]<=hi):self.visited.add(i)
        rays=np.asarray(rays);ranges=np.asarray(ranges)
        good=np.isfinite(ranges)&(ranges>.1)&(ranges<=10.)&(np.abs(rays[:,2])<.05)&np.all(np.isfinite(rays),axis=1)&(np.abs(np.linalg.norm(rays,axis=1)-1.)<.01)
        delta=self.cells-np.asarray(position)[:2];seen=np.zeros(len(self.cells),bool)
        for ray,distance in zip(rays[good,:2],ranges[good]):
            along=delta@ray;perp=np.linalg.norm(delta-along[:,None]*ray,axis=1)
            seen|=(along>=0)&(along<distance-.25)&(perp<.22)
        self.counts+=seen
    def fractions(self):return [float(np.mean(self.counts[self.owners==i]>=3)) for i in range(len(self.rooms))]
    def snapshot(self):return dict(coverage_by_room=self.fractions(),rooms_entered=sorted(self.visited),coverage_cells=self.cells[self.counts>=3].tolist(),coverage_scope='horizontal observed-free interior cells; three fresh frames')

class RoomExecutive(SearchExecutive):
    def __init__(self,plan,goals,coverage,threshold=.85):
        super().__init__(plan);self.goals=goals;self.coverage=coverage;self.threshold=threshold;self.area_index=0;self.area_results=[];self.room_results=[];self.any_found=False
    def update(self,step,arrived,packet,now,stable=False):
        if self.phase=='outbound' and self.goals[self.area_index].get('transit') and arrived:
            self.area_index+=1;self.enter('outbound',step);return self.phase
        previous=self.phase;super().update(step,arrived,packet,now,stable)
        if previous=='search' and self.phase=='return':
            room=self.goals[self.area_index]['room'];self.any_found|=self.found
            self.area_results.append(dict(area_index=self.area_index,room=room,found=self.found,completed_step=step))
            complete=room in self.coverage.visited and self.coverage.fractions()[room]>=self.threshold
            if complete:self.room_results.append(dict(room=room,coverage=self.coverage.fractions()[room],completed_step=step))
            candidates=[i for i,g in enumerate(self.goals) if i>self.area_index and (g['room']>room if complete else g['room']==room)]
            if not complete and not candidates:self.aborted=True
            if candidates and not self.aborted:
                self.area_index=candidates[0];self.observations=set();self.found=False;self.searched=False;self.events.pop();self.phase='search';self.enter('outbound',step)
            else:self.found=self.any_found
        return self.phase

from .room_world import layout
from .geometry import raycast

def execute(env,model,seed,present,plan=None,observer=None):
    """One continuous plant, sensor clock and map; exactly one reset per mission."""
    from .outage_safety import RecoveryAgent
    plan=plan or MissionPlan();obs,_=env.reset(seed=seed);reset_count=1
    home=env.estimated_pos.copy();true_home=env.pos.copy();search_goal=env.goal.copy();beacon_position=search_goal.copy();beacon_position[2]=max(.5,beacon_position[2]-.8);sensor=DistressBeacon(seed,beacon_position,present);task=layout(seed)['task'];coverage=Coverage(task['rooms']);reference=Coverage(task['rooms']);executive=RoomExecutive(plan,task['goals'],coverage);area_goals=[np.array(g['position']) for g in task['goals']];env.goal=area_goals[0].copy();obs=env._observation() if hasattr(env,'_observation') else env._observe();agent=RecoveryAgent(model)
    env.max_steps=len(area_goals)*(plan.outbound_steps+plan.search_steps)+plan.return_steps+plan.braking_steps+plan.settle_steps+10
    trace=[];samples=[];collision=False;hold_start=None;hold_drift=0.;hold_speed=0.;travel=0.;packets=[];info={};return_begin=None;home_arrival=None;return_waypoints=[]
    for tick in range(env.max_steps):
        old_area=executive.area_index;old_phase=executive.phase;before=env.pos.copy();age=env.sensor_age;stamp=env.frame.stamp;valid=valid_frame(env.frame);ea=env.echo_age;ev=valid_frame(env.echo_frame)
        action=agent.act(obs,env.estimated_pos,env.control_goal if hasattr(env,'control_goal') else env.goal,env.frame,age)
        if not hasattr(env,'dynamic_scene') and not hasattr(env,'dynamic_time'):action*=.5
        obs,_,term,trunc,info=env.step(action);travel+=float(np.linalg.norm(env.pos-before));collision=bool(info['collision']);now=env.steps*env.dt
        mode=env.shield.emergency_mode if env.shield.emergency_mode!='normal' else env.shield.backup_mode
        trace.append(dict(step=env.steps,mission_phase=old_phase,control_sensor_age=age,control_frame_stamp=stamp,control_frame_valid=bool(valid),echo_age=ea,echo_valid=bool(ev),mode=mode,safe_command=env.shield.last_command.tolist()))
        if old_phase=='hold':hold_drift=max(hold_drift,float(np.linalg.norm(env.pos-hold_start)));hold_speed=float(np.linalg.norm(env.velocity))
        # Truth is confined to this sensor adapter and the evaluator below.
        sensor_boxes=env.boxes
        if hasattr(env,'mover_positions'):
            sensor_boxes=np.concatenate((env.boxes,[np.array([pos-m.half,pos+m.half]) for pos,m in zip(env.mover_positions,env.movers)]))
        if valid_frame(env.frame):
            previous_stamp=coverage.last_stamp;coverage.update(env.frame.stamp,env.frame.position+env.frame.offset,env.frame.rays,env.frame.ranges,env.sensor_age)
            if coverage.last_stamp!=previous_stamp:
                reference.update(now,env.pos,env.frame.rays,raycast(env.pos,env.frame.rays,env.boxes))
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
        if executive.area_index!=old_area:
            env.goal=area_goals[executive.area_index].copy();agent.planner.path=[]
            obs=env._observation() if hasattr(env,'_observation') else env._observe()
        if executive.phase=='return' and old_phase!='return':
            return_begin=env.steps;z=float(home[2]);entered=max(coverage.visited,default=0);return_waypoints=[]
            if entered>=2:return_waypoints.extend([[7.8,task['doors'][1],z],[5.5,task['doors'][1],z]])
            if entered>=1:return_waypoints.extend([[4.4,task['doors'][0],z],[2.1,task['doors'][0],z]])
            return_waypoints.append(home.tolist());env.goal=np.array(return_waypoints[0]);agent.planner.path=[]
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
    passed=bool(executive.phase=='complete' and not executive.aborted and len(executive.room_results)==3 and len(reference.visited)==3 and min(reference.fractions())>=.80 and executive.searched and executive.found==present and returned and settled and not collision and contract['passed'])
    return dict(room_results=executive.room_results,coverage=coverage.snapshot(),reference_coverage=reference.snapshot(),room_count=3,room_task=task,area_goals=[p.tolist() for p in area_goals],area_results=executive.area_results,area_count=len(area_goals),passed=passed,success=passed,collision=collision,seed=seed,beacon_present=present,beacon_found=executive.found,search_completed=executive.searched,correct_search_result=executive.found==present,returned=returned,settled=settled,phase=executive.phase,aborted=executive.aborted,steps=env.steps,simulation_seconds=env.steps*env.dt,reset_count=reset_count,home_error_m=home_error,hold_drift_m=hold_drift,hold_final_speed_m_s=hold_speed,min_body_clearance_m=float(info.get('min_dynamic_clearance',float('nan'))),max_actor_path_error_m=float(info.get('max_motion_error',0.)),hold_interruptions=sum(e['from_phase']=='hold' and e['to_phase']=='settle' for e in executive.events),path_length_m=travel,return_started_step=return_begin,home_arrival_step=home_arrival,home=home.tolist(),search_goal=search_goal.tolist(),events=executive.events,beacon_packets=packets,contract_audit=contract,samples=samples,control_trace=trace)
