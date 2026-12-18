"""Experimental room mission with measured motion safety; static candidate preserved."""
import numpy as np
from time import perf_counter
from .room_admission_forecast import AdmissionForecast
from .room_refuge_continuity import witness as continuity_witness
from .room_continuity_launch import pack as pack_launch,evaluate as evaluate_launch
from .room_fast_surface_tracking import GapAwareTracker as FastTracker
from .room_recovery import (TrustedPlanner,Coverage,ReferenceCoverage,RoomExecutive,RoomAgent,ProgressWatch,
    observed_line_free,breadcrumb_return,scan_truth_position)
from .search_return import MissionPlan,DistressBeacon
from .robust_sensing import valid_frame
from .room_timed_forecast import TimedForecast
from .mission_audit import audit
from .geometry import raycast
from .room_uncertain_world import layout,evaluation_boxes

from .room_continuity_navigation import ContinuityAgent as RefugeAgent
from .room_continuity_safety import ContinuityShield as GuardBase

class RefugeShield(GuardBase):
    def filter(self,command,velocity,*args,**kwargs):
        self.requested_command=np.asarray(command).copy()
        return super().filter(command,velocity,*args,**kwargs)


class TrafficProgressWatch(ProgressWatch):
    def reset(self):
        from collections import deque
        super().reset();self.positions=deque(maxlen=200)
    def stalled(self,step,position,goal):
        # Wait through a bounded traffic obstruction before abandoning a site.
        super().stalled(step,position,goal)
        distance=np.linalg.norm(np.asarray(position)-goal)
        span=np.linalg.norm(np.ptp(np.array(self.positions),axis=0))
        return bool(distance>.5 and len(self.positions)==200 and step-self.last_progress>=200 and span<.55)

def portal_approach_arrival(position,goal_spec,task,planner):
    if not goal_spec.get('transit'):return False
    p=np.asarray(position);g=np.asarray(goal_spec['position']);room=goal_spec['room']
    if not (p[0]>=g[0]-.45 and abs(p[1]-g[1])<=.55 and abs(p[2]-g[2])<=.45):return False
    portal=np.array([task['rooms'][room][0][0]+.3,g[1],g[2]])
    return observed_line_free(planner,p,portal,planner.blocked(p))

def safe_inspection_arrival(position,goal_spec,task,coverage,coordinator):
    if goal_spec.get('transit') or coordinator.mode!='wait' or coordinator.refuge is None:return False
    room=goal_spec['room'];lo,hi=task['rooms'][room];p=np.asarray(position)
    return bool(np.all(p[:2]>=np.asarray(lo)+.65) and np.all(p[:2]<=np.asarray(hi)-.65) and np.linalg.norm(p-coordinator.refuge)<.3 and room in coverage.visited and coverage.fractions()[room]>=.85)

def execute(env,model,seed,present,plan=None,observer=None):
    """One continuous plant, sensor clock and map; exactly one reset per mission."""
    from .room_continuity_safety import ContinuityShield as GuardBase
    plan=plan or MissionPlan();obs,initial_info=env.reset(seed=seed);reset_count=1;env.shield=RefugeShield(env)
    home=env.estimated_pos.copy();true_home=env.pos.copy();search_goal=env.goal.copy();beacon_position=search_goal.copy();beacon_position[2]=max(.5,beacon_position[2]-.8);sensor=DistressBeacon(seed,beacon_position,present);task=layout(seed)['task'];coverage=Coverage(task['rooms']);reference=ReferenceCoverage(task['rooms']);executive=RoomExecutive(plan,task['goals'],coverage);area_goals=[np.array(g['position']) for g in task['goals']];env.goal=area_goals[0].copy();obs=env._observation() if hasattr(env,'_observation') else env._observe();agent=RefugeAgent(model,getattr(env,'prediction_acceleration',3.),task,static_prior=env.declared_static_prior);watch=TrafficProgressWatch();recovery_events=[];vantage_events=[];search_vantage=None;measured_trail=[home.copy()]
    launch_inputs=pack_launch(env.frame,env.estimated_pos,np.asarray(obs[3:6],float)*2,env.sensor_age,getattr(env,'prediction_acceleration',3.))
    preflight=evaluate_launch(launch_inputs,env.declared_static_prior)
    if not preflight['admitted']:return refusal(env,seed,present,preflight,launch_inputs,initial_info)
    env.max_steps=len(area_goals)*(plan.outbound_steps+plan.search_steps)+plan.return_steps+plan.braking_steps+plan.settle_steps+10
    trace=[];samples=[];collision=False;hold_start=None;hold_drift=0.;hold_speed=0.;travel=0.;packets=[];info={};return_begin=None;home_arrival=None;return_waypoints=[];evaluation_poses=[(getattr(env,'stamp',0.),env.pos.copy())];max_coverage_overstatement=0.;minimum_body_clearance=np.inf
    for tick in range(env.max_steps):
        old_area=executive.area_index;old_phase=executive.phase;before=env.pos.copy();control_velocity=env.velocity.copy();age=env.sensor_age;stamp=env.frame.stamp;valid=valid_frame(env.frame);ea=env.echo_age;ev=valid_frame(env.echo_frame)
        measured_trail.append(env.estimated_pos.copy())
        navigation_goal=search_vantage if old_phase=='search' and search_vantage is not None else (env.control_goal if hasattr(env,'control_goal') else env.goal)
        control_position=env.estimated_pos.copy();planning_start=perf_counter()
        action=agent.act(obs,env.estimated_pos,navigation_goal,env.frame,age)
        planning_seconds=perf_counter()-planning_start
        env.proposed_control_plan=agent.plan.copy();env.navigation_target=agent.control_target.copy();env.navigation_speed_cap=agent.coordinator.command_cap
        if not hasattr(env,'dynamic_scene') and not hasattr(env,'dynamic_time'):action*=.5
        obs,_,term,trunc,info=env.step(action);travel+=float(np.linalg.norm(env.pos-before));collision=bool(info['collision']);now=env.steps*env.dt
        truth_boxes=evaluation_boxes(env);truth_gap=np.maximum(np.maximum(truth_boxes[:,0]-env.pos,env.pos-truth_boxes[:,1]),0.)
        minimum_body_clearance=min(minimum_body_clearance,float(np.linalg.norm(truth_gap,axis=1).min()-.22))
        evaluation_poses.append((getattr(env,'stamp',now),env.pos.copy()))
        mode=env.shield.emergency_mode if env.shield.emergency_mode!='normal' else env.shield.backup_mode
        rechecked=None if agent.advisory.forecast is None else TimedForecast(agent.advisory.forecast).evaluate(env.shield.selected_plan,control_velocity)
        admission_recheck=float('nan') if rechecked is None else float(AdmissionForecast(agent.advisory.forecast).extension_bounds(rechecked)[0])
        trace.append(dict(continuity=env.shield.continuity_witness,continuity_rechecked=continuity_witness(agent.advisory.engine,env.shield.last_command,control_velocity,env.shield.anchor,env.shield.cap),control_pose_refuge_bound_m=env.shield.control_pose_reserve,control_pose_refuge_rechecked_m=(float('nan') if agent.advisory.engine is None else float(agent.advisory.engine.refuge_bounds(control_position)[0])),map_validation=env.shield.map_observation.summary,map_retired=env.shield.map_retired,planner_map_retired_count=len(agent.advisory.map_retired),accelerated_tracker=isinstance(env.shield.tracker,FastTracker),observation_pause=agent.observation_pause.witness(),pause_brake_executed=bool(agent.observation_pause.requested and agent.observation_pause.status=='admissible' and env.shield.certified and np.all(np.abs(env.shield.selected_plan)<1e-8)),face_history_frames=len(env.shield.face_evidence.frames),background_cells=len(env.shield.background.cells),background_suppressed=env.shield.background_suppressed,planner_background_suppressed_count=len(agent.advisory.background_suppressed),provisional_uncertain_tracks=env.shield.provisional_count,provisional_retained_tracks=env.shield.provisional_retained_count,planner_provisional_uncertain_tracks=agent.advisory.provisional_count,planner_provisional_retained_tracks=agent.advisory.provisional_retained_count,provisional_hypotheses=[dict(centre=q.centre.tolist(),half=q.half.tolist(),stamp=q.stamp,retained=bool(q.retained),observed_span=q.observed_span) for q in env.shield.provisional_hypotheses],reserve_retreat_mode=env.shield.reserve_retreat,measured_control_position=control_position.tolist(),admission_certified=env.shield.admission_certified,admission_kind=env.shield.admission_kind,admission_anchor=None if env.shield.anchor is None else env.shield.anchor.tolist(),admission_anchor_error_m=env.shield.admission_anchor_error,admission_terminal_bound_m=env.shield.admission_terminal_bound,admission_rechecked_bound_m=admission_recheck,programmes_checked=env.shield.programmes_checked,planner_programmes_checked=agent.search_nodes,planner_compute_seconds=planning_seconds,guard_compute_seconds=env.shield.filter_seconds,guard_select_seconds=env.shield.select_seconds,selected_control_plan=env.shield.selected_plan.tolist(),plan_kind=env.shield.plan_kind,normal_plan_clearance_m=env.shield.normal_clearance,loss_plan_clearance_m=env.shield.loss_clearance,terminal_clearance_m=env.shield.terminal_clearance,terminal_speed_m_s=env.shield.terminal_speed,planner_terminal_clearance_m=(float('nan') if rechecked is None else float(rechecked.terminal_clearance[0])),planner_terminal_speed_m_s=(float('nan') if rechecked is None else float(rechecked.terminal_speed[0])),constant_command_reference_bound_m=(float('nan') if agent.advisory.forecast is None else float(agent.advisory.forecast.rollout(env.shield.last_command,control_velocity)[0][0])),actual_motion_hold_clearance_m=float(env.shield.motion_hold_clearance),planner_motion_hold_clearance_m=float(agent.advisory.motion_hold_clearance),planner_rechecked_clearance_m=(float('nan') if rechecked is None else float(rechecked.minimum[0])),planner_requested_proposal=agent.requested_proposal.tolist(),planner_clearance_m=float(agent.advisory.last_clearance),planner_clearance_certificate=bool(agent.advisory.certified),planner_confirmed_tracks=agent.advisory.confirmed_count,planner_uncertain_tracks=agent.advisory.uncertain_count,planner_hazard_sets=len(agent.advisory.cloud_hazards),planner_wait_certified=agent.waiting_certified,planner_hold_clearance_m=float(agent.advisory.hold_clearance),requested_speed_cap=env.navigation_speed_cap,requested_command=env.shield.requested_command.tolist(),nav_waypoint=None if agent.target is None else agent.target.tolist(),step=env.steps,mission_phase=old_phase,control_sensor_age=age,control_frame_stamp=stamp,control_frame_valid=bool(valid),echo_age=ea,echo_valid=bool(ev),mode=mode,safe_command=env.shield.last_command.tolist(),clearance_certificate=bool(env.shield.certified),clearance_status=('bounded' if env.shield.certified else ('unknown_freshness_hold' if env.shield.gate.mode in ['stale','reacquire'] else 'violated')),predicted_clearance_m=float(env.shield.last_clearance),traffic_mode=agent.coordinator.mode,control_target=env.navigation_target.tolist(),unclassified_hazard_sets=len(env.shield.cloud_hazards),confirmed_motion_tracks=env.shield.confirmed_count,uncertain_motion_tracks=env.shield.uncertain_count,retained_motion_tracks=env.shield.retained_count,motion_tracks=env.shield.track_count,freshness_mode=env.shield.gate.mode,predicted_hold_clearance_m=float(env.shield.hold_clearance)))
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
                    origin=true_scan+env.frame.offset;reference.update(env.frame.stamp,origin,env.frame.rays,raycast(origin,env.frame.rays,evaluation_boxes(env,env.frame.stamp)))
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
            if old_phase=='outbound':
                spec=task['goals'][executive.area_index]
                staged=portal_approach_arrival(env.estimated_pos,spec,task,agent.planner)
                inspection=safe_inspection_arrival(env.estimated_pos,spec,task,coverage,agent.coordinator)
                if (staged or inspection) and not arrived:
                    vantage_events.append(dict(step=env.steps,kind='observed_portal_approach' if staged else 'covered_room_safe_inspection',room=spec['room'],original_goal=env.goal.tolist(),position=env.estimated_pos.tolist(),coverage=coverage.fractions()[spec['room']]))
                    if inspection:search_vantage=env.estimated_pos.copy()
                    arrived=True
            if old_phase=='return' and arrived and len(return_waypoints)>1:
                return_waypoints.pop(0);env.goal=np.array(return_waypoints[0]);agent.planner.path=[];arrived=False
                obs=env._observation() if hasattr(env,'_observation') else env._observe()
            executive.update(env.steps,arrived,packet,now,stable=bool(np.linalg.norm(env.estimated_pos-home)<=.2 and np.linalg.norm(env.velocity)<=.15))
        if agent.coordinator.mode not in ['cruise','following']:watch.reset()
        if agent.coordinator.mode in ['cruise','following'] and executive.phase in ['outbound','return'] and valid_frame(env.frame) and env.sensor_age<=.35 and watch.stalled(env.steps,env.estimated_pos,env.goal):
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
        if executive.phase!='search':search_vantage=None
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
        sample=dict(continuity=env.shield.continuity_witness,map_validation=env.shield.map_observation.summary,map_retired_count=len(env.shield.map_retired),accelerated_tracker=isinstance(env.shield.tracker,FastTracker),observation_pause=agent.observation_pause.witness(),pause_brake_executed=bool(agent.observation_pause.requested and agent.observation_pause.status=='admissible' and env.shield.certified and np.all(np.abs(env.shield.selected_plan)<1e-8)),face_history_frames=len(env.shield.face_evidence.frames),background_cells=len(env.shield.background.cells),background_suppressed_count=len(env.shield.background_suppressed),provisional_uncertain_tracks=env.shield.provisional_count,admission_kind=env.shield.admission_kind,refuge_anchor=None if env.shield.anchor is None else env.shield.anchor.tolist(),timed_plan_positions=env.shield.plan_positions.tolist(),backup_kind=env.shield.plan_kind,nav_waypoint=None if agent.target is None else agent.target.tolist(),requested_command=env.shield.requested_command.tolist(),traffic_speed_cap=env.navigation_speed_cap,traffic_mode=agent.coordinator.mode,control_target=env.navigation_target.tolist(),refuge=None if agent.coordinator.refuge is None else agent.coordinator.refuge.tolist(),area_index=executive.area_index,areas_completed=len(executive.area_results),area_count=len(area_goals),room_index=task['goals'][executive.area_index]['room'],rooms_completed=len(executive.room_results),room_count=3,coverage=coverage.snapshot(),step=env.steps,phase=executive.phase,position=env.estimated_pos.tolist(),goal=env.goal.tolist(),home=home.tolist(),route=route,lidar_hits=hits[::max(1,len(hits)//180)].tolist(),acoustic_hits=echoes.tolist(),sensor_age_s=float(env.sensor_age),echo_age_s=float(env.echo_age),safe_command=env.shield.last_command.tolist(),safety_mode=mode,recovery_mode=env.shield.gate.mode,distance_m=float(np.linalg.norm(env.estimated_pos-env.goal)),beacon_found=executive.any_found or executive.found,beacon_confirmations=len(executive.observations))
        if tick%4==0 or executive.phase!=old_phase:samples.append(sample)
        if observer and (tick%4==0 or executive.phase!=old_phase):observer(sample,info,executive)
        if executive.phase in ['complete','failed']:break
    else:executive.aborted=True;executive.enter('failed',env.steps)
    contract=audit(trace);home_error=float(np.linalg.norm(env.pos-true_home));returned=home_arrival is not None and home_error<=plan.max_home_error;settled=hold_start is not None and executive.phase=='complete' and hold_drift<=plan.max_hold_drift and hold_speed<=plan.max_hold_speed
    passed=bool(info.get('encounter_steps',0)>=10 and info.get('min_dynamic_clearance',-1)>=.20 and minimum_body_clearance>=.20 and all(t['clearance_certificate'] or (t['clearance_status']=='unknown_freshness_hold' and np.linalg.norm(t['safe_command'])<1e-9) for t in trace) and max_coverage_overstatement<=.10 and executive.phase=='complete' and not executive.aborted and len(executive.room_results)==3 and len(reference.visited)==3 and min(reference.fractions())>=.80 and executive.searched and executive.found==present and returned and settled and not collision and contract['passed'])
    return dict(preflight=preflight,preflight_inputs=launch_inputs,mission_started=True,preflight_refused=False,safety_profile='room_traffic_continuity_v23',sensor_rays=int(len(env.frame.rays)),unclassified_escapes=env.shield.unclassified_escapes,cloud_approach_events=env.shield.cloud_approach_events,vantage_events=vantage_events,moving_refuges=agent.coordinator.moving_refuges,traffic_events=agent.coordinator.events,traffic_follow_steps=agent.coordinator.follow_steps,refuge_selections=agent.coordinator.selections,traffic_resumes=agent.coordinator.resumes,traffic_wait_steps=agent.coordinator.wait_steps,anticipatory_retreats=env.shield.anticipatory_retreats,unsafe_holds=env.shield.unsafe_holds,best_effort_escapes=env.shield.best_effort_escapes,motion_vetoes=env.shield.motion_vetoes,min_dynamic_clearance_m=float(info.get('min_dynamic_clearance',np.inf)),encounter_steps=int(info.get('encounter_steps',0)),max_mover_displacement_m=float(info.get('max_mover_displacement',0.)),clearance_certificates_passed=all(t['clearance_certificate'] or (t['clearance_status']=='unknown_freshness_hold' and np.linalg.norm(t['safe_command'])<1e-9) for t in trace),max_coverage_overstatement=max_coverage_overstatement,recovery_events=recovery_events,return_strategy='measured_outbound_breadcrumbs',room_results=executive.room_results,coverage=coverage.snapshot(),reference_coverage=reference.snapshot(),room_count=3,room_task=task,area_goals=[p.tolist() for p in area_goals],area_results=executive.area_results,area_count=len(area_goals),passed=passed,success=passed,collision=collision,seed=seed,beacon_present=present,beacon_found=executive.found,search_completed=executive.searched,correct_search_result=executive.found==present,returned=returned,settled=settled,phase=executive.phase,aborted=executive.aborted,steps=env.steps,simulation_seconds=env.steps*env.dt,reset_count=reset_count,home_error_m=home_error,hold_drift_m=hold_drift,hold_final_speed_m_s=hold_speed,min_body_clearance_m=minimum_body_clearance,max_actor_path_error_m=float(info.get('max_motion_error',0.)),hold_interruptions=sum(e['from_phase']=='hold' and e['to_phase']=='settle' for e in executive.events),path_length_m=travel,return_started_step=return_begin,home_arrival_step=home_arrival,home=home.tolist(),search_goal=search_goal.tolist(),events=executive.events,beacon_packets=packets,contract_audit=contract,samples=samples,control_trace=trace)


def refusal(env,seed,present,preflight,inputs,initial_info):
    # Truth is used only to describe the initial physical condition, never for
    # the launch decision. No environment step is called in this branch.
    boxes=evaluation_boxes(env);gap=np.maximum(np.maximum(boxes[:,0]-env.pos,env.pos-boxes[:,1]),0.)
    minimum=float(np.linalg.norm(gap,axis=1).min()-.22)
    sample=dict(step=0,phase='not_admitted',position=env.estimated_pos.tolist(),home=env.estimated_pos.tolist(),goal=env.goal.tolist(),route=[],lidar_hits=[],acoustic_hits=[],safe_command=[0.,0.,0.],command_issued=False,safety_mode='preflight_refused',sensor_age_s=float(env.sensor_age),preflight=preflight)
    return dict(preflight=preflight,preflight_inputs=inputs,mission_started=False,preflight_refused=True,safety_profile='room_traffic_continuity_v23',seed=seed,beacon_present=present,passed=False,success=False,collision=bool(initial_info.get('collision',False) or minimum<0),returned=False,settled=False,beacon_found=False,search_completed=False,phase='not_admitted',aborted=False,steps=0,simulation_seconds=0.,reset_count=1,home_error_m=0.,path_length_m=0.,min_body_clearance_m=minimum,room_results=[],samples=[sample],control_trace=[],contract_audit=dict(passed=False,scope='Mission not started; refusal is not mission success'))
