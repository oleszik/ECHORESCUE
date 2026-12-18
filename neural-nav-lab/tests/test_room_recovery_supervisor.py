from echorescue_nav.room_recovery import Coverage,RoomExecutive
from echorescue_nav.search_return import MissionPlan

def executive():
 c=Coverage([[[0,0],[3,10]],[[3.4,0],[6.6,10]]])
 return RoomExecutive(MissionPlan(),[dict(room=0),dict(room=0),dict(room=1,transit=True),dict(room=1)],c)

def test_stalled_site_uses_next_vantage_without_fabricating_search():
 e=executive();e.observations={1.,2.};assert e.recover_site(80)
 assert e.area_index==1 and e.phase=='outbound' and not e.observations
 assert not e.area_results and not e.room_results and not e.searched

def test_exhausted_room_aborts_to_return_and_stays_unqualified():
 e=executive();e.recover_site(80);assert not e.recover_site(160)
 assert e.aborted and e.phase=='return' and not e.room_results

def test_blocked_portal_stage_advances_only_to_actual_entry_goal():
 e=executive();e.area_index=2;assert e.recover_site(80)
 assert e.area_index==3 and e.phase=='outbound' and not e.room_results
