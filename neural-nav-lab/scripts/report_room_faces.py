"""Audit face-memory development runs without promoting the candidate."""
import report_room_provisional as report
report.PROFILES['room_traffic_faces_v16']='room_faces_evaluation'
if __name__=='__main__':report.main()
