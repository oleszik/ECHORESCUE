"""Audit both face-memory variants without promoting either candidate."""
import report_room_provisional as report
report.PROFILES.update({'room_traffic_faces_v16':'room_faces_evaluation','room_traffic_faces_strict_v16b':'room_faces_strict_evaluation'})
if __name__=='__main__':report.main()
